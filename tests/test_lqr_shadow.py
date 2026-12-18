"""
LQR shadow: the LQR computes on the PID run's own inputs with its output
unwired, so gain streaming and its response can be checked with no risk.

The LQR converts setpoints by 0.256 as it does positions, so everything it is
fed is in encoder counts: the trajectory is replayed in counts on PGEN2 in
lockstep with the PID's PGEN1 as the driven axis's absolute setpoint (as the
PID's is), and the other axes' starts are held in counts.
"""

import asyncio
import dataclasses
from collections.abc import Awaitable, Callable
from pathlib import Path

import h5py
import numpy as np
import pytest
from tests.test_drive import RIG, CapturingPanda, drive_config

from janus_motus.experiment import gain_streaming_notes, lqr_shadow_section, run_drive
from janus_motus.following import stamp_lqr_shadow
from janus_motus.panda import counts_table, run_trajectory_capture
from janus_motus.rig import LqrSpec

SHADOW_RIG = dataclasses.replace(RIG, lqr=LqrSpec())

# Board state before the run, as the live board read: LQR in reset with every
# input on ZERO; the hold counters and PGEN2 idle.
BOARD = {
    "LQR1.INIT": "ONE",
    **{f"LQR1.{k}{i}": "ZERO" for k in ("POS", "SP", "SV") for i in range(3)},
    **{
        f"COUNTER{n}.{x}": v
        for n in (5, 6, 7)
        for x, v in (("ENABLE", "ZERO"), ("TRIG", "ZERO"), ("START", "0"))
    },
    "PGEN2.ENABLE": "ZERO",
    "PGEN2.TRIG": "ZERO",
    "PGEN2.REPEATS": "0",
    "INENC1.VAL": "-16745",
    "INENC2.VAL": "-7878",
}
TRAJECTORY = ["0", "-256", "-1000", "-256", "0"]  # nm


class Board(CapturingPanda):
    """
    A board with state: fields hold what is written, a counter loads START on
    ENABLE's rising edge, tables hold what is written, and GEN advances while
    the LQR runs (if the bridge is streaming).
    """

    def __init__(self, record: Path, streaming: bool = True, hold_takes: bool = True):
        super().__init__(record)
        self.state = dict(BOARD)
        self.tables: dict[str, list[str]] = {"PGEN2.TABLE": ["7", "8"]}  # leftover
        self.streaming = streaming
        self.hold_takes = hold_takes
        self.gen = 0

    async def put(self, field: str, value: str | list[str]) -> None:
        await super().put(field, value)
        if not isinstance(value, str):
            self.tables[field] = list(value)
            return
        block, _, name = field.partition(".")
        if name == "ENABLE" and block.startswith("COUNTER"):
            if value == "ONE" and self.state.get(field) != "ONE" and self.hold_takes:
                self.state[f"{block}.OUT"] = self.state.get(f"{block}.START", "0")
        self.state[field] = value

    async def get(self, field: str) -> str:
        if field.endswith(".SCALE"):
            return await super().get(field)
        self.calls.append(("get", field))
        if field == "LQR1.GEN":
            if self.streaming and self.state.get("LQR1.INIT") == "ZERO":
                self.gen = (self.gen + 7) % 65536
            return str(self.gen)
        if field == "LQR1.EXPORT_STATUS":
            return "0"
        return self.state.get(field, "0")

    async def get_list(self, field: str) -> list[str]:
        if field in self.tables:
            return list(self.tables[field])
        return await super().get_list(field)


def _run(board: Board) -> None:
    asyncio.run(
        run_trajectory_capture(board, SHADOW_RIG, TRAJECTORY, "x.h5", shadow_lqr=True)
    )


def test_the_trajectory_is_replayed_in_counts_in_lockstep(tmp_path: Path):
    board = Board(tmp_path)
    _run(board)
    c = board.calls

    # 1000 / 256 counts per nm: -1000 nm is -3906 counts.
    assert counts_table(SHADOW_RIG, TRAJECTORY) == ["0", "-1000", "-3906", "-1000", "0"]
    assert ("put", "PGEN2.TABLE", "table[5]") in c
    # Started by PGEN1 going active and stepped by the same clock: no skew.
    assert ("put", "PGEN2.ENABLE", "PGEN1.ACTIVE") in c
    assert ("put", "PGEN2.TRIG", "CLOCK1.OUT") in c
    assert ("put", "PGEN2.OUT.CAPTURE", "Value") in c


def test_the_driven_axis_gets_the_pids_absolute_trajectory_in_counts(
    tmp_path: Path,
):
    board = Board(tmp_path)
    _run(board)
    c = board.calls

    assert ("put", "LQR1.POS0", "INENC1.VAL") in c
    assert ("put", "LQR1.POS1", "INENC2.VAL") in c
    # Absolute, as the PID's setpoint is, and in counts, not PGEN1's nm. A
    # start-referenced setpoint once showed the LQR a constant 4 um error.
    assert ("put", "LQR1.SP0", "PGEN2.OUT") in c
    assert not any(len(call) > 1 and str(call[1]).startswith("CALC") for call in c)
    # The other axes are held at their starts, as raw counts, not nm.
    assert ("put", "LQR1.SP1", "COUNTER6.OUT") in c
    assert ("put", "COUNTER6.START", "-7878") in c
    # Outputs are captured, never routed anywhere.
    assert ("put", "LQR1.U0.CAPTURE", "Value") in c
    assert not any(
        call[0] == "put" and len(call) > 2 and str(call[2]).startswith("LQR1.U")
        for call in c
    )


def test_the_lqr_is_released_only_after_capture_is_armed(tmp_path: Path):
    board = Board(tmp_path)
    _run(board)
    c = board.calls

    assert board.index(("arm",)) < c.index(("put", "LQR1.INIT", "ZERO"))
    # Rewired only while held in reset.
    assert c.index(("put", "LQR1.INIT", "ONE")) < c.index(
        ("put", "LQR1.POS0", "INENC1.VAL")
    )


def test_gen_is_polled_after_release_and_at_the_end(tmp_path: Path):
    board = Board(tmp_path)
    _run(board)

    gens = [c for c in board.calls if c == ("get", "LQR1.GEN")]
    assert len(gens) >= 2


def test_everything_the_shadow_touched_is_put_back(tmp_path: Path):
    board = Board(tmp_path)
    _run(board)

    for name, value in BOARD.items():
        if name.startswith(("LQR1", "COUNTER", "PGEN2")):
            assert board.state[name] == value, name
    assert board.tables["PGEN2.TABLE"] == ["7", "8"]  # someone's table, put back


def test_the_board_is_put_back_even_when_the_capture_fails(tmp_path: Path):
    class Failing(Board):
        async def capture(
            self, file_path: str, start: Callable[[], Awaitable[None]]
        ) -> list[str]:
            self.calls.append(("arm",))
            await start()
            raise RuntimeError("capture failed")

    board = Failing(tmp_path)
    with pytest.raises(RuntimeError, match="capture failed"):
        _run(board)

    assert board.state["LQR1.INIT"] == "ONE"
    assert board.state["LQR1.SP0"] == "ZERO"
    assert board.state["PGEN2.ENABLE"] == "ZERO"
    assert board.state["COUNTER5.ENABLE"] == "ZERO"
    assert board.tables["PGEN2.TABLE"] == ["7", "8"]


def test_a_hold_that_does_not_take_stops_the_run_and_restores(tmp_path: Path):
    board = Board(tmp_path, hold_takes=False)
    with pytest.raises(ValueError, match="the hold did not take"):
        _run(board)

    assert ("arm",) not in board.calls
    assert board.state["LQR1.INIT"] == "ONE"
    assert board.state["COUNTER5.START"] == "0"
    assert board.state["PGEN2.ENABLE"] == "ZERO"


def test_without_the_flag_the_lqr_is_untouched(tmp_path: Path):
    board = Board(tmp_path)
    asyncio.run(run_trajectory_capture(board, SHADOW_RIG, TRAJECTORY, "x.h5"))

    assert not any(
        len(c) > 1 and str(c[1]).startswith(("LQR1", "PGEN2")) for c in board.calls
    )


def _config(tmp_path: Path):  # type: ignore[no-untyped-def]
    return dataclasses.replace(drive_config(tmp_path), rig=SHADOW_RIG)


def test_streaming_gains_are_reported(tmp_path: Path):
    config = _config(tmp_path)
    asyncio.run(run_drive(config, panda=Board(tmp_path), shadow_lqr=True))

    report = (config.latest_run_dir() / "report.md").read_text()
    assert "## LQR shadow" in report
    assert "Gain streaming: YES" in report
    assert "EXPORT_STATUS at the end: 0x0 (clean)" in report
    assert "x the PID's absolute trajectory on PGEN2" in report
    assert "y held at its start -7,878 (-2,017 nm)" in report
    assert "GEN reads answered in" in report


def test_silent_gains_are_reported_with_where_to_look(tmp_path: Path):
    config = _config(tmp_path)
    asyncio.run(
        run_drive(config, panda=Board(tmp_path, streaming=False), shadow_lqr=True)
    )

    report = (config.latest_run_dir() / "report.md").read_text()
    assert "Gain streaming: NO" in report
    assert "journalctl -u panda-server" in report


# --- the GEN timeline ------------------------------------------------------


def test_onset_rate_and_gaps_are_read_from_the_timeline():
    notes = gain_streaming_notes(
        {
            "gen": [
                [0.0, 0],
                [0.005, 0],
                [0.04, 0],
                [0.05, 300],
                [0.1, 800],
                [1.1, 10800],
            ]
        }
    )

    assert notes[0].startswith("Gain streaming: YES. 10,800 commits")
    assert "first commit seen 50 ms after release" in notes[1]
    assert "longest gap after that 1000 ms" in notes[1]


def test_gen_wrapping_is_counted_through():
    notes = gain_streaming_notes({"gen": [[0.0, 65530], [0.01, 4], [0.02, 20]]})

    assert "26 commits" in notes[0]


def test_an_older_record_counts_its_end_of_run_reading():
    # Before polling, a run kept a few early samples and one end reading at
    # time -1. Ignoring that reading once misreported a streaming run as NO.
    notes = gain_streaming_notes(
        {"gen": [[0.0002, 0], [0.0382, 0], [-1.0, 49336]], "export_status": 0}
    )

    assert notes[0].startswith("Gain streaming: YES. GEN went from 0 to 49,336")
    assert "none in the first 38 ms" in notes[0]


def test_slow_answers_are_blamed_on_the_server_not_the_bridge():
    # (sent, answered, GEN): the second read waited 1.1 s for an answer, as
    # every read did while the bridge starved the control port's threads.
    notes = gain_streaming_notes(
        {"gen": [[0.0, 0.001, 0], [0.05, 1.15, 10800], [1.2, 1.201, 10800]]}
    )

    assert "1100 ms worst" in "\n".join(notes)
    assert "may be the server stalling, not the bridge" in "\n".join(notes)


def test_prompt_answers_raise_no_warning():
    notes = gain_streaming_notes({"gen": [[0.0, 0.001, 0], [0.05, 0.051, 500]]})

    assert "1.0 ms median" in "\n".join(notes)
    assert "WARNING" not in "\n".join(notes)


def test_nothing_committed_all_run_is_no():
    notes = gain_streaming_notes({"gen": [[0.0, 5], [7.0, 5], [14.0, 5]]})

    assert notes[0].startswith(
        "Gain streaming: NO. GEN stayed at 5 for the whole 14.00 s"
    )


# --- the report's input checks ---------------------------------------------


def _shadow_capture(path: Path, pgen2: np.ndarray, reference: str = "absolute") -> None:
    n = 1001
    with h5py.File(path, "w") as f:
        f["PGEN1.OUT.Value"] = np.linspace(0.0, -1000.0, n)
        f["PGEN2.OUT.Value"] = pgen2
        f["PID.REAL_OUTPUT.Value"] = np.zeros(n)
        f["LQR.U0.Value"] = np.linspace(0, 40, n)
        f["LQR.U1.Value"] = np.zeros(n)
    ref = f', "setpoint_reference": "{reference}"' if reference else ""
    stamp_lqr_shadow(
        str(path),
        '{"holds": [-16745, -7878], "holds_units": "counts", "driven": 0, '
        f'"gen": [], "export_status": 0{ref}}}',
    )


def test_lockstep_is_checked_sample_by_sample(tmp_path: Path):
    path = tmp_path / "x_trajectory.h5"
    nm = np.linspace(0.0, -1000.0, 1001)
    _shadow_capture(path, np.round(nm * 1000 / 256))

    notes = "\n".join(lqr_shadow_section(_config(tmp_path), str(path))["notes"])  # type: ignore[index]

    assert "PGEN2 in lockstep with PGEN1 (x 1000/256): every sample" in notes
    assert "U0: 0 .. 40" in notes
    assert "WARNING" not in notes
    assert "rails" not in notes  # the image's output width is not assumed


def test_a_skewed_replay_is_called_out(tmp_path: Path):
    path = tmp_path / "x_trajectory.h5"
    nm = np.linspace(0.0, -1000.0, 1001)
    counts = np.round(nm * 1000 / 256)
    _shadow_capture(path, np.concatenate([[0.0, 0.0], counts[:-2]]))  # two ticks late

    notes = "\n".join(lqr_shadow_section(_config(tmp_path), str(path))["notes"])  # type: ignore[index]

    assert "WARNING" in notes and "samples differ" in notes


def test_a_start_referenced_shadow_run_is_flagged(tmp_path: Path):
    # Runs before 2026-10-07 referenced the driven axis to its start.
    path = tmp_path / "x_trajectory.h5"
    _shadow_capture(path, np.zeros(1001), reference="")

    notes = "\n".join(lqr_shadow_section(_config(tmp_path), str(path))["notes"])  # type: ignore[index]

    assert "referenced x's setpoint to its start (-16,745 counts, -4,287 nm)" in notes
    assert "constant tracking error" in notes


def test_an_nm_fed_shadow_run_is_flagged(tmp_path: Path):
    path = tmp_path / "x_trajectory.h5"
    with h5py.File(path, "w") as f:
        f["LQR.U0.Value"] = np.zeros(10)
    stamp_lqr_shadow(str(path), '{"holds": [-3839], "driven": 0, "gen": []}')

    notes = "\n".join(lqr_shadow_section(_config(tmp_path), str(path))["notes"])  # type: ignore[index]

    assert "fed the LQR setpoints in nm" in notes
