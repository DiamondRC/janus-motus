"""
Closed-loop LQR (drive --lqr): the LQR drives the stage in the PID's place.

The PID is held in reset (its output reads 0) and the driven axis's encoder
output is pointed at the LQR's output for the run only. The LQR's output has
no clamp, so the handover is refused if it would step the report, and a
watchdog hands the report back to the reset PID if the following error, the
output or the travel runs away. Everything is put back however the run ends.
"""

import asyncio
import dataclasses
from collections.abc import Awaitable, Callable
from pathlib import Path

import pytest
from tests.test_drive import drive_config
from tests.test_lqr_shadow import SHADOW_RIG, TRAJECTORY, Board

from janus_motus.experiment import run_drive
from janus_motus.following import load_lqr_shadow
from janus_motus.panda import run_trajectory_capture
from janus_motus.rig import LqrSpec

CLOSED_RIG = dataclasses.replace(
    SHADOW_RIG,
    axes=(
        dataclasses.replace(SHADOW_RIG.axes[0], encoder_out="OUTENC1"),
        *SHADOW_RIG.axes[1:],
    ),
    lqr=LqrSpec(abort_error=50_000.0, abort_output=5000.0),
)


class ClosedBoard(Board):
    """
    The shadow board plus the encoder output, the PID's (reset) output and
    the LQR's. Like the live board, a mux takes a single-instance block's
    output without its number: "LQR.U0" and "PID.REAL_OUTPUT", not "LQR1.U0"
    or "PID1.REAL_OUTPUT". The capture runs long enough after starting for
    the watchdog to poll.
    """

    def __init__(self, record: Path, u0: float = 450.0, position: float = 0.0):
        super().__init__(record)
        self.state |= {
            "OUTENC1.VAL": "PID.REAL_OUTPUT",
            "PID.REAL_OUTPUT": "0",
            "PID1.INIT": "ONE",
            "PGEN1.ENABLE": "ZERO",
            "PGEN2.OUT": "0",
            "INENC1.VAL": str(position),
        }
        self.u0 = u0  # what U0 reads once released; 0 in reset, as on the board
        self.u0_in_reset = 0.0
        self.reports: list[str] = []  # OUTENC1.VAL, every value it took

    async def put(self, field: str, value: str | list[str]) -> None:
        if field.endswith(".VAL") and value in ("LQR1.U0", "PID1.REAL_OUTPUT"):
            raise ValueError("ERR Invalid bit value")  # as the board answers
        await super().put(field, value)
        if field == "OUTENC1.VAL":
            assert isinstance(value, str)
            self.reports.append(value)
        if field == "LQR1.INIT" and value == "ONE":
            self.gen = 0  # INIT resets GEN, as on the board

    async def get(self, field: str) -> str:
        if field == "LQR1.U0":
            self.calls.append(("get", field))
            released = self.state.get("LQR1.INIT") == "ZERO"
            return str(self.u0 if released else self.u0_in_reset)
        return await super().get(field)

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        self.calls.append(("arm",))
        await start()
        await asyncio.sleep(0.05)
        files = await super().capture(file_path, _already_started)
        return files


async def _already_started() -> None:
    return None


def _run(board: Board) -> None:
    asyncio.run(
        run_trajectory_capture(board, CLOSED_RIG, TRAJECTORY, "x.h5", close_lqr=True)
    )


def test_the_lqr_takes_the_report_for_the_run_and_gives_it_back(tmp_path: Path):
    board = ClosedBoard(tmp_path)
    _run(board)
    c = board.calls

    # Handed the report while in reset (reading 0, no step), in the board's
    # spelling, after capture is armed; then released, so it takes over at
    # the release on the FPGA's clock. Given back to the PID's output after.
    assert board.reports[0] == "LQR.U0"
    assert set(board.reports[1:]) == {"PID.REAL_OUTPUT"}  # put back, maybe twice
    assert board.index(("arm",)) < c.index(("put", "OUTENC1.VAL", "LQR.U0"))
    assert c.index(("put", "OUTENC1.VAL", "LQR.U0")) < c.index(
        ("put", "LQR1.INIT", "ZERO")
    )
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert board.state["LQR1.INIT"] == "ONE"


def test_the_pid_is_never_released(tmp_path: Path):
    board = ClosedBoard(tmp_path)
    _run(board)

    assert ("put", "PID1.INIT", "ZERO") not in board.calls


def test_the_other_setpoints_are_zero_as_the_lqr_will_be_run(tmp_path: Path):
    board = ClosedBoard(tmp_path)
    _run(board)
    c = board.calls

    assert ("put", "LQR1.SP0", "PGEN2.OUT") in c
    assert ("put", "LQR1.SP1", "ZERO") in c
    # No hold loaded: the counters are only ever put back as they were.
    starts = {call[2] for call in c if call[:2] == ("put", "COUNTER6.START")}
    assert starts <= {"0"}


def test_the_watchdog_polls_and_the_record_says_how_it_ended(tmp_path: Path):
    board = ClosedBoard(tmp_path, u0=450.0, position=-12.0)
    _run(board)

    record = load_lqr_shadow(str(tmp_path / "x.h5")) or {}
    assert record["closed"] is True
    assert record["handover"] == 450.0
    assert record["handed_back"] == "the run ended"
    watch = record["watch"]
    assert watch["polls"] >= 1
    assert watch["trip"] is None
    assert watch["max_output"] == 450.0
    assert watch["max_error"] == pytest.approx(12 * 0.256, abs=0.1)


def test_an_lqr_not_reading_zero_in_reset_is_never_switched_in(tmp_path: Path):
    board = ClosedBoard(tmp_path)
    board.u0_in_reset = 2500.0
    with pytest.raises(ValueError, match="reads 2,500 in reset"):
        _run(board)

    assert "LQR.U0" not in board.reports  # never handed over
    assert ("put", "LQR1.INIT", "ZERO") not in board.calls  # never released
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert board.state["LQR1.INIT"] == "ONE"
    assert board.state["PGEN2.ENABLE"] == "ZERO"


def test_a_release_step_past_the_limit_trips_at_the_first_poll(tmp_path: Path):
    board = ClosedBoard(tmp_path, u0=2500.0)
    _run(board)

    record = load_lqr_shadow(str(tmp_path / "x.h5")) or {}
    assert record["handover"] == 2500.0
    assert record["watch"]["polls"] == 1
    assert "2,500 just after release" in record["watch"]["trip"]
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"


def _polled_after_release(board: ClosedBoard) -> bool:
    calls = board.calls
    if ("put", "LQR1.INIT", "ZERO") not in calls:
        return False
    released = calls.index(("put", "LQR1.INIT", "ZERO"))
    return ("get", "LQR1.U0") in calls[released:]


def test_a_runaway_output_trips_the_watchdog(tmp_path: Path):
    board = ClosedBoard(tmp_path, u0=450.0)

    async def run() -> None:
        async def grow() -> None:
            # Once the watchdog has seen the (small) release step.
            while not _polled_after_release(board):
                await asyncio.sleep(0.001)
            board.u0 = 6000.0  # past abort_output 5000

        grower = asyncio.ensure_future(grow())
        await run_trajectory_capture(
            board, CLOSED_RIG, TRAJECTORY, "x.h5", close_lqr=True
        )
        await grower

    asyncio.run(run())

    record = load_lqr_shadow(str(tmp_path / "x.h5")) or {}
    assert "LQR1.U0 6,000 past the 5,000 limit" in record["watch"]["trip"]
    assert record["handed_back"].startswith("watchdog:")
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"


def test_a_following_error_past_the_limit_trips_the_watchdog(tmp_path: Path):
    # 60 um off the setpoint, past abort_error 50 um; a small output.
    board = ClosedBoard(tmp_path, u0=100.0, position=-60_000 / 0.256)
    _run(board)

    record = load_lqr_shadow(str(tmp_path / "x.h5")) or {}
    assert (
        "following error 60,000 nm past the 50,000 nm limit" in record["watch"]["trip"]
    )


def test_a_failed_capture_still_gives_the_report_back_first(tmp_path: Path):
    class Failing(ClosedBoard):
        async def capture(
            self, file_path: str, start: Callable[[], Awaitable[None]]
        ) -> list[str]:
            self.calls.append(("arm",))
            await start()
            raise RuntimeError("capture failed")

    board = Failing(tmp_path)
    with pytest.raises(RuntimeError, match="capture failed"):
        _run(board)

    c = board.calls
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert board.state["LQR1.INIT"] == "ONE"
    # The report goes back before anything else is touched.
    handed = c.index(("put", "OUTENC1.VAL", "LQR.U0"))
    after = c[handed + 1 :]
    assert after.index(("put", "OUTENC1.VAL", "PID.REAL_OUTPUT")) < after.index(
        ("put", "PGEN1.ENABLE", "ZERO")
    )


def test_a_report_already_on_the_lqr_is_refused(tmp_path: Path):
    board = ClosedBoard(tmp_path)
    board.state["OUTENC1.VAL"] = "LQR.U0"
    with pytest.raises(ValueError, match="already reads from LQR.U0"):
        _run(board)

    assert ("arm",) not in board.calls


def _config(tmp_path: Path):  # type: ignore[no-untyped-def]
    return dataclasses.replace(drive_config(tmp_path), rig=CLOSED_RIG)


def test_the_report_says_the_lqr_drove(tmp_path: Path):
    config = _config(tmp_path)
    asyncio.run(run_drive(config, panda=ClosedBoard(tmp_path), close_lqr=True))

    report = (config.latest_run_dir() / "report.md").read_text()
    assert "Loop: LQR1, closed loop on the same trajectory" in report
    assert "## LQR (closed loop)" in report
    assert "x the PID's absolute trajectory on PGEN2; y ZERO" in report
    assert "Drove OUTENC1.VAL (normally PID.REAL_OUTPUT)" in report
    assert "ms before release, while the LQR read 0" in report
    assert "First U the watchdog saw: 450 counts" in report
    assert "Handed back: the run ended" in report
    assert "WATCHDOG TRIPPED" not in report


def test_shadow_and_closed_together_are_refused(tmp_path: Path):
    with pytest.raises(ValueError, match="not both"):
        asyncio.run(
            run_drive(
                _config(tmp_path),
                panda=ClosedBoard(tmp_path),
                shadow_lqr=True,
                close_lqr=True,
            )
        )


def test_the_recorded_gen_never_drops_back_at_the_reset(
    tmp_path: Path,
):
    config = _config(tmp_path)
    asyncio.run(run_drive(config, panda=ClosedBoard(tmp_path), close_lqr=True))

    record = load_lqr_shadow(str(config.latest_run_dir() / "x_trajectory.h5")) or {}
    gens = [g for _, _, g in record["gen"]]
    assert gens == sorted(gens)  # never back to 0 after the reset
    report = (config.latest_run_dir() / "report.md").read_text()
    assert "65,5" not in report


def test_readings_after_a_reset_in_an_old_record_are_dropped():
    from janus_motus.experiment import until_reset

    gen = [[0.0, 0.0, 0], [0.006, 0.006, 60], [0.018, 0.018, 178], [0.023, 0.023, 0]]
    assert until_reset({"closed": True, "gen": gen})["gen"] == gen[:3]
    assert until_reset({"gen": gen})["gen"] == gen  # shadow records untouched


def test_a_disarmed_watchdog_records_the_trip_but_never_hands_back(
    tmp_path: Path,
):
    # 60 um off, past abort_error 50 um: armed, this hands back at once.
    board = ClosedBoard(tmp_path, u0=100.0, position=-60_000 / 0.256)
    asyncio.run(
        run_trajectory_capture(
            board, CLOSED_RIG, TRAJECTORY, "x.h5", close_lqr=True, lqr_watchdog=False
        )
    )

    record = load_lqr_shadow(str(tmp_path / "x.h5")) or {}
    watch = record["watch"]
    assert watch["armed"] is False
    assert "following error 60,000 nm" in watch["trip"]
    assert watch["polls"] > 1  # kept watching after the limit
    assert record["handed_back"] == "the run ended"
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"  # still put back


def test_an_interrupted_disarmed_run_still_hands_back(tmp_path: Path):
    board = ClosedBoard(tmp_path)

    async def run() -> None:
        task = asyncio.ensure_future(
            run_trajectory_capture(
                board,
                CLOSED_RIG,
                TRAJECTORY,
                "x.h5",
                close_lqr=True,
                lqr_watchdog=False,
            )
        )
        while not _polled_after_release(board):
            await asyncio.sleep(0.001)
        task.cancel()  # what Ctrl-C does to asyncio.run's task
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(run())

    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert board.state["LQR1.INIT"] == "ONE"


def test_the_report_warns_when_the_watchdog_was_disarmed(tmp_path: Path):
    config = _config(tmp_path)
    board = ClosedBoard(tmp_path, u0=100.0, position=-60_000 / 0.256)
    asyncio.run(run_drive(config, panda=board, close_lqr=True, lqr_watchdog=False))

    report = (config.latest_run_dir() / "report.md").read_text()
    assert "WATCHDOG DISARMED" in report
    assert "Would have tripped" in report
    assert "WATCHDOG TRIPPED" not in report


def test_disarming_needs_a_closed_loop_run(tmp_path: Path):
    with pytest.raises(ValueError, match="Only a closed-loop LQR run"):
        asyncio.run(
            run_drive(
                _config(tmp_path), panda=ClosedBoard(tmp_path), lqr_watchdog=False
            )
        )


# --- operator stop (Ctrl-C) ------------------------------------------------


class StoppableBoard(ClosedBoard):
    """
    A capture that runs until PCAP is disarmed, as a long run does, then
    ends normally with its data written.
    """

    def __init__(self, record: Path, **kwargs: float):
        super().__init__(record, **kwargs)
        self.disarmed = asyncio.Event()

    async def disarm(self) -> None:
        await super().disarm()
        self.disarmed.set()

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        self.calls.append(("arm",))
        await start()
        await asyncio.wait_for(self.disarmed.wait(), timeout=2.0)
        return await Board.capture(self, file_path, _already_started)


def _stop_once_polled(board: ClosedBoard, stop: asyncio.Event) -> asyncio.Task[None]:
    async def go() -> None:
        while not _polled_after_release(board):
            await asyncio.sleep(0.001)
        stop.set()

    return asyncio.ensure_future(go())


def test_a_stop_hands_back_then_ends_the_capture_keeping_the_data(tmp_path: Path):
    board = StoppableBoard(tmp_path)

    async def run() -> None:
        stop = asyncio.Event()
        stopping = _stop_once_polled(board, stop)
        await run_trajectory_capture(
            board,
            CLOSED_RIG,
            TRAJECTORY,
            "x.h5",
            close_lqr=True,
            lqr_watchdog=False,
            stop=stop,
        )
        await stopping

    asyncio.run(run())
    c = board.calls

    # Handed back before PCAP was disarmed; the capture then ended normally,
    # so the record was stamped as for a full run.
    assert c.index(("put", "OUTENC1.VAL", "PID.REAL_OUTPUT")) < c.index(("disarm",))
    record = load_lqr_shadow(str(tmp_path / "x.h5")) or {}
    assert record["handed_back"] == "operator stop (Ctrl-C)"
    assert record["handed_back_at"] is not None
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert board.state["LQR1.INIT"] == "ONE"


def test_the_lqr_is_reset_straight_after_the_report_goes_back(tmp_path: Path):
    board = ClosedBoard(tmp_path)
    _run(board)
    c = board.calls

    # Nothing in between: a GEN read there once took 41 ms to answer.
    back = c.index(("put", "OUTENC1.VAL", "PID.REAL_OUTPUT"))
    assert c[back + 1] == ("put", "LQR1.INIT", "ONE")


def test_a_stopped_run_still_reports_over_the_whole_capture(tmp_path: Path):
    config = dataclasses.replace(_config(tmp_path), window=(1.5, 32.6667))
    board = StoppableBoard(tmp_path)

    async def run() -> None:
        stop = asyncio.Event()
        stopping = _stop_once_polled(board, stop)
        await run_drive(
            config, panda=board, close_lqr=True, lqr_watchdog=False, stop=stop
        )
        await stopping

    asyncio.run(run())

    report = (config.latest_run_dir() / "report.md").read_text()
    assert "STOPPED BY THE OPERATOR (Ctrl-C) on x" in report
    assert "Handed back: operator stop (Ctrl-C)" in report


def test_the_first_ctrl_c_asks_to_stop_and_the_second_abandons():
    import os
    import signal

    from janus_motus.__main__ import stop_on_ctrl_c

    async def run() -> tuple[bool, bool]:
        stop = asyncio.Event()
        first = second = False
        try:
            with stop_on_ctrl_c(stop):
                os.kill(os.getpid(), signal.SIGINT)
                await asyncio.wait_for(stop.wait(), timeout=1.0)
                first = True  # still running: the run winds itself down
                os.kill(os.getpid(), signal.SIGINT)
                await asyncio.sleep(1.0)
        except asyncio.CancelledError:
            second = True
        return first, second

    assert asyncio.run(run()) == (True, True)


# --- putting the board back whatever happens ---------------------------------


def test_a_refused_put_does_not_stop_the_rest_being_put_back(tmp_path: Path):
    class Refusing(ClosedBoard):
        async def put(self, field: str, value: str | list[str]) -> None:
            if field == "PGEN2.TABLE" and self.state.get("LQR1.INIT") == "ONE":
                raise RuntimeError("ERR table refused")  # on the way back
            await super().put(field, value)

    board = Refusing(tmp_path)
    with pytest.raises(RuntimeError, match="table refused"):
        _run(board)

    # Everything after the refused put still went back.
    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert board.state["LQR1.INIT"] == "ONE"
    assert board.state["LQR1.SP0"] == "ZERO"
    assert board.state["LQR1.POS0"] == "ZERO"
    assert board.state["PGEN2.ENABLE"] == "ZERO"
    assert board.scales["INENC1.VAL"] == "1"


def test_a_second_ctrl_c_during_teardown_still_puts_everything_back(
    tmp_path: Path,
):
    # As 2026-10-09 13:48 likely went: the run is putting things back when
    # it is cancelled. That left the LQR wired and the encoders scaled.
    class SlowBack(ClosedBoard):
        async def put(self, field: str, value: str | list[str]) -> None:
            if field == "PGEN2.TABLE" and self.state.get("LQR1.INIT") == "ONE":
                await asyncio.sleep(0.05)
            await super().put(field, value)

    board = SlowBack(tmp_path)

    async def run() -> None:
        task = asyncio.ensure_future(
            run_trajectory_capture(
                board, CLOSED_RIG, TRAJECTORY, "x.h5", close_lqr=True
            )
        )
        while ("put", "LQR1.INIT", "ONE") not in board.calls[10:]:
            await asyncio.sleep(0.001)
        await asyncio.sleep(0.01)  # inside the slow table put
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(run())

    assert board.state["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert board.state["LQR1.SP0"] == "ZERO"
    assert board.state["LQR1.POS0"] == "ZERO"
    assert board.state["PGEN2.ENABLE"] == "ZERO"
    assert board.scales["INENC1.VAL"] == "1"
    assert ("disarm",) in board.calls


def test_every_command_has_a_time_limit():
    from janus_motus.panda import COMMAND_TIMEOUT_S, TABLE_TIMEOUT_S, Panda

    class Client:
        def __init__(self) -> None:
            self.timeouts: list[float | None] = []

        async def send(self, command: object, timeout: float | None = None) -> str:
            self.timeouts.append(timeout)
            return "0"

    panda = Panda("nowhere")
    client = Client()
    panda._client = client  # type: ignore[assignment]  # noqa: SLF001

    async def run() -> None:
        await panda.put("PGEN1.ENABLE", "ZERO")
        await panda.put("PGEN1.TABLE", ["1", "2"])
        await panda.get("INENC1.VAL")
        await panda.get_list("PGEN1.TABLE")
        await panda.disarm()

    asyncio.run(run())
    assert client.timeouts == [
        COMMAND_TIMEOUT_S,
        TABLE_TIMEOUT_S,
        COMMAND_TIMEOUT_S,
        TABLE_TIMEOUT_S,
        COMMAND_TIMEOUT_S,
    ]


def _kill_recorder(board: ClosedBoard) -> Callable[[str], Awaitable[None]]:
    async def kill(why: str) -> None:
        board.calls.append(("kill", why))

    return kill


def test_a_trip_kills_the_ck3m_motors_before_handing_back(tmp_path: Path):
    # 60 um off the setpoint, past abort_error 50 um.
    board = ClosedBoard(tmp_path, u0=100.0, position=-60_000 / 0.256)
    asyncio.run(
        run_trajectory_capture(
            board,
            CLOSED_RIG,
            TRAJECTORY,
            "x.h5",
            close_lqr=True,
            trip_kill=_kill_recorder(board),
        )
    )

    c = board.calls
    kills = [x for x in c if x[0] == "kill"]
    assert len(kills) == 1 and kills[0][1].startswith("watchdog: following error")
    assert c.index(kills[0]) < c.index(("put", "OUTENC1.VAL", "PID.REAL_OUTPUT"))


def test_a_clean_run_kills_nothing(tmp_path: Path):
    board = ClosedBoard(tmp_path)
    asyncio.run(
        run_trajectory_capture(
            board,
            CLOSED_RIG,
            TRAJECTORY,
            "x.h5",
            close_lqr=True,
            trip_kill=_kill_recorder(board),
        )
    )
    assert not [x for x in board.calls if x[0] == "kill"]


def test_a_failed_run_with_the_lqr_driving_kills_too(tmp_path: Path):
    class Failing(ClosedBoard):
        async def capture(
            self, file_path: str, start: Callable[[], Awaitable[None]]
        ) -> list[str]:
            await start()
            raise RuntimeError("capture failed")

    board = Failing(tmp_path)
    with pytest.raises(RuntimeError, match="capture failed"):
        asyncio.run(
            run_trajectory_capture(
                board,
                CLOSED_RIG,
                TRAJECTORY,
                "x.h5",
                close_lqr=True,
                trip_kill=_kill_recorder(board),
            )
        )
    c = board.calls
    assert ("kill", "the run failed part way") in c
    assert c.index(("kill", "the run failed part way")) < c.index(
        ("put", "OUTENC1.VAL", "PID.REAL_OUTPUT")
    )
