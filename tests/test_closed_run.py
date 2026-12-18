"""
The controller-agnostic guarded run with the SERVO_PID loop, against a board
faked at its fields: the PID's reference in nm around the measured rest, its
output checked as already routed, released only with the watchdog running,
handed back with INIT, a trip killing the motors; and the percentile sweep.
"""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable
from pathlib import Path

import h5py
import numpy as np
import pytest

from janus_motus.closed_run import GuardSettings, error_stats, run_closed
from janus_motus.loops import ServoLoop
from rigs import deltabot
from test_nn_run import REST, Kill


class PidBoard:
    """
    The idle state: OUTENC1 on the PID's output, OUTENC2/3 ZERO; the stage at
    rest; the PID's output 'pid_output' once released. Capture: the stage
    3 counts behind the reference (converted from nm).
    """

    def __init__(self, pid_output: int = 0, outenc1: str = "SERVO_PID.OUTPUT"):
        self.fields: dict[str, str] = {
            "OUTENC1.VAL": outenc1,
            "OUTENC2.VAL": "ZERO",
            "OUTENC3.VAL": "ZERO",
            "SERVO_PID1.OVERRUN": "0",
            **{k: str(v) for k, v in REST.items()},
            **{f"INENC{i}.HEALTH": "OK" for i in (1, 2, 3)},
        }
        self.pid_output = pid_output
        self.puts: list[tuple[str, str]] = []
        self.tables: dict[str, list[str]] = {}

    async def get(self, field: str) -> str:
        if (
            field == "SERVO_PID1.OUTPUT"
            and self.fields.get("SERVO_PID1.INIT") == "ZERO"
        ):
            return str(self.pid_output)
        if field == "SERVO_PID1.OUTPUT":
            return "0"
        return self.fields.get(field, "0")

    async def put(self, field: str, value: str | list[str]) -> None:
        if isinstance(value, list):
            self.tables[field] = value
            value = f"table[{len(value)}]"
        self.puts.append((field, value))
        self.fields[field] = value
        if field.startswith("PGEN") and field.endswith(".ENABLE") and value == "ONE":
            table = self.tables.get(field.replace("ENABLE", "TABLE"))
            if table:
                self.fields[field.replace("ENABLE", "OUT")] = table[0]

    async def disarm(self) -> None:
        self.puts.append(("disarm", ""))

    async def capture(self, file_path: str, start: Callable[[], Awaitable[None]]):  # type: ignore[no-untyped-def]
        await start()
        await asyncio.sleep(0.05)
        ref = np.asarray(self.tables["PGEN1.TABLE"], np.int64)  # nm
        pos = np.round(ref * 1000 / 256).astype(np.int64) - 3
        with h5py.File(file_path, "w") as f:
            f["INENC1.VAL.Value"] = pos
            f["PGEN1.OUT.Value"] = ref
            f["SERVO_PID.OUTPUT.Value"] = np.full(len(ref), self.pid_output)
            f["PCAP.TS_START.Value"] = np.arange(len(ref)) * 1e-4
        return [file_path]

    def index(self, put: tuple[str, str]) -> int:
        return self.puts.index(put)


def _run(board: PidBoard, tmp_path: Path, motion: np.ndarray, **guard: float):  # type: ignore[no-untyped-def]
    kill = Kill()
    result = asyncio.run(
        run_closed(
            board,  # type: ignore[arg-type]
            deltabot(),
            ServoLoop(deltabot()),
            motion,
            tmp_path / "pid",
            10_000.0,
            GuardSettings(**guard),  # type: ignore[arg-type]
            echo=lambda _: None,
            kill=kill,
        )
    )
    return result, kill


def _motion() -> np.ndarray:
    return np.concatenate([np.zeros(200), np.linspace(0, 2.0, 300), np.full(200, 2.0)])[
        :, None
    ]


def test_the_pid_takes_the_stage_from_its_rest_and_gives_it_back(tmp_path):
    board = PidBoard(pid_output=5)
    result, kill = _run(board, tmp_path, _motion())
    assert not result.tripped and kill.calls == [] and result.kind == "servo"
    # The reference in nm (setpoint_pm 1000), absolute: the rest plus the motion.
    rest_nm = REST["INENC1.VAL"] * 0.256
    table = [int(v) for v in board.tables["PGEN1.TABLE"]]
    assert table[0] == round(rest_nm) and table[-1] == round(rest_nm + 2000)
    # Primed (a one-row table) before its full table, so it starts there.
    tables = [k for k, (f, v) in enumerate(board.puts) if f == "PGEN1.TABLE"]
    assert board.puts[tables[0]][1] == "table[1]" and len(tables) == 2
    # Gains loaded with INIT held; released after the guard started; INIT back.
    kp = next(k for k, (f, _) in enumerate(board.puts) if f == "SERVO_PID1.KP_I")
    assert board.index(("SERVO_PID1.INIT", "ONE")) < kp
    release = board.index(("SERVO_PID1.INIT", "ZERO"))
    assert board.puts.index(("SERVO_PID1.INIT", "ONE"), release) > release
    assert board.fields["SERVO_PID1.INIT"] == "ONE"
    # Nothing switched: OUTENC1 already carries the PID.
    assert not [f for f, _ in board.puts if f.startswith("OUTENC")]
    # 3 counts behind: 0.768 nm everywhere, the percentile sweep included.
    s = result.stats["x"]
    for key in (
        "rms_error_nm",
        "p50_error_nm",
        "p95_error_nm",
        "p99_error_nm",
        "max_error_nm",
    ):
        assert s[key] == pytest.approx(0.768, abs=0.3)
    assert (result.record / "result.json").exists()


def test_a_pid_output_past_the_limit_trips_kills_and_resets(tmp_path):
    board = PidBoard(pid_output=900)
    result, kill = _run(board, tmp_path, _motion(), max_output=500.0)
    assert result.tripped and "SERVO_PID1.OUTPUT 900 past the 500 limit" in str(
        result.watch.trip
    )
    assert kill.calls and board.fields["SERVO_PID1.INIT"] == "ONE"


def test_the_pid_refuses_when_its_outenc_carries_something_else(tmp_path):
    board = PidBoard(outenc1="ZERO")
    with pytest.raises(ValueError, match="run 'janus-motus reset'"):
        _run(board, tmp_path, _motion())
    assert ("SERVO_PID1.INIT", "ZERO") not in board.puts


def test_the_pid_drives_one_axis_only(tmp_path):
    with pytest.raises(ValueError, match=r"must be \[N, 1\]"):
        _run(PidBoard(), tmp_path, np.zeros((100, 3)))


def test_the_percentile_sweep():
    e = np.arange(1, 101, dtype=float)  # |e| 1..100
    s = error_stats(-e, np.array([-3.0, 7.0]))
    assert s["p50_error_nm"] == pytest.approx(50.5)
    assert s["p95_error_nm"] == pytest.approx(95.05)
    assert s["p99_error_nm"] == pytest.approx(99.01)
    assert s["max_error_nm"] == 100.0 and (s["min_output"], s["max_output"]) == (-3, 7)
