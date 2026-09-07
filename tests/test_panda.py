"""
Open-loop wiring orchestration: sequence, and restore even on failure.
"""

import asyncio
from collections.abc import Awaitable, Callable

import pytest
from janus_motus.panda import run_axis_capture
from janus_motus.rig import AxisWiring, RigSpec

RIG = RigSpec(
    name="testrig",
    panda_address="panda-test",
    sample_rate_hz=20000.0,
    axes=(
        AxisWiring("x", "FMC_ACQ427.OUT.VAL1", "INENC1.VAL", 500.0),
        AxisWiring("y", "FMC_ACQ427.OUT.VAL2", "INENC2.VAL", 500.0),
    ),
    command_source="PGEN.OUT",
    pgen_block="PGEN",
    clock_block="CLOCK1",
)


class FakePanda:
    """
    Records every operation; can fail mid-capture to test restore.
    """

    def __init__(self, fail_capture: bool = False):
        self.calls: list[tuple[str, ...]] = []
        self.fail_capture = fail_capture

    async def put(self, field: str, value: str | list[str]) -> None:
        rendered = value if isinstance(value, str) else f"table[{len(value)}]"
        self.calls.append(("put", field, rendered))

    async def get(self, field: str) -> str:
        self.calls.append(("get", field))
        return "BRETT_PID.REAL_OUTPUT"

    async def disarm(self) -> None:
        self.calls.append(("disarm",))

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        self.calls.append(("arm",))
        await start()
        self.calls.append(("capture", file_path))
        if self.fail_capture:
            raise RuntimeError("capture failed")

        return [file_path]

    def index(self, call: tuple[str, ...]) -> int:
        return self.calls.index(call)


def test_wiring_routes_captures_and_restores():
    panda = FakePanda()
    files = asyncio.run(
        run_axis_capture(panda, RIG, "x", ["0", "1", "0"], 4, "/tmp/x.h5")
    )

    assert files == ["/tmp/x.h5"]
    c = panda.calls
    # Saved the DAC's original source before touching it.
    assert c[0] == ("get", "FMC_ACQ427.OUT.VAL1")
    # Routed PGEN into the axis DAC and froze the PID.
    assert ("put", "FMC_ACQ427.OUT.VAL1", "PGEN.OUT") in c
    # Uploaded the table and captured every encoder + the command.
    assert ("put", "PGEN.TABLE", "table[3]") in c
    assert ("put", "INENC1.VAL.CAPTURE", "Value") in c
    assert ("put", "INENC2.VAL.CAPTURE", "Value") in c
    assert ("put", "PGEN.OUT.CAPTURE", "Value") in c
    # Armed before the excitation started (no missed samples).
    assert panda.index(("arm",)) < panda.index(("put", "PGEN.ENABLE", "ONE"))
    # Restored closed-loop routing at the end.
    assert ("put", "FMC_ACQ427.OUT.VAL1", "BRETT_PID.REAL_OUTPUT") in c
    assert ("disarm",) in c


def test_restore_runs_even_when_capture_fails():
    panda = FakePanda(fail_capture=True)
    with pytest.raises(RuntimeError, match="capture failed"):
        asyncio.run(
            run_axis_capture(panda, RIG, "x", ["0", "1"], 2, "/tmp/x.h5")
        )

    c = panda.calls
    # The DAC mux is put back and the PID released despite the failure.
    assert ("put", "FMC_ACQ427.OUT.VAL1", "BRETT_PID.REAL_OUTPUT") in c
    assert ("put", "PGEN.ENABLE", "ZERO") in c
    assert ("disarm",) in c
