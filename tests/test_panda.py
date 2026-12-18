"""
Open-loop wiring orchestration: sequence, and restore even on failure.
"""

import asyncio
import dataclasses
from collections.abc import Awaitable, Callable

import pytest
from tests.fakes import BitWordsMixin

from janus_motus.panda import run_axis_capture
from janus_motus.rig import AxisWiring, RigSpec

RIG = RigSpec(
    name="testrig",
    panda_address="panda-test",
    sample_rate_hz=20000.0,
    axes=(
        AxisWiring("x", "INENC1.VAL", 500.0, dac="OUTENC1.VAL", safe_travel=600000.0),
        AxisWiring("y", "INENC2.VAL", 500.0, dac="OUTENC2.VAL", safe_travel=600000.0),
        AxisWiring("z", "INENC3.VAL", 500.0, safe_travel=600000.0),
    ),
    command_source="PGEN.OUT",
    pgen_block="PGEN",
    clock_block="CLOCK1",
)

# The board as janus finds it: OUTENC1 carries the (reset) PID's output,
# OUTENC2 is set up the same way and idles at ZERO.
BOARD = {
    "OUTENC1.VAL": "PID.REAL_OUTPUT",
    "OUTENC2.VAL": "ZERO",
    "PID.REAL_OUTPUT": "0",
    "INENC2.VAL": "1234567",
    "PGEN.OUT": "0",
    **{f"OUTENC{i}.PROTOCOL": "BISS" for i in (1, 2)},
    **{f"OUTENC{i}.BITS": "32" for i in (1, 2)},
    **{f"OUTENC{i}.ENCODING": "Signed Binary" for i in (1, 2)},
}


class FakePanda(BitWordsMixin):
    """
    Records every operation over a dict of fields; can fail mid-capture.
    """

    def __init__(self, fail_capture: bool = False, board: dict[str, str] | None = None):
        self.calls: list[tuple[str, ...]] = []
        self.fail_capture = fail_capture
        self.fields = {**BOARD, **(board or {})}
        self.on_start: Callable[[], Awaitable[None]] | None = None

    async def put(self, field: str, value: str | list[str]) -> None:
        rendered = value if isinstance(value, str) else f"table[{len(value)}]"
        self.calls.append(("put", field, rendered))
        if isinstance(value, str):
            self.fields[field] = value

    async def get(self, field: str) -> str:
        self.calls.append(("get", field))
        return self.fields.get(field, "0")

    async def disarm(self) -> None:
        self.calls.append(("disarm",))

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        self.calls.append(("arm",))
        self.touch(file_path)
        await start()
        if self.on_start is not None:
            await self.on_start()
        self.calls.append(("capture", file_path))
        if self.fail_capture:
            raise RuntimeError("capture failed")

        return [file_path]

    def index(self, call: tuple[str, ...]) -> int:
        return self.calls.index(call)

    def puts(self) -> list[tuple[str, ...]]:
        return [c for c in self.calls if c[0] == "put"]


def test_wiring_routes_captures_and_restores():
    panda = FakePanda()
    files = asyncio.run(run_axis_capture(panda, RIG, "x", ["0", "1", "0"], 1, "x.h5"))

    assert files == ["x.h5"]
    c = panda.calls
    # PGEN played a zero table before the real one, so OUT is 0 at the switch.
    assert panda.index(("put", "PGEN.TABLE", "table[1]")) < panda.index(
        ("put", "PGEN.TABLE", "table[3]")
    )
    # PGEN straight into x's amplifier command; y's command held at zero.
    assert ("put", "OUTENC1.VAL", "PGEN.OUT") in c
    assert ("put", "OUTENC2.VAL", "ZERO") in c
    # Every encoder and the command captured.
    assert ("put", "INENC1.VAL.CAPTURE", "Value") in c
    assert ("put", "INENC2.VAL.CAPTURE", "Value") in c
    assert ("put", "PGEN.OUT.CAPTURE", "Value") in c
    # Armed before the excitation started (no missed samples).
    enable = ("put", "PGEN.ENABLE", "ONE")
    last_enable = len(c) - 1 - c[::-1].index(enable)  # the first zeroes PGEN
    assert panda.index(("arm",)) < last_enable
    # Both outputs back as found, x's before PGEN stops.
    assert panda.fields["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert panda.fields["OUTENC2.VAL"] == "ZERO"
    last = len(c) - 1 - c[::-1].index(("put", "PGEN.ENABLE", "ZERO"))
    assert panda.index(("put", "OUTENC1.VAL", "PID.REAL_OUTPUT")) < last
    assert c[-1] == ("disarm",)


def test_driving_y_holds_x_at_zero():
    panda = FakePanda()
    asyncio.run(run_axis_capture(panda, RIG, "y", ["0", "1", "0"], 1, "y.h5"))

    assert ("put", "OUTENC2.VAL", "PGEN.OUT") in panda.calls
    assert ("put", "OUTENC1.VAL", "ZERO") in panda.calls
    assert panda.fields["OUTENC1.VAL"] == "PID.REAL_OUTPUT"


def test_restore_runs_even_when_capture_fails():
    panda = FakePanda(fail_capture=True)
    with pytest.raises(RuntimeError, match="capture failed"):
        asyncio.run(run_axis_capture(panda, RIG, "x", ["0", "1"], 1, "x.h5"))

    assert panda.fields["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert panda.fields["OUTENC2.VAL"] == "ZERO"
    assert panda.fields["PGEN.ENABLE"] == "ZERO"
    assert ("disarm",) in panda.calls


def test_an_output_not_set_up_like_outenc1_is_refused():
    panda = FakePanda(board={"OUTENC2.PROTOCOL": "Quadrature", "OUTENC2.BITS": "0"})
    with pytest.raises(ValueError, match="OUTENC2.PROTOCOL is 'Quadrature'"):
        asyncio.run(run_axis_capture(panda, RIG, "y", ["0", "1"], 1, "y.h5"))

    assert panda.puts() == []


def test_a_switch_that_would_step_the_command_is_refused():
    # OUTENC2 still passing its encoder through: zeroing it is a huge step.
    panda = FakePanda(board={"OUTENC2.VAL": "INENC2.VAL"})
    with pytest.raises(ValueError, match="OUTENC2.VAL from INENC2.VAL"):
        asyncio.run(run_axis_capture(panda, RIG, "x", ["0", "1"], 1, "x.h5"))

    assert ("arm",) not in panda.calls
    assert panda.fields["OUTENC1.VAL"] == "PID.REAL_OUTPUT"
    assert panda.fields["OUTENC2.VAL"] == "INENC2.VAL"


def test_pgen_that_will_not_reach_zero_is_refused():
    panda = FakePanda(board={"PGEN.OUT": "37"})
    with pytest.raises(RuntimeError, match="did not reach 0"):
        asyncio.run(run_axis_capture(panda, RIG, "x", ["0", "1"], 1, "x.h5"))

    assert ("put", "OUTENC1.VAL", "PGEN.OUT") not in panda.calls


def test_an_axis_without_a_command_output_is_refused():
    with pytest.raises(ValueError, match="no dac"):
        asyncio.run(run_axis_capture(FakePanda(), RIG, "z", ["0"], 1, "z.h5"))


def test_stop_takes_the_drive_off_and_keeps_the_capture():
    panda = FakePanda()
    stop = asyncio.Event()

    async def _press() -> None:
        stop.set()
        await asyncio.sleep(0)

    panda.on_start = _press
    files = asyncio.run(run_axis_capture(panda, RIG, "x", ["0", "1"], 1, "x.h5", stop))

    assert files == ["x.h5"]
    assert ("put", "OUTENC1.VAL", "ZERO") in panda.calls
    assert panda.fields["OUTENC1.VAL"] == "PID.REAL_OUTPUT"


def test_clock_sync_starts_pgen_and_pcap_clocks_on_one_write():
    rig = dataclasses.replace(
        RIG, capture_clock="CLOCK2", open_loop_rate_hz=20000.0, clock_sync="BITS"
    )
    rig = dataclasses.replace(rig, sample_rate_hz=40000.0)
    panda = FakePanda()

    asyncio.run(run_axis_capture(panda, rig, "x", ["0", "1", "0"], 1, "x.h5"))

    puts = [c[1:] for c in panda.calls if c[0] == "put"]
    start = puts.index(("BITS.A", "1"))
    # Both parked on the sync bit, held low, before either period is set.
    assert puts.index(("BITS.A", "0")) < puts.index(("CLOCK1.ENABLE", "BITS.OUTA"))
    for clock, period in (("CLOCK1", "50"), ("CLOCK2", "25")):
        assert puts.index((f"{clock}.ENABLE", "BITS.OUTA")) < start
        assert puts.index((f"{clock}.PERIOD", period)) < start
        assert (f"{clock}.ENABLE", "ONE") not in puts
    # Nothing restarts either clock once they run.
    assert not [
        p
        for p in puts[start + 1 :]
        if p[0].startswith("CLOCK") and not p[0].endswith("ENABLE")
    ]
    assert puts[-1] == ("BITS.A", "0") or ("BITS.A", "0") in puts[start + 1 :]


def test_without_clock_sync_each_clock_is_enabled_on_its_own():
    panda = FakePanda()

    asyncio.run(run_axis_capture(panda, RIG, "x", ["0", "1", "0"], 1, "x.h5"))

    assert ("put", "CLOCK1.ENABLE", "ONE") in panda.calls
    assert not [c for c in panda.calls if c[:2] == ("put", "BITS.A")]
