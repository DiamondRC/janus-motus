"""
Injection test: safety interlocks, profile shape, and restoring the wiring.
"""

import asyncio

import numpy as np
import pytest
from tests.test_drive import FakePanda

from janus_motus.bypass import (
    MAX_SWITCH_STEP,
    InjectionSpec,
    injection,
    run_injection,
    to_table,
)
from janus_motus.rig import AxisWiring, PidSpec, RigSpec

RIG = RigSpec(
    name="testrig",
    panda_address="panda-test",
    sample_rate_hz=20000.0,
    axes=(
        AxisWiring("x", "INENC1.VAL", 500.0, safe_travel=6e5, encoder_out="OUTENC1"),
    ),
    command_source="PGEN1.OUT",
    pgen_block="PGEN1",
    clock_block="CLOCK1",
    capture_clock="CLOCK2",
    calc_block="CALC1",
    pid=PidSpec("PID1", 10000.0, "PGEN1.OUT", "INENC1.VAL"),
)

SPEC = InjectionSpec(amplitude=3000.0, ramp=3.0, dwell=1.0)


class RigPanda(FakePanda):
    """
    A FakePanda that answers the numeric reads the injection makes.
    """

    def __init__(self, encoder: float = -20000.0, drift: float = 0.0, **kw: object):
        super().__init__(**kw)  # type: ignore[arg-type]
        self.encoder = encoder
        self.drift = drift  # how far the stage moves once the table is loaded
        self.tables: list[list[str]] = []

    async def put(self, field: str, value: str | list[str]) -> None:
        if not isinstance(value, str):
            self.tables.append(list(value))
        await super().put(field, value)

    # Only the fields the real board actually exposes. Anything else raises,
    # so invented syntax fails here instead of on the rig.
    FIELDS = {
        "OUTENC1.VAL": "PID.REAL_OUTPUT",  # a pos_mux: reads back a NAME
        "PID.REAL_OUTPUT": "0",  # the value lives on the source
    }

    async def get(self, field: str) -> str:
        self.calls.append(("get", field))
        if field == "INENC1.VAL":
            return str(self.encoder)
        if field == "CALC1.OUT":
            # sign x encoder + whatever PGEN is emitting. PGEN emits nothing
            # until enabled, which is the whole point of the ordering.
            pos = self.encoder + (self.drift if self.tables else 0.0)
            return str(self.calc_sign * pos + (self.table[0] if self.pgen_on else 0.0))
        if field not in self.FIELDS:
            raise AssertionError(f"{field}? -> ERR No such attribute")
        return self.FIELDS[field]

    @property
    def calc_sign(self) -> float:
        types = [c for c in self.calls if c[:2] == ("put", "CALC1.TYPEA")]
        return -1.0 if types and types[-1][2] == "-Value" else 1.0

    @property
    def pgen_on(self) -> bool:
        on = [c for c in self.calls if c[:2] == ("put", "PGEN1.ENABLE")]
        return bool(on) and on[-1][2] == "ONE"

    @property
    def table(self) -> list[float]:
        return [float(v) for v in self.tables[-1]] if self.tables else [0.0]


def test_the_profile_starts_and_ends_at_zero():
    # Routing the injection in and out of circuit must be a no-op at the
    # instant of the switch, or the switch itself kicks the stage.
    v = injection(SPEC, 1000.0)

    assert v[0] == 0.0
    assert v[-1] == 0.0
    assert abs(float(v.max()) - 3000.0) < 1e-9


def test_the_profile_has_no_steps():
    v = injection(SPEC, 10000.0)
    # 3000 counts over 3 s at 10 kHz is 0.1 counts per sample.
    assert float(np.abs(np.diff(v)).max()) < 0.2


def test_a_step_injection_is_refused():
    with pytest.raises(ValueError, match="kick the stage"):
        InjectionSpec(amplitude=3000.0, ramp=0.0, dwell=1.0)


def test_a_zero_injection_is_refused():
    with pytest.raises(ValueError, match="tests nothing"):
        InjectionSpec(amplitude=0.0, ramp=1.0, dwell=1.0)


def test_the_encoder_stays_in_the_loop():
    # The whole safety argument: OUTENC must read encoder + injection, never
    # the injection alone, or the controller has no feedback and winds up.
    panda = RigPanda()
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(3), "i.h5"))
    c = panda.calls

    assert ("put", "CALC1.INPA", "INENC1.VAL") in c
    assert ("put", "CALC1.TYPEA", "Value") in c
    assert ("put", "CALC1.INPB", "PGEN1.OUT") in c
    assert ("put", "OUTENC1.VAL", "CALC1.OUT") in c
    # OUTENC is never pointed straight at PGEN.
    assert ("put", "OUTENC1.VAL", "PGEN1.OUT") not in c


def test_the_loop_is_held_in_reset_throughout():
    panda = RigPanda()
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(1), "i.h5"))
    c = panda.calls

    assert ("put", "PID1.INIT", "ONE") in c
    assert ("put", "PID1.INIT", "ZERO") not in c


def test_the_output_is_rewired_last_and_restored_first():
    panda = RigPanda()
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(1), "i.h5"))
    c = panda.calls
    rewire = c.index(("put", "OUTENC1.VAL", "CALC1.OUT"))
    restore = c.index(("put", "OUTENC1.VAL", "PID.REAL_OUTPUT"))

    # The window where the rig is wired differently is as short as possible:
    # armed first, handed over, captured, handed straight back.
    assert panda.index(("arm",)) < rewire < restore
    assert restore > c.index(("capture", "i.h5"))


def test_the_wiring_is_restored_even_when_the_capture_fails():
    panda = RigPanda(fail_capture=True)
    with pytest.raises(RuntimeError, match="capture failed"):
        asyncio.run(run_injection(panda, RIG, "x", np.zeros(1), "i.h5"))

    assert ("put", "OUTENC1.VAL", "PID.REAL_OUTPUT") in panda.calls
    assert ("disarm",) in panda.calls


def test_encoder_sign_can_be_flipped():
    # +1 is the deltabot's convention; -1 was positive feedback and ran away.
    panda = RigPanda()
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(1), "i.h5", encoder_sign=-1))

    assert ("put", "CALC1.TYPEA", "-Value") in panda.calls


def test_a_stale_calc_source_is_refused():
    # If OUTENC already reads from CALC a previous run did not clean up, and
    # restoring "CALC1.OUT" would cement the test wiring permanently.
    class Stale(RigPanda):
        async def get(self, field: str) -> str:
            if field == "OUTENC1.VAL":
                self.calls.append(("get", field))
                return "CALC1.OUT"
            return await super().get(field)

    with pytest.raises(ValueError, match="already reads from CALC1"):
        asyncio.run(run_injection(Stale(), RIG, "x", np.zeros(1), "i.h5"))


def test_an_axis_without_an_encoder_out_is_refused():
    rig = RigSpec(
        name="t",
        panda_address="p",
        sample_rate_hz=20000.0,
        axes=(AxisWiring("x", "INENC1.VAL", 500.0, safe_travel=6e5),),
        command_source="PGEN1.OUT",
        pgen_block="PGEN1",
        clock_block="CLOCK1",
    )
    with pytest.raises(ValueError, match="no encoder_out"):
        asyncio.run(run_injection(RigPanda(), rig, "x", np.zeros(1), "i.h5"))


def test_table_rows_are_integers():
    assert to_table(injection(SPEC, 100.0))[0] == "0"
    assert all(r.lstrip("-").isdigit() for r in to_table(injection(SPEC, 100.0)))


def test_a_rewire_that_would_step_the_report_is_refused():
    """
    The failure that cost 4.2 mm of travel: the report must not jump when the
    output is handed over. Here the stage moves after the bias is computed,
    so the bias no longer cancels the encoder and the guard must fire.
    """

    panda = RigPanda(encoder=-20000.0, drift=MAX_SWITCH_STEP + 5000)

    with pytest.raises(ValueError, match="step the reported position"):
        asyncio.run(run_injection(panda, RIG, "x", np.zeros(1), "i.h5"))

    # Even refused, the wiring goes back.
    assert ("put", "OUTENC1.VAL", "PID.REAL_OUTPUT") in panda.calls


def test_a_small_drift_is_tolerated():
    panda = RigPanda(encoder=-20000.0, drift=200.0)
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(1), "i.h5"))

    assert ("put", "OUTENC1.VAL", "CALC1.OUT") in panda.calls


def test_the_table_is_biased_so_the_report_is_continuous():
    panda = RigPanda(encoder=-20000.0)
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(4), "i.h5"))

    # reported = encoder + table, and must start where the controller was
    # already being told it was (0), so the table carries +20,000 to cancel
    # the encoder's -20,000.
    assert panda.tables, "no table was sent"
    assert [int(v) for v in panda.tables[0]] == [20000] * 4
    assert ("put", "OUTENC1.VAL", "CALC1.OUT") in panda.calls


def test_the_reported_value_is_read_from_the_mux_source():
    """
    A pos_mux reads back the NAME of its source, and has no attribute holding
    that source's value: 'OUTENC1.VAL.VAL?' is 'ERR No such attribute' on the
    real board. The value has to be read from the source field.
    """

    panda = RigPanda()
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(1), "i.h5"))
    reads = [c[1] for c in panda.calls if c[0] == "get"]

    assert "OUTENC1.VAL" in reads  # the mux, for the source name
    assert "PID.REAL_OUTPUT" in reads  # the source, for its value
    assert not any(r.endswith(".VAL.VAL") for r in reads)


def test_a_constant_mux_source_carries_no_field_to_read():
    # A mux parked on ZERO has no field behind it; reading one would error.
    class Parked(RigPanda):
        FIELDS = {"OUTENC1.VAL": "ZERO", "CALC1.OUT": "0"}

    panda = Parked()
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(1), "i.h5"))

    assert ("get", "ZERO") not in panda.calls


def test_pgen_starts_before_the_output_is_handed_over():
    """
    PGEN.OUT is zero while PGEN is disabled, so CALC carries the encoder term
    alone until the table plays. Handing the output over first steps the
    report by the whole encoder reading -- which is what cost 4.2 mm.
    """

    panda = RigPanda(encoder=-20000.0)
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(4), "i.h5"))
    c = panda.calls

    assert c.index(("put", "PGEN1.ENABLE", "ONE")) < c.index(
        ("put", "OUTENC1.VAL", "CALC1.OUT")
    )


def test_the_report_is_continuous_across_the_handover():
    # encoder -20,000 with a bias of +20,000 means CALC reads 0 at the switch,
    # matching the 0 the controller was already being told. If the handover
    # happened before PGEN started, CALC would read -20,000 and the guard
    # would fire.
    panda = RigPanda(encoder=-20000.0)
    asyncio.run(run_injection(panda, RIG, "x", np.zeros(4), "i.h5"))

    assert [float(v) for v in panda.tables[0]] == [20000.0] * 4
    assert ("put", "OUTENC1.VAL", "CALC1.OUT") in panda.calls
