"""
Inject a position offset into the encoder output, bypassing the PID.

Discriminates a fault in the control stage from one downstream of it. The PID
is held in reset and a known offset is added to the position the rig reports
to its controller; if the stage follows, everything below OUTENC works and the
problem is in the PID stage.

SAFETY. The servo loop closes through the mechanics: the controller drives the
motor to null the position OUTENC reports, and normally that report derives
from the real encoder, so motion feeds back. Sourcing OUTENC straight from
PGEN breaks that feedback and the controller winds up without limit. This
module therefore never does that. It routes

    OUTENC.VAL <- CALC(-encoder + injection)

so the real encoder stays in the loop and the stage moves by the injection and
then stops.

Two things this got wrong on the deltabot the first time, both now guarded:

- The encoder term must ADD, not subtract. Negating it made the report drive
  the stage further from where the controller wanted it: positive feedback,
  4.2 mm of travel at 620 mm/s. 'encoder_sign' defaults to +1 accordingly; a
  run that walks away instead of settling is that sign being wrong for the rig.

- The reported position must be CONTINUOUS across the rewire. It is not enough
  for the injection to start at zero: CALC also carries the encoder term, so
  switching from a PID output of 0 to '-encoder + 0' stepped the report by
  67,000 counts (17 um) and the controller slammed the motor before the
  injection had started at all. The table is therefore biased by the encoder
  read immediately before switching, so the report starts where it left off.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from janus_motus.following import stamp_bit_names
from janus_motus.panda import (
    MAX_SWITCH_STEP,
    Connection,
    arm_bit_words,
    configure_clock,
    link_bits,
    source_value,
)
from janus_motus.rig import RigSpec

Array = NDArray[np.float64]


@dataclass(frozen=True)
class InjectionSpec:
    """
    A slow symmetric ramp, held at each end.
    """

    amplitude: float  # peak injected offset in encoder counts
    ramp: float  # seconds to travel from zero to the peak
    dwell: float  # seconds held at zero and at the peak

    def __post_init__(self) -> None:
        if self.amplitude == 0.0:
            raise ValueError("A zero injection tests nothing")

        if self.ramp <= 0.0:
            raise ValueError(
                f"ramp must be positive, got {self.ramp}; a step would "
                "kick the stage rather than test its response"
            )

    @property
    def duration(self) -> float:
        return 2.0 * (self.ramp + self.dwell)


def injection(spec: InjectionSpec, rate_hz: float) -> Array:
    """
    Sample the injection profile: rest, ramp up, hold, ramp down, rest.

    Always starts and ends at zero so routing it in and out of circuit is a
    no-op at the moment of the switch.
    """

    def seconds(count: float) -> int:
        return max(int(round(count * rate_hz)), 1)

    rest = np.zeros(seconds(spec.dwell))
    up = np.linspace(0.0, spec.amplitude, seconds(spec.ramp))

    return np.concatenate(
        [rest, up, np.full(seconds(spec.dwell), spec.amplitude), up[::-1], rest]
    )


def to_table(values: Array) -> list[str]:
    return [str(int(round(float(v)))) for v in values]


async def run_injection(
    panda: Connection,
    rig: RigSpec,
    axis: str,
    profile: Array,
    file_path: str,
    encoder_sign: int = 1,
) -> list[str]:
    """
    Play an injection through CALC into the axis's encoder output.

    'profile' is the offset in counts; the table sent to PGEN is that plus a
    bias which makes the reported position continuous across the rewire. Every
    mux this touches is read first and put back in the 'finally', so a failed
    run leaves the rig wired as it found it.
    """

    wiring = rig.axis(axis)
    out_block = wiring.require_encoder_out()
    calc = rig.calc_block
    pid = rig.pid

    original = await panda.get(f"{out_block}.VAL")
    if original.startswith(calc):
        raise ValueError(
            f"{out_block}.VAL already reads from {calc}; refusing to run "
            "rather than capture a stale source as the thing to restore"
        )

    async def _start() -> None:
        # Order matters. PGEN.OUT holds the last table's final value (zero
        # for every table janus plays) while PGEN is disabled, so CALC
        # carries the encoder term ALONE until the table starts playing --
        # switching the output in before then steps the report by the whole
        # encoder reading. Start PGEN first so its first table row (the bias)
        # is already on CALC, and only then hand the output over.
        await panda.put(f"{rig.pgen_block}.ENABLE", "ONE")

        step = abs(await source_value(panda, f"{calc}.OUT") - reported_now)
        if step > MAX_SWITCH_STEP:
            raise ValueError(
                f"Switching now would step the reported position by "
                f"{step:,.0f} counts ({step * rig.nm_per_count:,.1f} nm), past the "
                f"{MAX_SWITCH_STEP:,.0f} count limit. The stage moved between "
                "reading the encoder and arming; retry with it settled."
            )

        await panda.put(f"{out_block}.VAL", f"{calc}.OUT")

    try:
        # The loop must not fight the injection.
        if pid is not None:
            await panda.put(f"{pid.block}.INIT", "ONE")

        # What the controller is being told right now, and what CALC would
        # report the instant it is switched in. These must match.
        reported_now = await source_value(panda, original)
        encoder = float(await panda.get(wiring.encoder))
        bias = reported_now - encoder_sign * encoder
        table = to_table(profile + bias)

        await panda.put(f"{rig.pgen_block}.ENABLE", "ZERO")
        await panda.put(f"{rig.pgen_block}.TABLE", table)
        await panda.put(f"{rig.pgen_block}.REPEATS", "1")
        await panda.put(f"{rig.pgen_block}.TRIG", f"{rig.clock_block}.OUT")
        await configure_clock(panda, rig.clock_block, rig.pgen_rate_hz)
        await configure_clock(panda, rig.capture_clock, rig.sample_rate_hz)
        await panda.put(f"{rig.clock_block}.ENABLE", "ONE")
        await panda.put(f"{rig.capture_clock}.ENABLE", "ONE")

        # Keep the real encoder in the loop: report encoder + injection.
        await panda.put(f"{calc}.INPA", wiring.encoder)
        await panda.put(f"{calc}.TYPEA", "Value" if encoder_sign > 0 else "-Value")
        await panda.put(f"{calc}.INPB", f"{rig.pgen_block}.OUT")
        await panda.put(f"{calc}.TYPEB", "Value")
        await panda.put(f"{calc}.SHIFT", "0")

        for other in rig.axes:
            await panda.put(f"{other.encoder}.CAPTURE", "Value")
        await panda.put(f"{rig.pgen_block}.OUT.CAPTURE", "Value")
        await panda.put(f"{calc}.OUT.CAPTURE", "Value")
        await panda.put("PCAP.TS_START.CAPTURE", "Value")
        await panda.put("PCAP.ENABLE", f"{rig.pgen_block}.ACTIVE")
        await panda.put("PCAP.GATE", "ONE")
        await panda.put("PCAP.TRIG", f"{rig.capture_clock}.OUT")
        await panda.put("PCAP.TRIG_EDGE", "Rising")

        # The output is handed over inside _start, after PCAP is armed and
        # PGEN is running, and taken back in the finally: the window where the
        # rig is wired differently is as short as it can be.
        words = await arm_bit_words(panda, link_bits(rig))
        files = await panda.capture(file_path, _start)
        stamp_bit_names(file_path, words)

        return files
    finally:
        await panda.put(f"{out_block}.VAL", original)
        await panda.put(f"{rig.pgen_block}.ENABLE", "ZERO")
        await panda.disarm()
