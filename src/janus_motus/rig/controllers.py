"""
The PID kinds a rig can run, and how each is wired and loaded.

- brett: the original PID block (PID in the 0.1.x images). REAL_INPUT in,
  REAL_OUTPUT out, its loop period derived from the rate (PID_PERIOD_I), an
  overall output scale (K_TOT_I).
- servo: the rewrite (SERVO_PID, vhdl-panda-motion-controllers src/pids/pid).
  The same gain formats, but POSITION in and OUTPUT out, no K_TOT_I or
  PID_PERIOD_I: it steps on each TICK pulse (the PGEN clock, so it stays in
  lockstep with the setpoint), holds HELD while ENABLE is low, and measures
  dt itself only if DT_SOURCE_I is 1, which janus never sets: its gains fold
  dt in, as the brett block's do (DT_I = DT_INV_I = 1).
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(frozen=True)
class LoopKind:
    name: str
    feedback: str  # the pos_mux the position goes to
    output: str  # the pos_out the command comes out on
    derived: tuple[str, ...] = ()  # registers janus derives from the rate
    absent: tuple[str, ...] = ()  # registers this block does not have
    forced: dict[str, float] = field(default_factory=dict[str, float])
    # Muxes set to a fixed source on every run (TICK is set separately).
    wiring: dict[str, str] = field(default_factory=dict[str, str])
    ticked: bool = False  # steps on a TICK input rather than its own period
    status: tuple[str, ...] = ()  # bit_outs worth capturing


KINDS: dict[str, LoopKind] = {
    "brett": LoopKind(
        name="brett",
        feedback="REAL_INPUT",
        output="REAL_OUTPUT",
        derived=("PID_PERIOD_I",),
    ),
    "servo": LoopKind(
        name="servo",
        feedback="POSITION",
        output="OUTPUT",
        absent=("K_TOT_I", "PID_PERIOD_I"),
        forced={"DT_SOURCE_I": 0.0},
        # Enabled throughout: INIT alone holds it in reset, as with brett;
        # HELD is what it outputs while disabled (never, here). No external
        # feedforward: the build computes the deltabot one itself.
        wiring={"ENABLE": "ONE", "HELD": "ZERO", "FF": "ZERO", "FF_VALID": "ZERO"},
        ticked=True,
        status=("VALID", "OVERRUN"),
    ),
}


def loop_kind(name: str) -> LoopKind:
    try:
        return KINDS[name]
    except KeyError:
        raise ValueError(
            f"PID kind {name!r} is not one of {', '.join(KINDS)}"
        ) from None
