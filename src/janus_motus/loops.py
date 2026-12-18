"""
The controllers janus closes on the stage under the watchdog, as one shape.

A Loop says, for one controller block: the axes it drives, the units of its
reference (what its PGEN tables hold), how it is wired and held, how it
takes the stage (release) and gives it back (reset), which outputs and
status fields the watchdog reads, and which command outputs must be routed
to it. closed_run.run_closed does the rest the same way for every loop: the
rest measured, the reference offset by it, the per-tick capture, the guard,
kill on trip, hand-back.

NnLoop: the NN block, all three axes, reference in encoder counts, REST the
measured rest; it tracks disabled (outputting HELD 0) until ENABLE, and each
axis's OUTENC is switched to it.

ServoLoop: the rig's SERVO_PID, the one axis its feedback names, reference
in its setpoint units (nm: setpoint_pm 1000), absolute; its OUTENC already
carries its output (the idle state), so taking the stage is releasing INIT
with the reference at the stage's own position, and handing back is INIT.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np

from janus_motus.guard import Route, StatusCheck
from janus_motus.panda import Connection, configure_pid, put_mux
from janus_motus.rig import PidSpec, RigSpec

# NN STATUS: bit 0 busy may read either way; bit 1 loader error and bit 2
# tick overrun (sticky) must not.
NN_STATUS_OK = ("0", "1")


def _block_name(field_or_source: str) -> str:
    return field_or_source.split(".", 1)[0].rstrip("0123456789")


@dataclass
class NnLoop:
    rig: RigSpec
    n_axes: int
    block: str = "NN1"
    kind: str = "nn"

    @property
    def axes(self) -> list[str]:
        return [a.name for a in self.rig.axes][: self.n_axes]

    @property
    def counts_per_unit(self) -> float:
        return 1.0

    def outputs(self) -> list[str]:
        return [f"{self.block}.OUT{i}" for i in range(self.n_axes)]

    def touched(self) -> list[str]:
        out = [f"{self.block}.{f}" for f in ("INIT", "TICK", "ENABLE")]
        out += [
            f"{self.block}.{f}{i}"
            for f in ("POS", "REF", "HELD", "REST")
            for i in range(self.n_axes)
        ]
        return out

    def routes(self) -> list[Route]:
        return [
            Route(self.rig.axis(a).require_dac(), out)
            for a, out in zip(self.axes, self.outputs(), strict=True)
        ]

    @property
    def reset(self) -> list[tuple[str, str]]:
        return [(f"{self.block}.ENABLE", "ZERO"), (f"{self.block}.INIT", "ONE")]

    def status(self) -> tuple[StatusCheck, ...]:
        return (StatusCheck(f"{self.block}.STATUS", NN_STATUS_OK),)

    def table(self, rest_counts: int, motion_um: np.ndarray) -> list[int]:
        k = 1e6 / self.rig.pm_per_count
        return [int(rest_counts + round(v * k)) for v in motion_um]

    async def hold(self, panda: Connection) -> None:
        await panda.put(f"{self.block}.INIT", "ONE")
        await panda.put(f"{self.block}.ENABLE", "ZERO")

    async def wire(
        self,
        panda: Connection,
        encoders: Sequence[str],
        pgens: Sequence[str],
        rest: Sequence[int],
        clock: str,
    ) -> None:
        for i in range(self.n_axes):
            await put_mux(panda, f"{self.block}.POS{i}", encoders[i])
            await put_mux(panda, f"{self.block}.REF{i}", f"{pgens[i]}.OUT")
            await panda.put(f"{self.block}.HELD{i}", "ZERO")
            await panda.put(f"{self.block}.REST{i}", str(rest[i]))
        await panda.put(f"{self.block}.TICK", f"{clock}.OUT")

    async def track(self, panda: Connection) -> None:
        # Out of reset, disabled: it tracks and outputs HELD (0).
        await panda.put(f"{self.block}.INIT", "ZERO")

    async def check_routes(self, panda: Connection) -> None:
        return None  # Handover.save refuses an output already on the NN

    async def release(self, panda: Connection) -> None:
        await panda.put(f"{self.block}.ENABLE", "ONE")


@dataclass
class ServoLoop:
    rig: RigSpec
    pid: PidSpec = field(init=False)
    kind: str = "servo"

    def __post_init__(self) -> None:
        self.pid = self.rig.require_pid()
        if self.pid.kind != "servo":
            raise ValueError(
                f"The rig's [pid] is {self.pid.block} ({self.pid.kind}), "
                "not a servo PID"
            )

    @property
    def block(self) -> str:
        return self.pid.block

    @property
    def axes(self) -> list[str]:
        """The one axis its feedback reads."""

        for a in self.rig.axes:
            if a.encoder == self.pid.feedback_source:
                return [a.name]
        raise ValueError(
            f"{self.block}'s feedback {self.pid.feedback_source} is no rig "
            "axis's encoder"
        )

    @property
    def n_axes(self) -> int:
        return 1

    @property
    def counts_per_unit(self) -> float:
        return self.pid.setpoint_pm / self.rig.pm_per_count

    def outputs(self) -> list[str]:
        return [f"{self.block}.{self.pid.loop_kind.output}"]

    def touched(self) -> list[str]:
        return [f"{self.block}.INIT"]

    def routes(self) -> list[Route]:
        return []  # its OUTENC carries it already (checked: check_routes)

    @property
    def reset(self) -> list[tuple[str, str]]:
        return [(f"{self.block}.INIT", "ONE")]

    def status(self) -> tuple[StatusCheck, ...]:
        return (StatusCheck(f"{self.block}.OVERRUN", ("0",)),)

    def table(self, rest_counts: int, motion_um: np.ndarray) -> list[int]:
        # Absolute, in setpoint units: the rest in them plus the motion.
        unit_pm = self.pid.setpoint_pm
        base = rest_counts * self.rig.pm_per_count / unit_pm
        return [int(round(base + v * 1e6 / unit_pm)) for v in motion_um]

    async def hold(self, panda: Connection) -> None:
        await panda.put(f"{self.block}.INIT", "ONE")

    async def wire(
        self,
        panda: Connection,
        encoders: Sequence[str],
        pgens: Sequence[str],
        rest: Sequence[int],
        clock: str,
    ) -> None:
        if self.pid.setpoint_source != f"{pgens[0]}.OUT":
            raise ValueError(
                f"{self.block} takes its setpoint from {self.pid.setpoint_source}, "
                f"not {pgens[0]}.OUT: the rig and the run disagree"
            )
        if self.pid.tick_source != f"{clock}.OUT":
            raise ValueError(
                f"{self.block} ticks on {self.pid.tick_source}, not {clock}.OUT"
            )
        await configure_pid(panda, self.pid)  # INIT held, gains loaded

    async def track(self, panda: Connection) -> None:
        return None  # INIT holds it at 0 until released

    async def check_routes(self, panda: Connection) -> None:
        dac = self.rig.axis(self.axes[0]).require_dac()
        source = await panda.get(dac)
        wanted = self.pid.loop_kind.output
        if _block_name(source) != _block_name(self.block) or not source.endswith(
            f".{wanted}"
        ):
            raise ValueError(
                f"{dac} reads {source}, not {self.block}.{wanted}: run "
                "'janus-motus reset' to put the board in its idle state"
            )

    async def release(self, panda: Connection) -> None:
        await panda.put(f"{self.block}.INIT", "ZERO")


Loop = NnLoop | ServoLoop
