"""
Rig TOML description: the physical stage and its PandA wiring.
"""

from __future__ import annotations

import tomllib
from dataclasses import dataclass
from pathlib import Path

# PandA base clock: timestamps and clock periods are in these ticks.
PANDA_CLOCK_HZ = 125_000_000.0


@dataclass(frozen=True)
class AxisWiring:
    """
    One axis: the DAC mux to drive, the encoder to read, its safe peak.
    """

    name: str
    dac: str  # e.g. FMC_ACQ427.OUT.VAL1 (a pos_mux input)
    encoder: str  # e.g. INENC1.VAL (a pos_out)
    safe_amplitude: float  # max safe DAC magnitude in counts (peak)


@dataclass(frozen=True)
class RigSpec:
    """
    The stage plus the PandA blocks needed for open-loop excitation.
    """

    name: str
    panda_address: str
    sample_rate_hz: float
    axes: tuple[AxisWiring, ...]
    command_source: str  # pos_out routed into a DAC (e.g. PGEN.OUT)
    pgen_block: str  # e.g. PGEN
    clock_block: str  # e.g. CLOCK1

    def axis(self, name: str) -> AxisWiring:
        for axis in self.axes:
            if axis.name == name:
                return axis

        raise KeyError(f"Unknown axis {name!r}")

    @property
    def axis_names(self) -> tuple[str, ...]:
        return tuple(a.name for a in self.axes)

    @classmethod
    def from_toml(cls, path: str | Path) -> RigSpec:
        raw = tomllib.loads(Path(path).read_text())
        axis_table = raw["axis"]
        axes = tuple(
            AxisWiring(
                name=str(name),
                dac=str(axis_table[name]["dac"]),
                encoder=str(axis_table[name]["encoder"]),
                safe_amplitude=float(axis_table[name]["safe_amplitude"]),
            )
            for name in raw["axes"]
        )

        return cls(
            name=str(raw["name"]),
            panda_address=str(raw["panda_address"]),
            sample_rate_hz=float(raw["sample_rate_hz"]),
            axes=axes,
            command_source=str(raw["command_source"]),
            pgen_block=str(raw["pgen_block"]),
            clock_block=str(raw["clock_block"]),
        )
