"""
Plant models: what the stage does with a command.

Every plant answers predict_um: each axis's displacement (um from rest) under
commands (DAC counts per driven axis, at a sample rate). Two kinds so far:
- FrfPlant: the measured response, from a profile run's stitched FRFs;
- LinearPlant: a static gain matrix, a second-order mode per driving axis,
  and optionally end stops and sensor noise. It is the plant the simulated
  board plays in tests, built from the rig's own measured figures, so tests
  derive their expectations from the rig rather than from constants.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Protocol

import numpy as np
from numpy.typing import NDArray

if TYPE_CHECKING:
    from janus_motus.rig.core import RigSpec

Array = NDArray[np.float64]
Complex = NDArray[np.complex128]


class Plant(Protocol):
    """
    Anything that can predict the stage's open-loop motion.
    """

    @property
    def axes(self) -> tuple[str, ...]: ...

    def predict_um(
        self, commands: dict[str, Array], sample_rate: float
    ) -> dict[str, Array]: ...


class FrfPlant:
    """
    The measured response, from a profile run's stitched FRFs: H[out][drive]
    in um per count, on the profile's lines. Below the lowest line the gain
    holds its value there and the phase runs linearly to zero at DC, which
    overstates the static gain a little (the 5 Hz line sits on the 12 Hz
    mode's rise): conservative.
    """

    def __init__(self, baseline: Path, axes: Sequence[str]):
        self._axes = tuple(axes)
        self.freqs: dict[str, Array] = {}
        self.h: dict[str, dict[str, Complex]] = {}
        for drive in self._axes:
            path = baseline / f"{drive}_stitched.npz"
            if not path.exists():
                raise FileNotFoundError(f"The baseline has no {path.name} ({path})")
            with np.load(path) as data:
                self.freqs[drive] = np.asarray(data["freqs"], np.float64)
                self.h[drive] = {
                    out: np.asarray(data[f"H_{out}"], np.complex128) / 1000.0
                    for out in self._axes
                    if f"H_{out}" in data
                }

    @property
    def axes(self) -> tuple[str, ...]:
        return self._axes

    def response(self, drive: str, out: str, freqs: Array) -> Complex:
        f0 = self.freqs[drive]
        h0 = self.h[drive][out]
        gain = np.interp(freqs, f0, np.abs(h0))
        phase = np.interp(freqs, f0, np.unwrap(np.angle(h0)))
        below = freqs < f0[0]
        phase[below] = np.angle(h0[0]) * freqs[below] / f0[0]
        gain[freqs > f0[-1]] = 0.0

        return (gain * np.exp(1j * phase)).astype(np.complex128)

    def predict_um(
        self, commands: dict[str, Array], sample_rate: float
    ) -> dict[str, Array]:
        """
        Each axis's displacement (um) under 'commands' (counts per driven
        axis, one length), the record treated as one period after zero
        padding so its end does not wrap onto its start.
        """

        n = max(len(c) for c in commands.values())
        size = 1 << int(np.ceil(np.log2(2 * n)))
        freqs: Array = np.fft.rfftfreq(size, 1.0 / sample_rate).astype(np.float64)
        out = {a: np.zeros(size // 2 + 1, np.complex128) for a in self._axes}
        for drive, u in commands.items():
            spectrum = np.fft.rfft(np.asarray(u, np.float64), size)
            for a in self._axes:
                if a in self.h[drive]:
                    out[a] += spectrum * self.response(drive, a, freqs)

        return {a: np.fft.irfft(s, size)[:n] for a, s in out.items()}


@dataclass(frozen=True)
class Mode:
    """
    A second-order low-pass with unit static gain: what a driving axis's
    command goes through before the gain matrix spreads it.
    """

    hz: float
    zeta: float

    def coefficients(self, sample_rate: float) -> tuple[float, float, float]:
        """
        (b0, a1, a2) of y[n] = b0 u[n] - a1 y[n-1] - a2 y[n-2], unit DC gain.
        """

        wn = 2.0 * np.pi * self.hz
        r = float(np.exp(-self.zeta * wn / sample_rate))
        theta = float(wn * np.sqrt(max(1.0 - self.zeta**2, 0.0)) / sample_rate)
        a1 = -2.0 * r * float(np.cos(theta))
        a2 = r**2
        return 1.0 + a1 + a2, a1, a2


def _filter(u: Array, coefficients: tuple[float, float, float]) -> Array:
    b0, a1, a2 = coefficients
    y = np.zeros_like(u)
    p1 = p2 = 0.0
    for n, v in enumerate(u):
        p0 = b0 * v - a1 * p1 - a2 * p2
        y[n] = p0
        p1, p2 = p0, p1
    return y


@dataclass(frozen=True)
class LinearPlant:
    """
    Displacement = gain @ (each command through its axis's mode), clipped
    to the stops, plus sensor noise.

    'gain' is um per count, gain[out][drive]; 'modes' per driving axis (none:
    static); 'stops_um' per axis (low, high), and 'round_corners' makes any
    two axes past a radius of their stops share a circle rather than a box;
    'noise_um' is the sensor noise rms, 'seed' its generator.
    """

    axis_names: tuple[str, ...]
    gain: tuple[tuple[float, ...], ...]
    modes: dict[str, Mode] = field(default_factory=dict[str, Mode])
    stops_um: dict[str, tuple[float, float]] = field(
        default_factory=dict[str, tuple[float, float]]
    )
    round_corners: bool = False
    noise_um: float = 0.0
    seed: int = 0

    def __post_init__(self) -> None:
        n = len(self.axis_names)
        if len(self.gain) != n or any(len(row) != n for row in self.gain):
            raise ValueError(f"gain must be {n}x{n} for axes {self.axis_names}")

    @property
    def axes(self) -> tuple[str, ...]:
        return self.axis_names

    def matrix(self) -> Array:
        return np.asarray(self.gain, np.float64)

    def predict_um(
        self, commands: dict[str, Array], sample_rate: float
    ) -> dict[str, Array]:
        n = max(len(c) for c in commands.values())
        drives = np.zeros((len(self.axis_names), n))
        for i, axis in enumerate(self.axis_names):
            if axis not in commands:
                continue
            u = np.zeros(n)
            u[: len(commands[axis])] = np.asarray(commands[axis], np.float64)
            mode = self.modes.get(axis)
            drives[i] = _filter(u, mode.coefficients(sample_rate)) if mode else u
        p = self.matrix() @ drives
        p = self.clip(p)
        if self.noise_um:
            p = p + np.random.default_rng(self.seed).normal(0.0, self.noise_um, p.shape)

        return {a: p[i] for i, a in enumerate(self.axis_names)}

    def clip(self, p: Array) -> Array:
        """
        Positions (axes x samples) held inside the stops.
        """

        p = np.array(p, np.float64)
        for i, axis in enumerate(self.axis_names):
            if axis in self.stops_um:
                low, high = self.stops_um[axis]
                p[i] = np.clip(p[i], low, high)
        if not self.round_corners:
            return p
        for i in range(len(self.axis_names)):
            for j in range(i + 1, len(self.axis_names)):
                a, b = self.axis_names[i], self.axis_names[j]
                if a not in self.stops_um or b not in self.stops_um:
                    continue
                # Normalised by each side's own stop, the corner is a unit circle.
                ra = np.where(p[i] >= 0, self.stops_um[a][1], -self.stops_um[a][0])
                rb = np.where(p[j] >= 0, self.stops_um[b][1], -self.stops_um[b][0])
                r = np.hypot(p[i] / ra, p[j] / rb)
                scale = np.where(r > 1.0, 1.0 / np.maximum(r, 1e-12), 1.0)
                p[i], p[j] = p[i] * scale, p[j] * scale
        return p


PLANT_KINDS = ("frf", "linear")


@dataclass(frozen=True)
class PlantSpec:
    """
    A rig's [plant] section: which model, and what it is built from.
    - frf: 'baseline', a profile run directory (its <axis>_stitched.npz);
    - linear: each axis's um_per_count on the diagonal, 'coupling' (a full
      um-per-count matrix, rows the moved axis) in its place if given, one
      'mode_hz'/'zeta' for every axis, the rig's stops, 'noise_um'.
    """

    kind: str
    baseline: Path | None = None
    mode_hz: float = 0.0
    zeta: float = 0.1
    coupling: tuple[tuple[float, ...], ...] = ()
    noise_um: float = 0.0
    stops: bool = True

    def __post_init__(self) -> None:
        if self.kind not in PLANT_KINDS:
            raise ValueError(f"Plant kind {self.kind!r} is not one of {PLANT_KINDS}")
        if self.kind == "frf" and self.baseline is None:
            raise ValueError("An frf plant needs a baseline profile run")

    @classmethod
    def from_raw(cls, raw: dict[str, Any], base: Path) -> PlantSpec:
        def path(rel: object) -> Path:
            p = Path(str(rel)).expanduser()
            return p if p.is_absolute() else base / p

        coupling = tuple(
            tuple(float(v) for v in row) for row in raw.get("coupling", ())
        )
        return cls(
            kind=str(raw["kind"]),
            baseline=path(raw["baseline"]) if "baseline" in raw else None,
            mode_hz=float(raw.get("mode_hz", 0.0)),
            zeta=float(raw.get("zeta", 0.1)),
            coupling=coupling,
            noise_um=float(raw.get("noise_um", 0.0)),
            stops=bool(raw.get("stops", True)),
        )

    def build(self, rig: RigSpec) -> Plant:
        key = (self, rig.axis_names, tuple(a.um_per_count for a in rig.axes))
        if key not in _BUILT:
            _BUILT[key] = self._build(rig)
        return _BUILT[key]

    def _build(self, rig: RigSpec) -> Plant:
        if self.kind == "frf":
            assert self.baseline is not None
            return FrfPlant(self.baseline, rig.axis_names)
        names = rig.axis_names
        if self.coupling:
            gain = self.coupling
        else:
            missing = [a.name for a in rig.axes if a.um_per_count is None]
            if missing:
                raise ValueError(
                    f"A linear plant needs um_per_count on {', '.join(missing)}"
                )
            diagonal = [a.um_per_count or 0.0 for a in rig.axes]
            gain = tuple(
                tuple(diagonal[i] if j == i else 0.0 for j in range(len(names)))
                for i in range(len(names))
            )
        modes = (
            {a: Mode(self.mode_hz, self.zeta) for a in names} if self.mode_hz else {}
        )
        stops = (
            {a.name: a.stops_um for a in rig.axes if a.stops_um is not None}
            if self.stops
            else {}
        )
        return LinearPlant(names, gain, modes, stops, noise_um=self.noise_um)


_BUILT: dict[tuple[object, ...], Plant] = {}
