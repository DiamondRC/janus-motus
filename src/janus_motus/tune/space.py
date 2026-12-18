"""
The gains a tune searches: each a bound pair, log- or linearly scaled, mapped
to and from the optimiser's unit cube, and rounded onto the device's grid so
the score belongs to gains the PandA can actually hold.

Default: a log range of 'decades' either side of each nonzero rig gain among
TUNED; gains at zero (KD_I, KPFF0_I) stay fixed unless given a range.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from janus_motus.rig.core import PID_FIELD_FORMATS, field_range

OFF_ZONE = 0.05  # device-range dims: the bottom 5% of each is "off"
TUNED = ("KP_I", "KV_I", "KI_I", "KD_I", "KVFF_I", "KAFF_I", "KPFF1_I", "KPFF0_I")


@dataclass(frozen=True)
class Dim:
    name: str
    lo: float
    hi: float
    log: bool
    # The bottom 'off' of the unit range sets the gain to exactly 0, the rest
    # spans lo..hi: a log range cannot reach 0, and some terms are only safe
    # off (KPFF0 x |setpoint| x setpoint saturates at one LSB).
    off: float = 0.0

    def __post_init__(self) -> None:
        if not 0.0 <= self.off < 1.0:
            raise ValueError(f"{self.name}: off {self.off} must be in [0, 1)")
        if not self.lo < self.hi:
            raise ValueError(f"{self.name}: lo {self.lo} must be below hi {self.hi}")
        if self.log and self.lo <= 0:
            raise ValueError(f"{self.name}: a log range needs lo > 0, not {self.lo}")
        dev_lo, dev_hi = field_range(self.name)
        if self.lo < dev_lo or self.hi > dev_hi:
            raise ValueError(
                f"{self.name}: [{self.lo}, {self.hi}] is outside what the device "
                f"holds, [{dev_lo}, {dev_hi}]"
            )

    def value(self, u: float) -> float:
        u = min(max(float(u), 0.0), 1.0)
        if self.off:
            if u < self.off:
                return 0.0
            u = (u - self.off) / (1.0 - self.off)
        if self.log:
            return math.exp(math.log(self.lo) + u * math.log(self.hi / self.lo))
        return self.lo + u * (self.hi - self.lo)

    def unit(self, v: float) -> float:
        if self.off and v < self.lo:
            return self.off / 2  # the middle of the off zone
        if self.log:
            u = math.log(v / self.lo) / math.log(self.hi / self.lo)
        else:
            u = (v - self.lo) / (self.hi - self.lo)
        return self.off + (1.0 - self.off) * u

    def holds(self, v: float) -> bool:
        return (self.off > 0 and v == 0.0) or self.lo <= v <= self.hi


def quantise(name: str, value: float) -> float:
    """The value the device holds once 'value' is written."""

    if name not in PID_FIELD_FORMATS:
        return value
    step = 2.0 ** -PID_FIELD_FORMATS[name][1]
    return round(value / step) * step


@dataclass(frozen=True)
class GainSpace:
    dims: tuple[Dim, ...]
    fixed: dict[str, float]  # every other gain, as the rig has it

    @property
    def names(self) -> tuple[str, ...]:
        return tuple(d.name for d in self.dims)

    def gains(self, x_unit: np.ndarray) -> dict[str, float]:
        """The full gain set (fixed + searched, device-rounded) at x_unit."""

        g = dict(self.fixed)
        for d, u in zip(self.dims, np.asarray(x_unit).reshape(-1), strict=True):
            g[d.name] = quantise(d.name, d.value(float(u)))
        return g

    def unit(self, gains: dict[str, float]) -> np.ndarray:
        return np.array([d.unit(gains[d.name]) for d in self.dims])

    def contains(self, gains: dict[str, float]) -> bool:
        return all(d.holds(gains[d.name]) for d in self.dims)

    def around(self, gains: dict[str, float], ratio: float) -> GainSpace:
        """
        A narrower space: each searched gain within x/÷ 'ratio' of 'gains'
        (log dims; linear ones +/- (ratio - 1) of their span), inside this
        one. The hardware envelope around a sim result.
        """

        dims: list[Dim] = []
        fixed = dict(self.fixed)
        for d in self.dims:
            v = gains[d.name]
            if d.off and v == 0.0:
                fixed[d.name] = 0.0  # off stays off
                continue
            if d.log:
                lo, hi = max(d.lo, v / ratio), min(d.hi, v * ratio)
            else:
                half = (ratio - 1.0) * (d.hi - d.lo) / 2
                lo, hi = max(d.lo, v - half), min(d.hi, v + half)
            dims.append(Dim(d.name, lo, hi, d.log))
        return GainSpace(tuple(dims), fixed)

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> GainSpace:
        dims = tuple(
            Dim(
                str(d["name"]),
                float(d["lo"]),
                float(d["hi"]),
                bool(d["log"]),
                float(d.get("off", 0.0)),
            )  # fmt: skip
            for d in raw["dims"]
        )
        return cls(dims, {k: float(v) for k, v in raw["fixed"].items()})

    def as_dict(self) -> dict[str, Any]:
        return {
            "dims": [
                {"name": d.name, "lo": d.lo, "hi": d.hi, "log": d.log, "off": d.off}
                for d in self.dims
            ],
            "fixed": self.fixed,
        }


def space_from(
    rig_gains: dict[str, float], spec: dict[str, Any] | None = None
) -> GainSpace:
    """
    The search space from the rig's gains and an optional spec:
    {"decades": 1.0, "gains": {"KD_I": {"lo": 0, "hi": 0.01, "log": false},
    "KPFF0_I": "fixed", ...}}.

    "range": "device" knows no gains: every tuned gain, zero in the rig or
    not, spans its register's whole positive range on a log scale, from one
    least-significant bit to the largest writable value, below an off zone
    (OFF_ZONE of the unit range: exactly 0). The rig supplies only the
    untuned fields.
    """

    spec = dict(spec or {})
    decades = float(spec.get("decades", 1.0))
    device = spec.get("range", "rig") == "device"
    if spec.get("range", "rig") not in ("rig", "device"):
        raise ValueError(f"space: range {spec['range']!r} is not rig or device")
    per: dict[str, Any] = dict(spec.get("gains", {}))
    unknown = set(per) - set(TUNED)
    if unknown:
        raise ValueError(f"space: {sorted(unknown)} are not tunable ({TUNED})")
    dims: list[Dim] = []
    for name in TUNED:
        rule = per.get(name)
        v = float(rig_gains.get(name, 0.0))
        if rule == "fixed":
            continue
        if isinstance(rule, dict):
            lo, hi = float(rule["lo"]), float(rule["hi"])  # pyright: ignore
            log = bool(rule.get("log", lo > 0))  # pyright: ignore
        elif device:
            lo, hi = 2.0 ** -PID_FIELD_FORMATS[name][1], field_range(name)[1]
            dims.append(Dim(name, lo, hi, True, OFF_ZONE))
            continue
        elif v > 0:
            lo, hi, log = v / 10**decades, v * 10**decades, True
            dev_lo, dev_hi = field_range(name)
            lo, hi = max(lo, 2.0 ** -PID_FIELD_FORMATS[name][1]), min(hi, dev_hi)
            lo = max(lo, dev_lo)
        else:
            continue  # zero in the rig and no range given: fixed
        dims.append(Dim(name, lo, hi, log))
    names = {d.name for d in dims}
    fixed = {k: float(v) for k, v in rig_gains.items() if k not in names}
    return GainSpace(tuple(dims), fixed)


__all__ = ["TUNED", "Dim", "GainSpace", "quantise", "space_from"]
