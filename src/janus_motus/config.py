"""
Per-experiment configuration.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from janus_motus.rig import RigSpec


@dataclass(frozen=True)
class ChirpSpec:
    """
    First-light log sweep parameters.
    """

    f_start: float
    f_end: float
    duration: float
    amplitude_fraction: float


@dataclass(frozen=True)
class MultisineSpec:
    """
    Definitive periodic multisine parameters.
    """

    f_start: float
    f_end: float
    lines: int
    period: float
    amplitude_fraction: float
    periods: int
    settle_periods: int
    pre_emphasis_db_oct: float
    pre_emphasis_pivot: float


def _chirp(raw: dict[str, Any]) -> ChirpSpec:
    return ChirpSpec(
        f_start=float(raw["f_start"]),
        f_end=float(raw["f_end"]),
        duration=float(raw["duration"]),
        amplitude_fraction=float(raw["amplitude_fraction"]),
    )


def _multisine(raw: dict[str, Any]) -> MultisineSpec:
    return MultisineSpec(
        f_start=float(raw["f_start"]),
        f_end=float(raw["f_end"]),
        lines=int(raw["lines"]),
        period=float(raw["period"]),
        amplitude_fraction=float(raw["amplitude_fraction"]),
        periods=int(raw["periods"]),
        settle_periods=int(raw.get("settle_periods", 1)),
        pre_emphasis_db_oct=float(raw.get("pre_emphasis_db_oct", 0.0)),
        pre_emphasis_pivot=float(raw.get("pre_emphasis_pivot", 1.0)),
    )


@dataclass(frozen=True)
class ExperimentConfig:
    """
    A parsed experiment: the rig, the excitations, the axes and outputs.
    """

    name: str
    rig: RigSpec
    axes: tuple[str, ...]
    out_dir: Path
    chirp: ChirpSpec
    multisine: MultisineSpec

    def record_dir(self) -> Path:
        """
        Output directory owned by this experiment.
        """

        return self.out_dir / self.name

    @classmethod
    def from_json(cls, path: str | Path) -> ExperimentConfig:
        config_path = Path(path).resolve()
        base = config_path.parent
        raw: dict[str, Any] = json.loads(config_path.read_text())

        def _resolve(rel: str) -> Path:
            candidate = Path(rel)
            return candidate if candidate.is_absolute() else (base / candidate)

        rig = RigSpec.from_toml(_resolve(str(raw["rig"])))
        axes = tuple(str(a) for a in raw.get("axes", rig.axis_names))
        unknown = set(axes) - set(rig.axis_names)
        if unknown:
            raise ValueError(
                f"Config names axes not in the rig: {sorted(unknown)}"
            )

        return cls(
            name=str(raw["name"]),
            rig=rig,
            axes=axes,
            out_dir=_resolve(str(raw.get("out_dir", "runs"))),
            chirp=_chirp(raw["chirp"]),
            multisine=_multisine(raw["multisine"]),
        )
