"""
Draw the controller evaluation suite's workspace references, anchored at
rest, for janus to play live (nn suite).

Runs nn-motion-control's own generator (control/workspace.py, loaded from its
file so the package's heavier imports are not needed) as eval/controller_
suite.py does: per family except hold, WorkspaceReference with the
controller's training reference spec (no curriculum: the full range), one
family weighted, a CPU generator seeded SEED + family index, ROWS rows of
CASE_SECONDS. Every row starts at rest (origin 0, holding command 0) rather
than the suite's dataset seed states, since the live stage starts at rest.

The stage limits are built as training/control_run.reference_limits builds
them: the end stops less the margin, within HOLD_FRACTION of what the safe
range can hold, the safe range as the command range, and StageModel fitted
(by its own from_dataset) to an FRF file made from janus's baseline profile
run and the rig's travel-measured static gains, standing in for panda_10k.h5.

Each row is drawn CASE_SECONDS + TAIL_SECONDS long: shapes are set in
seconds, so the first CASE_SECONDS are the suite's shape (its amplitude
capped over the longer path, so at most the 1 s draw's), and janus fades the
tail to rest.

Run with torch, outside janus's environment, e.g.:
  uv run --no-project --index https://download.pytorch.org/whl/cpu \\
    --index-strategy unsafe-best-match --with torch --with h5py --with numpy \\
    python nn/tools/draw_suite.py
"""

from __future__ import annotations

import importlib.util
import json
import sys
import tempfile
import tomllib
from pathlib import Path

import h5py
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
NMC = ROOT / "info" / "nn-motion-control" / "src" / "nn_motion_control"
CONTROLLER = ROOT / "nn" / "controllers" / "v13t-stage46"
CONFIG = (
    ROOT
    / "info/nn/examples/deltabot/configs/controller_panda_10k_tcn_workspace_v13t.json"
)
SYSTEM = ROOT / "info/nn/examples/deltabot/system_panda_10k.toml"
PROFILE = ROOT / "examples/runs/profile/20261015-141040"
GAIN_NM_PER_COUNT = (1088.0, 899.0, 971.0)  # rig.toml um_per_count x 1000
AXES = ("x", "y", "z")
# eval/controller_suite.py
SEED = 2026
ROWS = 64
CASE_SECONDS = 1.0
# Drawn on past the case so janus can fade the tail to rest (nn_suite): the
# first CASE_SECONDS are the case, the rest its fade-out.
TAIL_SECONDS = 0.5


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _frf_file(path: Path) -> None:
    with h5py.File(path, "w") as f:
        f.attrs["static_gain_nm_per_count"] = np.asarray(GAIN_NM_PER_COUNT)
        for i, a in enumerate(AXES):
            d = np.load(PROFILE / f"{a}_stitched.npz")
            h = np.zeros((len(AXES), len(d["freqs"])), complex)
            h[i] = d[f"H_{a}"]  # from_dataset reads row i of frf/<a>/H
            f[f"frf/{a}/freqs"] = d["freqs"]
            f[f"frf/{a}/H"] = h


def main(out: Path) -> None:
    ws = _load("nmc_workspace", NMC / "control" / "workspace.py")
    cfg = json.loads(CONFIG.read_text())
    spec = dict(cfg["controller"]["training"]["reference"])
    spec.pop("amplitude_curriculum", None)
    rate = float(cfg["controller"]["servo_rate_hz"])
    entry = tomllib.loads((CONTROLLER / "entry.toml").read_text())
    safe = torch.tensor(
        list(zip(entry["safe_lo"], entry["safe_hi"], strict=True)), dtype=torch.float32
    )
    stops_nm = tomllib.loads(SYSTEM.read_text())["channels"]["position"]["limits"]
    stops = torch.tensor([stops_nm[a] for a in AXES], dtype=torch.float32)

    with tempfile.TemporaryDirectory() as tmp:
        frf = Path(tmp) / "frf.h5"
        _frf_file(frf)
        stage = ws.StageModel.from_dataset(str(frf), AXES)
    margin = float(spec.get("margin", ws.DEFAULT_MARGIN))
    holdable = ws.HOLD_FRACTION * stage.gain[:, None] * safe
    limits = ws.WorkspaceLimits(
        torch.maximum(stops[:, 0] + margin, holdable[:, 0]),
        torch.minimum(stops[:, 1] - margin, holdable[:, 1]),
        safe[:, 0],
        safe[:, 1],
        stage,
        rate,
    )
    steps = int(round((CASE_SECONDS + TAIL_SECONDS) * rate))
    origin = torch.zeros(ROWS, 3)
    hold = torch.zeros(ROWS, 3)
    arrays: dict[str, np.ndarray] = {}
    meta: dict[str, object] = {
        "controller": entry["name"],
        "spec": spec,
        "seed": SEED,
        "rows": ROWS,
        "rate_hz": rate,
        "case_seconds": CASE_SECONDS,
        "tail_seconds": TAIL_SECONDS,
        "stage_natural_hz": stage.natural_hz.tolist(),
        "stage_damping": stage.damping.tolist(),
        "pos_lo_nm": limits.pos_lo.tolist(),
        "pos_hi_nm": limits.pos_hi.tolist(),
        "families": [],
        "torch": torch.__version__,
        "note": "anchored at rest; StageModel from janus's baseline profile FRF",
    }
    for i, family in enumerate(ws.FAMILIES):
        if family == "hold":
            continue
        weights = {name: float(name == family) for name in ws.FAMILIES}
        gen = ws.WorkspaceReference({**spec, "weights": weights}, limits)
        rng = torch.Generator(device="cpu").manual_seed(SEED + i)
        pos, _ = gen(origin, steps, rng, hold=hold)
        arrays[family] = pos.numpy().astype(np.float32)  # [ROWS, steps, 3] nm
        meta["families"].append(family)  # type: ignore[union-attr]
    arrays["meta"] = np.asarray(json.dumps(meta))
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, **arrays)
    print(f"{out}: {', '.join(meta['families'])} x {ROWS} rows x {steps} steps")  # type: ignore[arg-type]


if __name__ == "__main__":
    main(
        Path(sys.argv[1])
        if len(sys.argv) > 1
        else CONTROLLER / "references" / "suite_rest.npz"
    )
