"""
The workspace suite live: selecting cases, fading each into rest, scoring
the path alone, and stopping at the first trip, on a synthetic references
file and the faked board of test_nn_run.
"""

from __future__ import annotations

import asyncio
import json
from pathlib import Path

import numpy as np
import pytest

from janus_motus.nn_suite import (
    NnSuiteConfig,
    fade_out,
    load_suite,
    reference,
    run_suite,
)
from rigs import deltabot
from test_nn_run import Board, Kill

RATE = 10_000.0


def _references(tmp_path: Path) -> Path:
    """Two families x 2 rows, 0.05 s cases and 0.02 s tails, nm from rest."""

    t = np.arange(700) / RATE
    small = np.stack([200 * np.sin(2 * np.pi * 50 * t), 0 * t, 0 * t], 1)
    big = np.stack([0 * t, 300_000 * np.sin(2 * np.pi * 5 * t), 0 * t], 1)
    meta = {
        "families": ["line", "arc"],
        "rate_hz": RATE,
        "case_seconds": 0.05,
        "tail_seconds": 0.02,
        "seed": 2026,
        "note": "test",
    }
    path = tmp_path / "refs.npz"
    np.savez(
        path,
        line=np.stack([small, big]).astype(np.float32),
        arc=np.stack([big, small]).astype(np.float32),
        meta=np.asarray(json.dumps(meta)),
    )
    return path


def _config(tmp_path: Path, **changes: object) -> NnSuiteConfig:
    fields: dict[str, object] = {
        "name": "suite",
        "rig": deltabot(),
        "controller": "v13t-stage46",
        "out_dir": tmp_path,
        "references": str(_references(tmp_path)),
        "rows": (0, 1),
    } | changes
    return NnSuiteConfig(**fields)  # type: ignore[arg-type]


def test_cases_past_the_caps_are_skipped_with_reasons(tmp_path):
    suite = load_suite(_config(tmp_path, max_peak_um=100.0))
    assert [c.name for c in suite.cases] == ["line_00", "arc_01"]
    assert [c.name for c, _ in suite.skipped] == ["line_01", "arc_00"]
    assert "peak 300.0 um > 100" in suite.skipped[0][1]
    assert len(suite.cases[0].path_um) == 500 and len(suite.cases[0].tail_um) == 200


def test_unknown_rows_and_families_are_refused(tmp_path):
    with pytest.raises(ValueError, match="rows 0-1, not 5"):
        load_suite(_config(tmp_path, rows=(5,)))
    with pytest.raises(ValueError, match="No family 'helix'"):
        load_suite(_config(tmp_path, families=("helix",)))


def test_the_tail_fades_smoothly_into_rest_inside_its_span():
    tail = np.full((1000, 3), 7.0)
    out = fade_out(tail)
    assert out[-1].tolist() == [0.0, 0.0, 0.0]
    assert np.all(np.abs(out) <= 7.0)
    # C2: the window's first steps are flat (no velocity or acceleration jump).
    assert abs(out[0, 0] - 7.0) < 1e-6 and abs(out[1, 0] - 2 * out[0, 0] + 7.0) < 1e-6


def test_the_reference_is_hold_case_fade_hold(tmp_path):
    case = load_suite(_config(tmp_path)).cases[0]
    ref, sl = reference(case, RATE)
    hold = round(0.2 * RATE)
    assert sl == slice(hold, hold + 500)
    assert np.array_equal(ref[sl], case.path_um)
    assert not ref[:hold].any() and not ref[-hold:].any()
    assert len(ref) == 2 * hold + 500 + 200


def test_a_suite_runs_each_case_and_stops_at_the_first_trip(tmp_path):
    cfg = _config(tmp_path, max_output=100.0)
    suite = load_suite(cfg)
    board, kill = Board(nn_output=0), Kill()

    async def go():  # type: ignore[no-untyped-def]
        return await run_suite(board, cfg, suite, echo=lambda _: None, kill=kill)

    # Clean: the fake stage tracks 3 counts off on every axis (3D norm).
    record, results = asyncio.run(go())
    assert [r.tripped for r in results] == [None] * 4
    first = results[0]
    norm = 3 * 0.256 * 3**0.5
    assert first.rms_nm == pytest.approx(norm)
    assert first.max_nm == pytest.approx(norm)
    assert (record / "summary.md").exists() and (record / "summary.json").exists()
    assert "| line_00 |" in (record / "summary.md").read_text()

    board, kill = Board(nn_output=500), Kill()  # past max_output: trips
    record, results = asyncio.run(go())
    assert len(results) == 1 and results[0].tripped and kill.calls
