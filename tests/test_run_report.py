"""
The following-error report: loading a run (the scored rows, a PID's nm
reference converted to counts), the metrics against known signals, the
peak-keeping envelope, and repeats aggregated.
"""

from __future__ import annotations

import json
from pathlib import Path

import h5py
import numpy as np
import pytest

from janus_motus.figures import playback
from janus_motus.run_report import (
    TOTAL,
    Signals,
    aggregate,
    envelope,
    metrics,
    metrics_table,
)


def _record(tmp_path: Path, kind: str, n: int = 4000) -> Path:
    """A run: the stage 3 counts behind the reference on every axis."""

    rec = tmp_path / kind
    rec.mkdir(parents=True)
    nn = kind == "nn"
    axes = ["x", "y", "z"] if nn else ["x"]
    cpu = 1.0 if nn else 1000 / 256
    rest = [-1000, 200, 50][: len(axes)]
    t = np.arange(n)
    with h5py.File(rec / "nn_run.h5", "w") as f:
        for i, _ in enumerate(axes):
            ref_counts = rest[i] + np.round(4000 * np.sin(2 * np.pi * t / 1000))
            f[f"PGEN{i + 1}.OUT.Value"] = np.round(ref_counts / cpu).astype(np.int64)
            f[f"INENC{i + 1}.VAL.Value"] = np.round(ref_counts).astype(np.int64) - 3
            out = f"NN.OUT{i}.Value" if nn else "SERVO_PID.OUTPUT.Value"
            f[out] = np.full(n, 7 * (i + 1))
    (rec / "result.json").write_text(
        json.dumps(
            {
                "loop": "NN1" if nn else "SERVO_PID1",
                "kind": kind,
                "axes": axes,
                "counts_per_unit": cpu,
                "rest_counts": rest,
                "scored": [999, 2999],
            }
        )
    )
    return rec


def test_a_run_loads_its_scored_rows_per_axis_and_the_total(tmp_path: Path):
    s = Signals.load(_record(tmp_path, "nn"))
    assert s.axes == ("x", "y", "z") and s.moved == ("x", "y", "z")
    assert len(s.t) == 2000  # rows 999..2999 are samples 1000..3000
    assert np.allclose(s.error_nm, 3 * 0.256)
    assert np.allclose(s.total_nm, 3 * 0.256 * 3**0.5)


def test_a_pid_reference_in_nm_is_compared_in_counts(tmp_path: Path):
    s = Signals.load(_record(tmp_path, "servo"))
    assert s.axes == ("x",) and s.controller == "servo"
    # The nm table's rounding, at most half a nm, plus the 3 counts.
    assert np.abs(s.error_nm - 3 * 0.256).max() <= 0.51


def test_metrics_of_a_known_signal():
    t = np.arange(100_000) / 10_000
    e = 5.0 + 10.0 * np.sin(2 * np.pi * 7 * t)  # mean 5, std 10/sqrt(2)
    s = Signals("t", "nn", ("x",), ("x",), t, np.zeros((len(t), 1)),
                np.zeros((len(t), 1)), e[:, None], np.zeros((len(t), 1)))  # fmt: skip
    m = metrics(s)["x"]
    assert m["mean"] == pytest.approx(5.0, abs=1e-6)
    assert m["std"] == pytest.approx(10 / 2**0.5, rel=1e-4)
    assert m["rms"] == pytest.approx((25 + 50) ** 0.5, rel=1e-4)
    assert m["abs_worst"] == pytest.approx(15.0, rel=1e-6)
    assert m["band99_hi"] == pytest.approx(15.0, abs=0.01)
    assert m["band99_lo"] == pytest.approx(-5.0, abs=0.01)
    assert metrics(s)[TOTAL]["worst"] == pytest.approx(15.0, rel=1e-6)
    lines = metrics_table(metrics(s))
    assert (
        lines[0].startswith("| axis | mean | std | RMS") and "| x | 5.00 |" in lines[2]
    )


def test_the_envelope_keeps_every_peak():
    t = np.arange(100_000.0)
    y = np.zeros_like(t)
    y[12_345], y[77_777] = 9.0, -4.0
    tt, yy = envelope(t, y, 400)
    assert len(yy) == 400 and yy.max() == 9.0 and yy.min() == -4.0
    assert np.all(np.diff(tt) >= 0)


def test_repeats_aggregate_to_mean_and_spread():
    agg = aggregate([{"x": {"rms": 10.0}}, {"x": {"rms": 14.0}}])
    mean, sd = agg["x"]["rms"]
    assert mean == 12.0 and sd == pytest.approx(2**0.5 * 2)


def test_playback_labels():
    assert playback(10.0, 150, 15) == "real time"
    assert playback(45.0, 150, 15) == "4.5× speed"
    assert playback(7.5, 150, 15) == "1.3× slow motion"
    assert playback(1.0, 150, 15) == "10× slow motion"


def test_a_held_axis_gets_a_moved_only_total(tmp_path: Path):
    t = np.arange(2000) / 10_000
    ref = np.zeros((2000, 3))
    ref[:, 0] = np.sin(2 * np.pi * 5 * t)  # x moves; y and z held
    err = np.zeros((2000, 3))
    err[:, 0], err[:, 1] = 3.0, 4.0
    s = Signals("t", "nn", ("x", "y", "z"), ("x",), t, ref, ref, err,
                np.zeros((2000, 3)))  # fmt: skip
    m = metrics(s)
    assert m[TOTAL]["rms"] == pytest.approx(5.0) and m["total_moved"][
        "rms"
    ] == pytest.approx(3.0)
    assert any(line.startswith("| moved only |") for line in metrics_table(m))


def test_speeds_are_along_the_moved_axes_with_no_edge_artefact():
    t = np.arange(20_000) / 10_000
    ref = np.zeros((len(t), 3))
    ref[:, 0] = 1000 + 1500.0 * t  # 1.5 mm/s along x, far from 0
    ref[:, 1] = 5.0
    s = Signals("t", "nn", ("x", "y", "z"), ("x",), t, ref, ref.copy(),
                np.zeros_like(ref), np.zeros_like(ref))  # fmt: skip
    assert np.allclose(s.ref_speed, 1.5)
    # Averaged, padded with its end values: no fake jump at either end.
    assert np.allclose(s.stage_speed[20:-20], 1.5) and s.stage_speed.max() < 1.6


def test_the_cube_draws_y_vertical(tmp_path: Path):
    from janus_motus.run_report import _layout

    t = np.arange(500) / 10_000
    ref = np.stack([np.sin(t * 50), np.cos(t * 50), t], axis=1)
    s = Signals("t", "nn", ("x", "y", "z"), ("x", "y", "z"), t, ref, ref.copy(),
                np.zeros_like(ref), np.zeros_like(ref))  # fmt: skip
    lay = _layout(s, "t")
    assert lay.path_axes == ("x", "z", "y") and lay.path.get_zlabel() == "y (µm)"


def test_the_spectrum_finds_the_band_and_line():
    from janus_motus.run_report import spectrum

    t = np.arange(20_000) / 10_000
    sp = spectrum(3.0 * np.sin(2 * np.pi * 200 * t) + 1.0 * np.sin(2 * np.pi * 20 * t))
    assert sp["peak_hz"] == pytest.approx(200, abs=1)
    assert sp["power_150_300hz_share"] == pytest.approx(0.9, abs=0.02)
    assert sp["power_0_50hz_share"] == pytest.approx(0.1, abs=0.02)


def test_the_line_matrix_tables_and_plots_each_direction(tmp_path: Path):
    from janus_motus.run_report import line_matrix

    def m(axis: str, rms: float, share: float) -> dict[str, dict[str, float]]:
        return {axis: {"rms": rms, "abs_p99": 3 * rms, "power_150_300hz_share": share}}

    groups = {
        ("line_+y_1.5mm_s", "c", "nn"): [m("y", 100.0, 0.2)],
        ("line_-y_1.5mm_s", "c", "nn"): [m("y", 600.0, 0.8), m("y", 640.0, 0.8)],
        ("line_-y_3mm_s", "c", "nn"): [m("y", 1200.0, 0.9)],
        ("line_+x_1.5mm_s", "c", "servo"): [m("x", 300.0, 0.1)],
        ("cone", "cone", "nn"): [m("x", 1.0, 0.0)],
    }
    lines, paths = line_matrix(tmp_path, groups)
    text = "\n".join(lines)
    assert (
        "| NN (v13t-stage46) | -y | 620 / 1,860 (80 Hz 0%, 200 Hz 80%) | "
        "1,200 / 3,600 (80 Hz 0%, 200 Hz 90%) |" in text
    )
    servo = (
        "| SERVO_PID (reference gains) | +x | 300 / 900 (80 Hz 0%, 200 Hz 10%) | - |"
    )
    assert servo in text
    assert all(p.exists() for p in paths)
    assert line_matrix(tmp_path, {("cone", "cone", "nn"): [m("x", 1.0, 0.0)]}) == (
        [],
        [],
    )


def test_the_session_report_is_the_same_serial_or_parallel(tmp_path: Path):
    from PIL import Image

    from janus_motus.run_report import report_session

    runs = []
    for kind in ("nn", "servo"):
        for rep in range(2):
            rec = _record(tmp_path / f"{kind}{rep}", kind)
            runs.append({"item": "lines", "case": "lines", "controller": kind,
                         "repeat": rep, "record": str(rec),
                         "tripped": None})  # fmt: skip
    texts = []
    for workers, name in ((1, "serial"), (2, "parallel")):
        session = tmp_path / name
        session.mkdir()
        (session / "session.json").write_text(json.dumps({"name": "t", "runs": runs}))
        report = report_session(session, gifs=True, workers=workers)
        texts.append(report.read_text().replace(name, "X"))
        with Image.open(session / "report/lines/lines_nn/run.gif") as gif:
            assert gif.n_frames == 150
            gif.seek(149)
            rgb = np.asarray(gif.convert("RGB")).reshape(-1, 3).astype(int)
        # The NN's blue survives the shared palette.
        assert (np.abs(rgb - [0x25, 0x7D, 0xE0]).sum(axis=1) < 30).any()
    assert texts[0] == texts[1]
    assert "(n = 2)" in texts[0] and "Animation (repeat 1)" in texts[0]


def test_the_direction_matrix_covers_plane_shapes_and_counts_the_held_axis(
    tmp_path: Path,
):
    from janus_motus.run_report import line_matrix

    def plane(rms_xz: float, rms_y: float) -> dict[str, dict[str, float]]:
        return {
            "x": {"rms": rms_xz, "power_150_300hz_share": 0.0},
            "y": {"rms": rms_y, "power_150_300hz_share": 1.0},  # held, ringing
            "z": {"rms": rms_xz, "power_150_300hz_share": 0.0},
            "total_moved": {"rms": rms_xz * 2**0.5, "p99": 3.0},
        }

    groups = {
        ("drift_+x-z_3mm_s", "c", "nn"): [plane(100.0, 10.0)],
        ("drift_-x+z_3mm_s", "c", "nn"): [plane(100.0, 300.0)],
    }
    lines, paths = line_matrix(tmp_path, groups)
    text = "\n".join(lines)
    assert (
        "drifting circles" in text and (tmp_path / "report/drift_matrix.png").exists()
    )
    # The held y's ringing counts: 300² / (100² + 300² + 100²) = 82%.
    assert "| -x+z | 141 / 3 (80 Hz 0%, 200 Hz 82%) |" in text
    assert "| +x-z | 141 / 3 (80 Hz 0%, 200 Hz 0%) |" in text


def test_the_line_matrix_lists_a_tuned_controller_without_an_nn(tmp_path: Path):
    from janus_motus.run_report import line_matrix

    def m(rms: float) -> dict[str, dict[str, float]]:
        return {"z": {"rms": rms, "abs_p99": 3 * rms, "power_150_300hz_share": 0.0}}

    groups = {
        ("line_+z_1.5mm_s", "c", "bo_z"): [m(58.0)],
        ("line_-z_3mm_s", "c", "bo_z"): [m(135.0)],
    }
    lines, paths = line_matrix(tmp_path, groups)
    text = "\n".join(lines)
    assert "| bo_z | +z | 58 / 174 (80 Hz 0%, 200 Hz 0%) | - |" in text
    assert "| bo_z | -z | - | 135 / 405 (80 Hz 0%, 200 Hz 0%) |" in text
    assert all(p.exists() for p in paths)
