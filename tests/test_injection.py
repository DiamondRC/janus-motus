import json
import math
from pathlib import Path

import h5py
import numpy as np
import pytest

from janus_motus.injection import analyse_session, largest_sv, op_name
from janus_motus.shapes import build, injection

RATE = 10_000.0
NM = 0.256  # nm per count


def _filter(r: np.ndarray, gain: float, delay: int) -> np.ndarray:
    out = np.zeros_like(r)
    out[delay:] = gain * r[: len(r) - delay]
    return out


def _fake_run(root: Path, spec: dict, responses: dict[str, tuple[float, int]]) -> dict:
    """
    A capture of an inject shape where the error on each axis is a known
    gain and delay of the injection, by direction (sign -> (gain, delay)),
    plus noise; the position follows the reference otherwise exactly.
    """

    shape = build(spec, None, RATE)  # type: ignore[arg-type]
    info = shape.info["inject"]
    motion = shape.motion_um  # um, rows
    n = len(motion)
    r = injection(info, n, RATE)
    err = np.zeros((n, 3))
    rng = np.random.default_rng(0)
    j = "xyz".index(info["inject_axis"])
    for a, b, sign in info["windows"]:
        gain, delay = responses[sign]
        err[a:b, j] = _filter(r, gain, delay)[a:b]
        err[a:b, (j + 1) % 3] = _filter(r, 0.1 * gain, delay)[a:b]  # cross-axis
    err += rng.normal(0, 5.0, err.shape)
    ref_counts = np.round(motion * 1000 / NM)
    pos_counts = np.round(ref_counts - err / NM)
    # Capture sample s = table row s - 1: shift by one.
    ref_cap = np.vstack([ref_counts[:1], ref_counts])
    pos_cap = np.vstack([pos_counts[:1], pos_counts])
    root.mkdir(parents=True)
    with h5py.File(root / "nn_run.h5", "w") as f:
        for k in range(3):  # as PandA names captures: <field>.Value
            f[f"PGEN{k + 1}.OUT.Value"] = ref_cap[:, k].astype(np.int64)
            f[f"INENC{k + 1}.VAL.Value"] = pos_cap[:, k].astype(np.int64)
    result = {
        "inject": info,
        "columns": {
            "axes": ["x", "y", "z"],
            "ref": [f"PGEN{k + 1}.OUT" for k in range(3)],
            "pos": [f"INENC{k + 1}.VAL" for k in range(3)],
            "counts_per_unit": 1.0,
            "nm_per_count": NM,
            "rate_hz": RATE,
        },
    }
    (root / "result.json").write_text(json.dumps(result))
    return {"item": "i", "case": "i", "controller": "nn", "repeat": 0,
            "record": str(root), "tripped": None}  # fmt: skip


def test_recovers_a_known_response_per_direction(tmp_path: Path) -> None:
    session = tmp_path / "session"
    runs = []
    for k, inj in enumerate("xyz"):
        spec = {"shape": "inject", "axis": "x", "inject_axis": inj,
                "speed_um_s": 3000, "duration_s": 4, "inject_rms_nm": 200}  # fmt: skip
        runs.append(
            _fake_run(tmp_path / f"run{k}", spec, {"+": (0.5, 3), "-": (2.0, 7)})
        )
    session.mkdir()
    (session / "session.json").write_text(json.dumps({"runs": runs}))
    acc = analyse_session(session)[200.0]
    assert set(acc) == {"+x 3 mm/s", "-x 3 mm/s"}
    for name, (gain, delay) in (("+x 3 mm/s", (0.5, 3)), ("-x 3 mm/s", (2.0, 7))):
        ac = acc[name]
        g = ac.response()
        f = ac.lines
        want = gain * np.exp(-2j * math.pi * f * delay / RATE)
        for j in range(3):
            assert np.allclose(g[:, j, j], want, rtol=0.03, atol=0.02)
            assert np.allclose(np.abs(g[:, (j + 1) % 3, j]), 0.1 * gain, atol=0.02)
        assert (ac.periods >= 8).all()  # each injected axis's periods
        # The full matrix's largest singular value: gain times that of
        # I + 0.1 (cyclic shift), = 1.1 gain.
        assert np.allclose(largest_sv(g), 1.1 * gain, rtol=0.03)
        assert (np.nan_to_num(ac.stderr()) < 0.05 * gain).all()


def test_rest_and_one_axis(tmp_path: Path) -> None:
    session = tmp_path / "session"
    spec = {"shape": "inject", "axis": "x", "inject_axis": "y", "speed_um_s": 0,
            "duration_s": 2, "inject_rms_nm": 100, "period_s": 0.05}  # fmt: skip
    runs = [_fake_run(tmp_path / "run", spec, {"rest": (0.3, 0)})]
    session.mkdir()
    (session / "session.json").write_text(json.dumps({"runs": runs}))
    acc = analyse_session(session)[100.0]
    g = acc["rest"].response()
    assert np.allclose(g[:, 1, 1], 0.3, atol=0.03)
    assert np.isnan(g[:, :, 0]).all()  # x never injected
    assert np.isnan(largest_sv(g)).all()
    assert acc["rest"].lines[0] == 40.0 and acc["rest"].lines[1] == 60.0


def test_inject_windows_are_whole_and_at_speed() -> None:
    spec = {"shape": "inject", "axis": "z", "inject_axis": "z", "speed_um_s": 1500,
            "duration_s": 6, "length_um": 1000}  # fmt: skip
    shape = build(spec, None, RATE)  # type: ignore[arg-type]
    info = shape.info["inject"]
    m = shape.motion_um
    signs = [w[2] for w in info["windows"]]
    assert signs[:4] == ["+", "-", "+", "-"] and signs.count("+") == signs.count("-")
    for a, b, sign in info["windows"]:
        v = np.diff(m[a:b, 2] - injection(info, len(m), RATE)[a:b] / 1000) * RATE
        assert np.all(np.abs(v) > 0.97 * 1500)
        assert np.all(np.sign(v) == (1 if sign == "+" else -1))
    assert abs(m[0]).max() == 0 and abs(m[-1]).max() < 1e-9  # rest at both ends
    assert op_name("z", 1500, "-") == "-z 1.5 mm/s"


def test_period_must_be_whole_ticks() -> None:
    spec = {"shape": "inject", "axis": "x", "inject_axis": "x", "period_s": 0.00015}
    with pytest.raises(ValueError):
        build(spec, None, RATE)  # type: ignore[arg-type]


def test_odd_lines_miss_mains_harmonics() -> None:
    from janus_motus.shapes import multisine_lines

    period, lines = multisine_lines({"period_s": 0.2, "odd_only": True})
    assert lines[:3] == [45.0, 55.0, 65.0] and lines[-1] == 395.0
    assert all(round(f) % 50 for f in lines)


def test_levels_kept_apart(tmp_path: Path) -> None:
    session = tmp_path / "session"
    runs = []
    for k, rms in enumerate((50.0, 400.0)):
        spec = {"shape": "inject", "axis": "x", "inject_axis": "x", "speed_um_s": 0,
                "duration_s": 1, "inject_rms_nm": rms}  # fmt: skip
        runs.append(_fake_run(tmp_path / f"r{k}", spec, {"rest": (0.2 * (k + 1), 0)}))
    session.mkdir()
    (session / "session.json").write_text(json.dumps({"runs": runs}))
    levels = analyse_session(session)
    assert sorted(levels) == [50.0, 400.0]
    assert np.allclose(levels[400.0]["rest"].response()[:, 0, 0], 0.4, atol=0.03)


def test_report_with_levels(tmp_path: Path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    """The whole report: tables, a figure per level and the amplitude figure."""

    import janus_motus.nn_linear as nl
    from janus_motus.injection import report

    def fake_predict(controller, baseline, rms_nm=20.0, workers=None, encoder=None):  # type: ignore[no-untyped-def]
        f = np.arange(40.0, 451.0)
        e = np.tile(np.eye(3, dtype=complex) * (rms_nm / 100.0), (len(f), 1, 1))
        return [
            nl.Prediction(op, f, {13e-6: np.ones(len(f))}, {13e-6: e})
            for op in nl.OperatingPoint.all()
        ]

    monkeypatch.setattr(nl, "predict", fake_predict)
    session = tmp_path / "session"
    runs = []
    for k, rms in enumerate((50.0, 400.0)):
        for inj in "xyz":
            spec = {"shape": "inject", "axis": "x", "inject_axis": inj,
                    "speed_um_s": 3000, "duration_s": 2, "inject_rms_nm": rms,
                    "period_s": 0.2, "odd_only": True}  # fmt: skip
            runs.append(
                _fake_run(tmp_path / f"r{k}{inj}", spec, {"+": (0.5, 2), "-": (2.0, 5)})
            )
    session.mkdir()
    (session / "session.json").write_text(json.dumps({"runs": runs}))
    path = report(session, Path("ctrl"), Path("base"))
    assert path is not None
    text = path.read_text()
    assert "## Injected 50 nm RMS" in text and "## Injected 400 nm RMS" in text
    assert "| +x 3 mm/s |" in text and "| -x 3 mm/s |" in text
    out = session / "injection"
    for name in (
        "amplitude.png",
        "error_response_50nm.png",
        "error_response_400nm.png",
    ):
        assert (out / name).is_file()
    data = json.loads((out / "injection.json").read_text())
    assert set(data) == {"50", "400"}
