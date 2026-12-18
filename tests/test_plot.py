"""
The interactive viewer: which series a capture offers, in which units, and
the spectrum it draws.
"""

import os
from pathlib import Path
from typing import Any, cast

import h5py
import numpy as np
import pytest
from tests.test_drive import drive_config

from janus_motus.plotdata import amplitude_spectrum, load_capture

FS = 20000.0


def _capture(path: Path, counts_per_unit: float, n: int = 20000) -> Path:
    t = np.arange(n + 1) / FS
    sp = -np.clip(t - 0.05, 0.0, 0.1) * 1e6  # a ramp, in setpoint units
    with h5py.File(path, "w") as f:
        f["PCAP.TS_START.Value"] = t
        f["PGEN1.OUT.Value"] = sp
        f["INENC1.VAL.Value"] = sp * counts_per_unit + 4000.0
        f["PID.REAL_OUTPUT.Value"] = np.zeros(n + 1)
        f["PCAP.BITS0.Value"] = np.zeros(n + 1, dtype=np.int32)
    return path


def test_a_capture_matching_the_rig_offers_nm_series(tmp_path: Path):
    config = drive_config(tmp_path)  # rig scales: 3.906 counts per setpoint unit
    cap = load_capture(_capture(tmp_path / "x_trajectory.h5", 1 / 0.256), config)
    derived = [s for s in cap.series if s.derived]

    assert [s.key for s in derived] == ["setpoint_nm", "measured_nm", "error_nm"]
    assert all(s.unit == "nm" for s in derived)
    assert cap.default_visible() == ["setpoint_nm", "measured_nm"]
    assert "Scales check out" in cap.note


def test_a_capture_from_unrecognised_scales_is_shown_raw_only(tmp_path: Path):
    # 2 units per setpoint unit matches neither a raw capture (3.906) nor a
    # 0.256-scaled one (1.0): its nm cannot be known, so none are offered.
    config = drive_config(tmp_path)
    cap = load_capture(_capture(tmp_path / "panda-capture1.h5", 2.0), config)

    assert not any(s.derived for s in cap.series)
    assert "Raw data only" in cap.note
    assert "2.0000 encoder counts per setpoint unit" in cap.note
    # Defaults to the setpoint/encoder pair, not whatever sorts first.
    assert cap.default_visible() == ["INENC1.VAL.Value", "PGEN1.OUT.Value"]


def test_a_deltabot_capture_scaled_by_hand_is_recognised(tmp_path: Path):
    # The old captures were taken with SCALE 0.256 set on the board, so they
    # move 1.0 captured units per setpoint unit and carry no janus record.
    config = drive_config(tmp_path)
    cap = load_capture(_capture(tmp_path / "panda-capture1.h5", 1.0), config)

    assert "Scales check out" in cap.note
    assert any(s.key == "error_nm" for s in cap.series)


def test_time_bases_and_bit_words_are_not_offered_as_signals(tmp_path: Path):
    cap = load_capture(_capture(tmp_path / "x_trajectory.h5", 1 / 0.256))
    labels = [s.label for s in cap.series]

    assert labels == ["INENC1.VAL", "PGEN1.OUT", "PID.REAL_OUTPUT"]
    assert all(s.unit == "raw" for s in cap.series)
    # Time from PCAP, zeroed, with the arming row dropped.
    assert cap.series[0].time[0] == 0.0
    assert abs(cap.series[0].time[1] - 1 / FS) < 1e-12


def test_the_spectrum_reads_a_sine_at_its_amplitude():
    t = np.arange(40000) / FS
    freq, amp = amplitude_spectrum(t, 0.015 * np.sin(2 * np.pi * 24.0 * t) + 3.0)

    peak = int(np.argmax(amp))
    assert abs(freq[peak] - 24.0) < 1.0
    assert abs(amp[peak] - 0.015) < 0.0015  # within the Hann window's scalloping
    assert freq[0] > 0.0  # the removed mean is not reported


def test_a_spectrum_needs_samples():
    with pytest.raises(ValueError, match="Too few"):
        amplitude_spectrum(np.arange(3.0), np.zeros(3))


def test_the_window_draws_both_views(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    monkeypatch.setenv(
        "QT_QPA_PLATFORM", os.environ.get("QT_QPA_PLATFORM", "offscreen")
    )
    from PySide6 import QtWidgets

    from janus_motus.gui.plotter import PlotterWindow

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    config = drive_config(tmp_path)
    window = PlotterWindow(
        load_capture(_capture(tmp_path / "x_trajectory.h5", 1 / 0.256), config)
    )
    app.processEvents()

    shown = [r.series.key for r in window.visible_rows()]
    assert shown == ["setpoint_nm", "measured_nm"]

    # The spectrum covers the metrics bounds, which start on the hold.
    window.plot.getViewBox().setRange(xRange=(0.05, 0.15), padding=0)
    window.fft_button.setChecked(True)
    app.processEvents()
    assert window.title == "Spectrum of t = 0.150 to 1.000 s"

    # Returning restores the time view's own zoom.
    window.fft_button.setChecked(False)
    app.processEvents()
    lo, hi = window.plot.getViewBox().viewRange()[0]
    assert abs(lo - 0.05) < 1e-6 and abs(hi - 0.15) < 1e-6

    # Mixing nm and raw on one axis is called out.
    for row in window.rows:
        row.check.setChecked(row.series.key in ("error_nm", "INENC1.VAL.Value"))
    app.processEvents()
    assert "not comparable" in window.statusBar().currentMessage()
    window.close()


def test_line_width_and_style_are_per_series(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    monkeypatch.setenv(
        "QT_QPA_PLATFORM", os.environ.get("QT_QPA_PLATFORM", "offscreen")
    )
    from PySide6 import QtCore, QtWidgets

    from janus_motus.gui.plotter import DEFAULT_WIDTH, PlotterWindow

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window = PlotterWindow(
        load_capture(
            _capture(tmp_path / "x_trajectory.h5", 1 / 0.256), drive_config(tmp_path)
        )
    )
    setpoint, measured = window.rows[0], window.rows[1]

    # Wider than matplotlib's hairline by default.
    assert DEFAULT_WIDTH > 1.0
    assert setpoint.pen().widthF() == DEFAULT_WIDTH
    assert setpoint.pen().style() == QtCore.Qt.PenStyle.SolidLine

    setpoint.width_box.setValue(4.0)
    setpoint.style_box.setCurrentIndex(1)  # dashed
    app.processEvents()

    assert setpoint.pen().widthF() == 4.0
    assert setpoint.pen().style() == QtCore.Qt.PenStyle.DashLine
    # One series' choice does not leak into another's.
    assert measured.pen().widthF() == DEFAULT_WIDTH
    assert measured.pen().style() == QtCore.Qt.PenStyle.SolidLine
    window.close()


# --- remembered line settings ----------------------------------------------


def test_line_settings_round_trip(tmp_path: Path):
    from janus_motus.plotdata import LineStyle, StyleStore

    path = tmp_path / "plot_styles.json"
    StyleStore(path).put("setpoint (nm)", LineStyle("#123456", 3.5, "dashed"))

    again = StyleStore(path)
    assert again.get("setpoint (nm)") == LineStyle("#123456", 3.5, "dashed")
    assert again.get("never seen") is None


def test_an_unreadable_settings_file_is_set_aside_not_fatal(tmp_path: Path):
    from janus_motus.plotdata import StyleStore

    path = tmp_path / "plot_styles.json"
    path.write_text("{not json")

    store = StyleStore(path)

    assert store.get("anything") is None
    assert (tmp_path / "plot_styles.unreadable.json").exists()


def _window(tmp_path: Path, store: object = None):  # type: ignore[no-untyped-def]
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PySide6 import QtWidgets

    from janus_motus.gui.plotter import PlotterWindow

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    cap = load_capture(
        _capture(tmp_path / "x_trajectory.h5", 1 / 0.256), drive_config(tmp_path)
    )
    return app, PlotterWindow(cap, store)  # type: ignore[arg-type]


def test_a_changed_line_is_remembered_for_the_next_window(tmp_path: Path):
    from janus_motus.plotdata import StyleStore

    path = tmp_path / "plot_styles.json"
    app, first = _window(tmp_path, StyleStore(path))
    setpoint = first.rows[0]
    setpoint.width_box.setValue(5.0)
    setpoint.style_box.setCurrentIndex(2)  # dotted
    app.processEvents()
    first.close()

    _, second = _window(tmp_path, StyleStore(path))
    restored = second.rows[0]

    assert restored.series.label == "setpoint (nm)"
    assert restored.width_box.value() == 5.0
    assert restored.style_box.currentText() == "dotted"
    # Untouched series keep the defaults.
    assert second.rows[1].width_box.value() == 2.0
    second.close()


# --- legend and metrics -----------------------------------------------------


def test_the_hold_is_found_and_is_the_default_bounds(tmp_path: Path):
    _, window = _window(tmp_path)

    # Setpoint rests to 0.05 s, ramps to 0.15 s, then holds to the end.
    assert window.capture.hold is not None
    lo, hi = window.capture.hold
    assert abs(lo - 0.15) < 1e-3 and abs(hi - 1.0) < 1e-3
    assert window.bounds == window.capture.hold
    assert "Window: 0.150 to 1.000 s" in window.metrics_text
    window.close()


def test_hold_detection_prefers_the_plateau_over_the_rest():
    from janus_motus.plotdata import hold_window

    t = np.arange(10000) / 1000.0  # 10 s
    sp = np.zeros(t.size)
    sp[(t >= 2.0) & (t < 3.0)] = np.linspace(0.0, -500.0, 1000)
    sp[(t >= 3.0) & (t < 7.0)] = -500.0  # plateau, 4 s
    sp[(t >= 7.0) & (t < 8.0)] = np.linspace(-500.0, 0.0, 1000)

    hold = hold_window(t, sp)
    assert hold is not None
    assert abs(hold[0] - 3.0) < 0.01 and abs(hold[1] - 6.999) < 0.01


def test_a_setpoint_that_never_holds_has_no_hold():
    from janus_motus.plotdata import hold_window

    t = np.arange(1000) / 1000.0
    assert hold_window(t, t * 100.0) is None


def test_metrics_cover_recorded_motion_not_the_setpoint(tmp_path: Path):
    _, window = _window(tmp_path)  # opens showing setpoint and measured

    assert "measured (nm)" in window.metrics_text
    assert "setpoint (nm)" not in window.metrics_text
    # Raw commands and controller signals are not motion either.
    motion = {r.series.label for r in window.rows if r.series.motion}
    assert motion == {"measured (nm)", "following error (nm)", "INENC1.VAL"}
    window.close()


def test_with_only_the_setpoint_shown_the_panel_says_what_to_tick(tmp_path: Path):
    app, window = _window(tmp_path)
    for row in window.rows:
        row.check.setChecked(row.series.key == "setpoint_nm")
    app.processEvents()

    assert window.metrics_text == ""
    assert "recorded-motion" in window.metrics.text()
    window.close()


def test_typed_bounds_move_the_numbers(tmp_path: Path):
    app, window = _window(tmp_path)
    for row in window.rows:
        row.check.setChecked(row.series.key == "measured_nm")
    held = window.metrics_text

    window.from_box.setValue(0.06)
    window.to_box.setValue(0.14)
    app.processEvents()

    assert window.bounds == (0.06, 0.14)
    assert "Window: 0.060 to 0.140 s" in window.metrics_text
    assert window.metrics_text != held  # on the ramp, not the hold
    window.close()


def test_bounds_can_be_taken_from_the_view_and_reset_to_the_hold(tmp_path: Path):
    app, window = _window(tmp_path)
    window.plot.getViewBox().setRange(xRange=(0.3, 0.5), padding=0)
    app.processEvents()

    window.view_button.click()
    assert abs(window.bounds[0] - 0.3) < 1e-6 and abs(window.bounds[1] - 0.5) < 1e-6

    window.hold_button.click()
    assert window.bounds == window.capture.hold
    window.close()


def test_reversed_bounds_are_put_in_order(tmp_path: Path):
    _, window = _window(tmp_path)
    window.set_bounds(0.6, 0.2)

    assert window.bounds == (0.2, 0.6)
    window.close()


def test_the_fft_view_reports_the_strongest_line(tmp_path: Path):
    app, window = _window(tmp_path)
    window.fft_button.setChecked(True)
    app.processEvents()

    assert window.metrics_text.startswith("Strongest line")
    assert " Hz at " in window.metrics_text
    window.close()


def test_metrics_can_be_hidden(tmp_path: Path):
    app, window = _window(tmp_path)
    window.metrics_box.setChecked(False)
    app.processEvents()

    assert window.metrics_text == ""
    assert not window.metrics_panel.isVisible()
    window.close()


def test_metrics_sit_in_the_left_column_not_on_the_plot(tmp_path: Path):
    _, window = _window(tmp_path)

    # Nothing is floated over the data: the panel is not a child of the plot.
    assert window.metrics.parent() is not window.plot
    assert not window.plot.isAncestorOf(window.metrics)
    window.close()


def test_the_legend_sits_on_a_panel(tmp_path: Path):
    _, window = _window(tmp_path)

    assert window.legend.opts["brush"].color().alpha() > 0
    window.close()


def test_the_bounds_are_not_drawn_on_the_plot(tmp_path: Path):
    pg = pytest.importorskip("pyqtgraph")

    _, window = _window(tmp_path)
    plot_item = cast(Any, window.plot.getPlotItem())
    items = cast(list[Any], plot_item.items)

    assert not any(isinstance(i, pg.LinearRegionItem) for i in items)
    window.close()
