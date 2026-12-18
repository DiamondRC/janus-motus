"""
Interactive viewer for a capture: pick series, colours and lines, zoom, FFT.

Mouse: wheel zooms, drag pans, right-drag stretches an axis, and right-click
offers view options. The metrics panel describes the recorded motion
between two bounds, the hold by default: type them, or take them from the
current zoom. The FFT view covers the same bounds.
"""

# pyright: reportUnknownMemberType=false, reportUnknownVariableType=false
# pyright: reportUnknownArgumentType=false, reportMissingModuleSource=false
# pyright: reportUntypedBaseClass=false, reportAttributeAccessIssue=false

from __future__ import annotations

import html
from typing import Any

import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtWidgets

from janus_motus.plotdata import (
    Capture,
    LineStyle,
    Series,
    StyleStore,
    amplitude_spectrum,
    spectrum_peak,
    window_metrics,
)

# Matplotlib's tab10, so colours read the same as the static report plots.
PALETTE = (
    "#1f77b4",
    "#ff7f0e",
    "#2ca02c",
    "#d62728",
    "#9467bd",
    "#8c564b",
    "#e377c2",
    "#7f7f7f",
    "#bcbd22",
    "#17becf",
)

# Default line width in pixels. Thicker than matplotlib's default because a
# screen plot of dense data at width 1 reads as hairline noise.
DEFAULT_WIDTH = 2.0

# (name, Qt pen style). Names are what the settings file records.
LINE_STYLES = (
    ("solid", QtCore.Qt.PenStyle.SolidLine),
    ("dashed", QtCore.Qt.PenStyle.DashLine),
    ("dotted", QtCore.Qt.PenStyle.DotLine),
    ("dash-dot", QtCore.Qt.PenStyle.DashDotLine),
)
_STYLE_NAMES = [name for name, _ in LINE_STYLES]

# Semi-opaque white, so the curves behind stay faintly visible.
PANEL_FILL = (255, 255, 255, 225)


class SeriesRow(QtWidgets.QWidget):
    """
    One series in the key list: show/hide, colour, width and line style.
    """

    def __init__(
        self,
        series: Series,
        style: LineStyle,
        visible: bool,
        on_change: Any,
        on_style: Any,
    ):
        super().__init__()
        self.series = series
        self.colour = QtGui.QColor(style.colour)
        self._on_change = on_change
        self._on_style = on_style

        self.check = QtWidgets.QCheckBox(f"{series.label}")
        self.check.setChecked(visible)
        self.check.setToolTip(f"{series.key}  [{series.unit}]")
        self.check.toggled.connect(self._toggled)

        self.swatch = QtWidgets.QPushButton()
        self.swatch.setFixedSize(22, 18)
        self.swatch.setToolTip("Change colour")
        self.swatch.clicked.connect(self._pick)
        self._paint()

        self.width_box = QtWidgets.QDoubleSpinBox()
        self.width_box.setRange(0.5, 8.0)
        self.width_box.setSingleStep(0.5)
        self.width_box.setDecimals(1)
        self.width_box.setValue(style.width)
        self.width_box.setFixedWidth(52)
        self.width_box.setToolTip("Line width (px)")
        self.width_box.valueChanged.connect(self._width_changed)

        self.style_box = QtWidgets.QComboBox()
        self.style_box.addItems(_STYLE_NAMES)
        if style.style in _STYLE_NAMES:
            self.style_box.setCurrentIndex(_STYLE_NAMES.index(style.style))
        self.style_box.setToolTip("Line style")
        self.style_box.currentIndexChanged.connect(self._style_changed)

        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(2, 0, 2, 0)
        layout.addWidget(self.swatch)
        layout.addWidget(self.check, 1)
        layout.addWidget(self.width_box)
        layout.addWidget(self.style_box)

    @property
    def visible(self) -> bool:
        return self.check.isChecked()

    def line_style(self) -> LineStyle:
        return LineStyle(
            colour=self.colour.name(),
            width=float(self.width_box.value()),
            style=_STYLE_NAMES[self.style_box.currentIndex()],
        )

    def pen(self) -> Any:
        """
        The pen this series is drawn with: its colour, width and style.
        """

        return pg.mkPen(
            self.colour,
            width=self.width_box.value(),
            style=LINE_STYLES[self.style_box.currentIndex()][1],
        )

    def _restyled(self) -> None:
        self._on_style(self)
        self._on_change()

    def _toggled(self, _checked: bool) -> None:
        self._on_change()

    def _width_changed(self, _value: float) -> None:
        self._restyled()

    def _style_changed(self, _index: int) -> None:
        self._restyled()

    def _paint(self) -> None:
        self.swatch.setStyleSheet(
            f"background-color: {self.colour.name()}; border: 1px solid #555;"
        )

    def _pick(self) -> None:
        chosen = QtWidgets.QColorDialog.getColor(self.colour, self, "Series colour")
        if chosen.isValid():
            self.colour = chosen
            self._paint()
            self._restyled()


def _fmt(value: float, unit: str) -> str:
    """
    A value in its series' unit: nm to the picometre, raw as captured.
    """

    if unit == "nm":
        return f"{value:.3f} nm"
    return f"{value:,.1f}"


class PlotterWindow(QtWidgets.QMainWindow):
    """
    The viewer: key list on the left, plot on the right.
    """

    def __init__(self, capture: Capture, styles: StyleStore | None = None):
        super().__init__()
        self.capture = capture
        self.styles = styles
        self.fft = False
        # Bounds for metrics and spectra: the hold by default.
        self.bounds: tuple[float, float] = capture.hold or capture.span
        self.title = ""
        self.time_range: Any = None
        self.setWindowTitle(
            f"janus-motus: {capture.path.parent.name}/{capture.path.name}"
        )

        # --- plot -----------------------------------------------------------
        pg.setConfigOptions(antialias=False, foreground="k")
        self.plot = pg.PlotWidget()
        self.plot.setBackground("w")
        # Fixed units: auto SI prefixes turn "nm" into "nm (x0.001)".
        for side in ("left", "bottom"):
            self.plot.getAxis(side).enableAutoSIPrefix(False)
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setClipToView(True)
        self.plot.setDownsampling(auto=True, mode="peak")
        # Top right, on a panel.
        self.legend = self.plot.addLegend(
            offset=(-10, 10),
            labelTextColor="k",
            brush=pg.mkBrush(*PANEL_FILL),
            pen=pg.mkPen("#999999"),
        )

        # Metrics: a panel in the left column, under the series list, so
        # nothing covers the data. Selectable, so numbers can be copied out.
        self.metrics = QtWidgets.QLabel()
        self.metrics.setTextFormat(QtCore.Qt.TextFormat.RichText)
        self.metrics.setTextInteractionFlags(
            QtCore.Qt.TextInteractionFlag.TextSelectableByMouse
        )
        self.metrics.setAlignment(
            QtCore.Qt.AlignmentFlag.AlignTop | QtCore.Qt.AlignmentFlag.AlignLeft
        )
        self.metrics.setContentsMargins(6, 4, 6, 4)
        font = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont)
        self.metrics.setFont(font)
        self.metrics_text = ""
        metrics_scroll = QtWidgets.QScrollArea()
        metrics_scroll.setWidget(self.metrics)
        metrics_scroll.setWidgetResizable(True)
        self.metrics_panel = QtWidgets.QGroupBox("Metrics: recorded motion")
        panel_layout = QtWidgets.QVBoxLayout(self.metrics_panel)
        panel_layout.setContentsMargins(2, 2, 2, 2)
        panel_layout.addLayout(self._bounds_controls())
        panel_layout.addWidget(metrics_scroll)

        # --- key list -------------------------------------------------------
        shown = set(capture.default_visible())
        self.rows = [
            SeriesRow(
                s,
                self._initial_style(s, i),
                s.key in shown,
                self.redraw,
                self._remember,
            )
            for i, s in enumerate(capture.series)
        ]
        keys = QtWidgets.QWidget()
        keys_layout = QtWidgets.QVBoxLayout(keys)
        keys_layout.setContentsMargins(4, 4, 4, 4)
        groups = (("Physical (nm)", True), ("Raw, as captured", False))
        for title, derived in groups:
            members = [r for r in self.rows if r.series.derived == derived]
            if members:
                keys_layout.addWidget(QtWidgets.QLabel(f"<b>{title}</b>"))
                for row in members:
                    keys_layout.addWidget(row)
        keys_layout.addStretch(1)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(keys)
        scroll.setWidgetResizable(True)
        left = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        left.addWidget(scroll)
        left.addWidget(self.metrics_panel)
        left.setSizes([330, 400])
        left.setMinimumWidth(330)

        # --- controls -------------------------------------------------------
        self.fft_button = QtWidgets.QPushButton("FFT view")
        self.fft_button.setCheckable(True)
        self.fft_button.setToolTip("Spectrum of the time window currently on screen")
        self.fft_button.toggled.connect(self.set_fft)
        self.log_box = QtWidgets.QCheckBox("Log axes")
        self.log_box.setChecked(True)
        self.log_box.setToolTip("Logarithmic axes in the FFT view")
        self.log_box.toggled.connect(self._log_toggled)
        self.log_box.setEnabled(False)
        self.metrics_box = QtWidgets.QCheckBox("Metrics")
        self.metrics_box.setChecked(True)
        self.metrics_box.setToolTip("Statistics for the window on screen")
        self.metrics_box.toggled.connect(self._metrics_toggled)
        fit = QtWidgets.QPushButton("Fit view")
        fit.clicked.connect(lambda: self.plot.enableAutoRange())

        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(self.fft_button)
        controls.addWidget(self.log_box)
        controls.addWidget(self.metrics_box)
        controls.addWidget(fit)
        controls.addStretch(1)

        right = QtWidgets.QWidget()
        right_layout = QtWidgets.QVBoxLayout(right)
        right_layout.addLayout(controls)
        right_layout.addWidget(self.plot, 1)

        split = QtWidgets.QSplitter()
        split.addWidget(left)
        split.addWidget(right)
        split.setStretchFactor(1, 1)
        split.setSizes([380, 920])
        self.setCentralWidget(split)
        self.statusBar().showMessage(capture.note)

        self.redraw()

    # --- bounds -------------------------------------------------------------

    def _bounds_controls(self) -> QtWidgets.QLayout:
        """
        From/to fields, and buttons for the hold and for the current zoom.
        """

        first, last = self.capture.span
        self.from_box, self.to_box = (
            QtWidgets.QDoubleSpinBox(),
            QtWidgets.QDoubleSpinBox(),
        )
        for box, value in (
            (self.from_box, self.bounds[0]),
            (self.to_box, self.bounds[1]),
        ):
            box.setRange(first, last)
            box.setDecimals(3)
            box.setSingleStep(0.1)
            box.setSuffix(" s")
            box.setKeyboardTracking(False)  # act on Enter, not every keystroke
            box.setValue(value)
            box.valueChanged.connect(self._bounds_typed)

        hold = self.hold_button = QtWidgets.QPushButton("Hold")
        hold.setToolTip("Reset to the hold: the setpoint sitting still at the plateau")
        hold.setEnabled(self.capture.hold is not None)
        hold.clicked.connect(self._hold_clicked)
        view = self.view_button = QtWidgets.QPushButton("Use view")
        view.setToolTip("Take the bounds from the time window on screen")
        view.clicked.connect(self._view_clicked)

        layout = QtWidgets.QGridLayout()
        layout.addWidget(QtWidgets.QLabel("From"), 0, 0)
        layout.addWidget(self.from_box, 0, 1)
        layout.addWidget(hold, 0, 2)
        layout.addWidget(QtWidgets.QLabel("To"), 1, 0)
        layout.addWidget(self.to_box, 1, 1)
        layout.addWidget(view, 1, 2)

        return layout

    def set_bounds(self, lo: float, hi: float) -> None:
        """
        Move the bounds, keeping the fields and the numbers in step.
        """

        lo, hi = sorted((float(lo), float(hi)))
        first, last = self.capture.span
        lo, hi = max(lo, first), min(hi, last)
        if hi <= lo:
            return

        self.bounds = (lo, hi)
        # Both fields report changes, so silence them while they are set
        # here, or setting one would recompute against the other's old value.
        for widget, value in ((self.from_box, lo), (self.to_box, hi)):
            widget.blockSignals(True)
            widget.setValue(value)
            widget.blockSignals(False)

        if self.fft:
            self.redraw()  # the spectrum itself covers the bounds
        else:
            self.update_metrics()

    def _bounds_typed(self, _value: float) -> None:
        self.set_bounds(self.from_box.value(), self.to_box.value())

    def _hold_clicked(self) -> None:
        if self.capture.hold is not None:
            self.set_bounds(*self.capture.hold)

    def _view_clicked(self) -> None:
        if self.fft and self.time_range is not None:
            lo, hi = (float(v) for v in self.time_range[0])
        else:
            view: Any = self.plot.getViewBox().viewRange()
            lo, hi = float(view[0][0]), float(view[0][1])
        self.set_bounds(lo, hi)

    # --- line settings ------------------------------------------------------

    def _initial_style(self, series: Series, index: int) -> LineStyle:
        saved = self.styles.get(series.label) if self.styles is not None else None
        if saved is not None:
            return saved

        return LineStyle(PALETTE[index % len(PALETTE)], DEFAULT_WIDTH, "solid")

    def _remember(self, row: SeriesRow) -> None:
        if self.styles is not None:
            self.styles.put(row.series.label, row.line_style())

    # --- view switching -----------------------------------------------------

    def _log_toggled(self, _checked: bool) -> None:
        self.redraw()

    def _metrics_toggled(self, _checked: bool) -> None:
        self.update_metrics()

    def _title(self, text: str) -> None:
        self.title = text
        self.plot.setTitle(text)

    def visible_rows(self) -> list[SeriesRow]:
        return [r for r in self.rows if r.visible]

    def set_fft(self, on: bool) -> None:
        """
        Switch views, remembering the time view's zoom so returning restores
        it. The spectrum covers the metrics bounds.
        """

        view = self.plot.getViewBox()
        if on:
            self.time_range = view.viewRange()
        self.fft = on
        self.log_box.setEnabled(on)
        self.fft_button.setText("Back to time view" if on else "FFT view")
        self.redraw()
        if not on and self.time_range is not None:
            view.setRange(
                xRange=self.time_range[0], yRange=self.time_range[1], padding=0
            )
        else:
            self.plot.enableAutoRange()
        self.update_metrics()

    # --- drawing ------------------------------------------------------------

    def _units(self, rows: list[SeriesRow]) -> str:
        units = {r.series.unit for r in rows}
        if units == {"nm"}:
            return "nm"
        if units == {"raw"}:
            return "raw value"
        return "MIXED UNITS (nm and raw)"

    def redraw(self) -> None:
        self.plot.clear()
        self.legend.clear()
        rows = self.visible_rows()
        units = self._units(rows) if rows else ""

        log = self.fft and self.log_box.isChecked()
        self.plot.setLogMode(x=log, y=log)

        if self.fft:
            self._draw_fft(rows, units)
        else:
            self.plot.setLabel("bottom", "time", units="s")
            self.plot.setLabel("left", units)
            self._title("")
            for row in rows:
                s = row.series
                self.plot.plot(s.time, s.values, pen=row.pen(), name=s.label)

        if "MIXED" in units:
            self.statusBar().showMessage(
                "Warning: nm and raw series share one axis; their numbers are not "
                "comparable. " + self.capture.note
            )
        else:
            self.statusBar().showMessage(self.capture.note)

        self.update_metrics()

    def _spectrum(self, s: Series) -> tuple[Any, Any] | None:
        lo, hi = self.bounds
        m = (s.time >= lo) & (s.time <= hi)
        try:
            return amplitude_spectrum(s.time[m], s.values[m])
        except ValueError:
            return None

    def _draw_fft(self, rows: list[SeriesRow], units: str) -> None:
        lo, hi = self.bounds
        self.plot.setLabel("bottom", "frequency", units="Hz")
        self.plot.setLabel("left", f"amplitude ({units})" if units else "")
        self._title(f"Spectrum of t = {max(lo, 0.0):.3f} to {hi:.3f} s")
        for row in rows:
            spectrum = self._spectrum(row.series)
            if spectrum is not None:
                self.plot.plot(*spectrum, pen=row.pen(), name=row.series.label)

    # --- metrics ------------------------------------------------------------

    def update_metrics(self) -> None:
        """
        Recompute the metrics box for the window on screen.
        """

        rows = [r for r in self.visible_rows() if r.series.motion]
        if not self.metrics_box.isChecked():
            self.metrics_text = ""
            self.metrics_panel.hide()
            return

        self.metrics_panel.show()
        if not rows:
            self.metrics_text = ""
            self.metrics.setText(
                "<i>Tick a recorded-motion series (measured position,<br>"
                "following error or an encoder) to see its statistics</i>"
            )
            return

        lines = self._fft_metrics(rows) if self.fft else self._time_metrics(rows)
        self.metrics_text = "\n".join(lines)
        self.metrics.setText(
            "<pre style='margin:0'>"
            + "<br>".join(self._colour_header(line, rows) for line in lines)
            + "</pre>"
        )

    def _colour_header(self, line: str, rows: list[SeriesRow]) -> str:
        # Series headings get a swatch in the series' own colour.
        for row in rows:
            if line == row.series.label:
                return (
                    f"<span style='color:{row.colour.name()}'>&#9632;</span> "
                    f"<b>{html.escape(line)}</b>"
                )
        return html.escape(line)

    def _time_metrics(self, rows: list[SeriesRow]) -> list[str]:
        lo, hi = self.bounds
        lines: list[str] = []
        for row in rows:
            s = row.series
            values = s.values[(s.time >= lo) & (s.time <= hi)]
            stats = window_metrics(values)
            if stats is None:
                continue
            if not lines:
                start, end = max(lo, float(s.time[0])), min(hi, float(s.time[-1]))
                lines.append(f"Window: {start:.3f} to {end:.3f} s")
                lines.append(f"N: {stats.n:,}")
            lines.append("")
            lines.append(s.label)
            pairs = [
                ("Mean:", _fmt(stats.mean, s.unit)),
                ("Std Dev:", _fmt(stats.std, s.unit)),
            ]
            pairs += [
                (
                    f"{span:g}th Pct Range:",
                    f"{_fmt(width, s.unit)} (+/- {_fmt(width / 2, s.unit)})",
                )
                for span, width in stats.ranges.items()
            ]
            pairs.append(
                (
                    "Max Range:",
                    f"{_fmt(stats.max_range, s.unit)}"
                    f" (+/- {_fmt(stats.max_range / 2, s.unit)})",
                )
            )
            lines += [f"{label:<16}{value}" for label, value in pairs]

        return lines or ["No samples in this window"]

    def _fft_metrics(self, rows: list[SeriesRow]) -> list[str]:
        lo, hi = self.bounds
        lines = [f"Strongest line, {lo:.3f} to {hi:.3f} s"]
        for row in rows:
            spectrum = self._spectrum(row.series)
            peak = spectrum_peak(*spectrum) if spectrum is not None else None
            if peak is None:
                continue
            freq, amp = peak
            lines.append("")
            lines.append(row.series.label)
            lines.append(f"{freq:,.2f} Hz at {_fmt(amp, row.series.unit)}")

        return lines


def show(capture: Capture, styles: StyleStore | None = None) -> None:
    """
    Open the viewer and block until it is closed.
    """

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    window = PlotterWindow(capture, styles)
    window.resize(1300, 750)
    window.show()
    app.exec()
