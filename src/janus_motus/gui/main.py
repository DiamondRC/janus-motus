# pyright: reportUnknownMemberType=false, reportUnknownVariableType=false
# pyright: reportUnknownArgumentType=false, reportMissingModuleSource=false
# pyright: reportUntypedBaseClass=false, reportUntypedFunctionDecorator=false
"""The janus_motus desktop application.

A thin PySide6 + pyqtgraph front over the tested core: load a config, adjust the
amplitude, see the excitation and its safety headroom live before arming, save
the record, run a recon (async via qasync), and review a completed run's FRF.
All computation is delegated to the core modules; this module is only widgets.
"""

from __future__ import annotations

import dataclasses

import numpy as np
import pyqtgraph as pg
from PySide6 import QtWidgets
from PySide6.QtCore import Qt
from qasync import QEventLoop, asyncSlot

from janus_motus.config import ExperimentConfig
from janus_motus.experiment import analyse_capture, run_recon
from janus_motus.preview import BuiltExcitation, build_chirp, build_multisine


def _with_fraction(config: ExperimentConfig, fraction: float) -> ExperimentConfig:
    """A copy of the config with both excitations' amplitude fraction set."""

    return dataclasses.replace(
        config,
        chirp=dataclasses.replace(config.chirp, amplitude_fraction=fraction),
        multisine=dataclasses.replace(config.multisine, amplitude_fraction=fraction),
    )


class MainWindow(QtWidgets.QWidget):
    """Config controls, a live excitation preview, and run/review actions."""

    def __init__(self, config: ExperimentConfig):
        super().__init__()
        self._config = config
        self.setWindowTitle("janus-motus")

        self.axis = QtWidgets.QComboBox()
        self.axis.addItems(list(config.axes))
        self.kind = QtWidgets.QComboBox()
        self.kind.addItems(["chirp", "multisine"])
        self.fraction = QtWidgets.QDoubleSpinBox()
        self.fraction.setRange(0.0, 1.0)
        self.fraction.setSingleStep(0.01)
        self.fraction.setValue(config.multisine.amplitude_fraction)
        self.status = QtWidgets.QLabel("Loaded.")

        self.time_plot = pg.PlotWidget(title="command (counts) vs time")
        self.spectrum_plot = pg.PlotWidget(title="line spectrum")
        self.spectrum_plot.setLogMode(x=True, y=False)

        save = QtWidgets.QPushButton("Save preview record")
        run = QtWidgets.QPushButton("Run recon (drives the stage)")
        save.clicked.connect(self._save_record)
        run.clicked.connect(self._run_recon)
        self.axis.currentIndexChanged.connect(self._refresh)
        self.kind.currentIndexChanged.connect(self._refresh)
        self.fraction.valueChanged.connect(self._refresh)

        form = QtWidgets.QFormLayout()
        form.addRow("Axis", self.axis)
        form.addRow("Excitation", self.kind)
        form.addRow("Amplitude fraction", self.fraction)

        buttons = QtWidgets.QHBoxLayout()
        buttons.addWidget(save)
        buttons.addWidget(run)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(form)
        layout.addWidget(self.time_plot)
        layout.addWidget(self.spectrum_plot)
        layout.addLayout(buttons)
        layout.addWidget(self.status)

        self._refresh()

    def _built(self) -> BuiltExcitation:
        config = _with_fraction(self._config, self.fraction.value())
        axis = self.axis.currentText()
        if self.kind.currentText() == "chirp":
            return build_chirp(config, axis)

        return build_multisine(config, axis)

    def _refresh(self) -> None:
        try:
            built = self._built()
        except ValueError as exc:  # envelope guard, bad params
            self.status.setText(f"Cannot build: {exc}")
            return

        w = built.waveform
        t = np.arange(len(w.samples)) / built.sample_rate
        self.time_plot.clear()
        self.time_plot.plot(t, w.samples, pen="c")
        dashed = pg.mkPen("r", style=Qt.PenStyle.DashLine)
        self.time_plot.addLine(y=w.envelope, pen=dashed)
        self.time_plot.addLine(y=-w.envelope, pen=dashed)

        self.spectrum_plot.clear()
        spectrum = np.abs(np.fft.rfft(w.samples))
        freqs = np.fft.rfftfreq(len(w.samples), 1.0 / built.sample_rate)
        self.spectrum_plot.plot(freqs[1:], spectrum[1:], pen=(80, 80, 200))
        if built.freqs.size:
            bins = np.round(built.freqs * len(w.samples) / built.sample_rate).astype(
                int
            )
            self.spectrum_plot.plot(
                freqs[bins], spectrum[bins], pen=None, symbol="o", symbolSize=5
            )
        self.status.setText(
            f"peak {w.peak:.0f}/{w.envelope:.0f} counts "
            f"({100 * w.headroom_fraction:.0f}% envelope), "
            f"crest {w.crest_factor:.2f}"
        )

    def _save_record(self) -> None:
        from janus_motus.preview import write_preview

        written = write_preview(_with_fraction(self._config, self.fraction.value()))
        self.status.setText(
            f"Saved {len(written)} files to {self._config.record_dir()}"
        )

    @asyncSlot()
    async def _run_recon(self) -> None:
        confirm = QtWidgets.QMessageBox.question(
            self,
            "Drive the stage?",
            "This routes PGEN into the DAC and moves the stage. Continue?",
        )
        if confirm != QtWidgets.QMessageBox.StandardButton.Yes:
            return

        self.status.setText("Running recon...")
        config = _with_fraction(self._config, self.fraction.value())
        try:
            written = await run_recon(config)
        except Exception as exc:  # noqa: BLE001  (surface any failure to the user)
            self.status.setText(f"Recon failed: {exc}")
            return

        self.status.setText(f"Recon complete: {len(written)} files written")

    def show_frf(self, axis: str, kind: str, h5_path: str) -> None:
        """Plot a completed capture's FRF gain (review a finished run)."""

        response = analyse_capture(self._config, axis, kind, h5_path)
        self.spectrum_plot.clear()
        self.spectrum_plot.plot(response.freqs, response.gain, pen="y")
        self.status.setText(
            f"FRF {axis} {kind}: {len(response.resonances)} resonance(s), "
            f"mean coherence {float(response.coherence.mean()):.3f}"
        )


def build_window(config: ExperimentConfig) -> MainWindow:
    """Construct the main window (no event loop) - the unit-test entry point."""

    return MainWindow(config)


def launch(config_path: str) -> None:
    """Run the desktop app for the given experiment config."""

    import asyncio

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    loop = QEventLoop(app)
    asyncio.set_event_loop(loop)
    window = build_window(ExperimentConfig.from_json(config_path))
    window.resize(900, 700)
    window.show()
    with loop:
        loop.run_forever()
