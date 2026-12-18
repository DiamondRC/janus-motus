"""
Live view of CK3M elements: a table of current values, and a rolling plot
of the ones ticked. Reads only, over one gpascii session kept open; a lost
session is reopened.
"""

# pyright: reportUnknownMemberType=false, reportUnknownVariableType=false
# pyright: reportUnknownArgumentType=false, reportMissingModuleSource=false
# pyright: reportUntypedBaseClass=false, reportAttributeAccessIssue=false

from __future__ import annotations

import asyncio
import contextlib
import time
from collections import deque
from collections.abc import Sequence

import pyqtgraph as pg
from PySide6 import QtCore, QtWidgets
from qasync import QEventLoop

from janus_motus.ck3m import Ck3mError, Ck3mSession, Ck3mSpec, Ck3mValue
from janus_motus.gui.plotter import DEFAULT_WIDTH, PALETTE

# Points kept per element: a minute at 5 Hz is 300, so this is ten.
HISTORY = 3000
RETRY_S = 2.0
ALL = "(all)"


def _unique(names: Sequence[str]) -> list[str]:
    return list(dict.fromkeys(names))


class Ck3mWindow(QtWidgets.QMainWindow):
    """
    Table of elements with a plot tick box each, and the plot beneath.
    """

    def __init__(self, spec: Ck3mSpec, names: Sequence[str]):
        super().__init__()
        self._spec = spec
        self._fixed = _unique(names)
        self._history: dict[str, deque[tuple[float, float]]] = {}
        self._start = time.monotonic()
        # Per element: its plot tick box and value cell.
        self._rows: dict[
            str, tuple[QtWidgets.QTableWidgetItem, QtWidgets.QTableWidgetItem]
        ] = {}
        self.setWindowTitle(f"CK3M: {spec.name} ({spec.host}:{spec.port})")

        self.group = QtWidgets.QComboBox()
        if self._fixed:
            self.group.addItem("(command line)")
        else:
            self.group.addItems([ALL, *spec.watch])
        self.group.currentIndexChanged.connect(self._group_changed)
        self.hz = QtWidgets.QDoubleSpinBox()
        self.hz.setRange(0.1, 50.0)
        self.hz.setValue(spec.poll_hz)
        self.hz.setSuffix(" Hz")
        self.pause = QtWidgets.QPushButton("Pause")
        self.pause.setCheckable(True)
        clear = QtWidgets.QPushButton("Clear plot")
        clear.clicked.connect(self._clear)

        bar = QtWidgets.QHBoxLayout()
        bar.addWidget(QtWidgets.QLabel("Group"))
        bar.addWidget(self.group, 1)
        bar.addWidget(QtWidgets.QLabel("Poll"))
        bar.addWidget(self.hz)
        bar.addWidget(self.pause)
        bar.addWidget(clear)

        self.table = QtWidgets.QTableWidget(0, 3)
        self.table.setHorizontalHeaderLabels(["Plot", "Element", "Value"])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(
            QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers
        )

        self.plot = pg.PlotWidget()
        self.plot.setLabel("bottom", "time", units="s")
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.addLegend()

        split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        split.addWidget(self.table)
        split.addWidget(self.plot)

        self.status = QtWidgets.QLabel("Connecting...")
        body = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(body)
        layout.addLayout(bar)
        layout.addWidget(split, 1)
        layout.addWidget(self.status)
        self.setCentralWidget(body)

        self._group_changed()

    def names(self) -> list[str]:
        if self._fixed:
            return self._fixed
        group = self.group.currentText()
        if group == ALL:
            return _unique([n for g in self._spec.watch.values() for n in g])

        return list(self._spec.watch.get(group, ()))

    def _group_changed(self, _index: int = 0) -> None:
        names = self.names()
        checkable = QtCore.Qt.ItemFlag.ItemIsUserCheckable
        self._rows = {}
        self.table.setRowCount(len(names))
        for row, name in enumerate(names):
            tick = QtWidgets.QTableWidgetItem()
            tick.setFlags(checkable | QtCore.Qt.ItemFlag.ItemIsEnabled)
            tick.setCheckState(QtCore.Qt.CheckState.Unchecked)
            value = QtWidgets.QTableWidgetItem("")
            self.table.setItem(row, 0, tick)
            self.table.setItem(row, 1, QtWidgets.QTableWidgetItem(name))
            self.table.setItem(row, 2, value)
            self._rows[name] = (tick, value)
        self.table.resizeColumnsToContents()

    def _clear(self) -> None:
        self._history.clear()
        self._start = time.monotonic()
        self._redraw()

    def value_text(self, name: str) -> str:
        return self._rows[name][1].text()

    def set_ticked(self, name: str, on: bool = True) -> None:
        state = QtCore.Qt.CheckState
        self._rows[name][0].setCheckState(state.Checked if on else state.Unchecked)

    def history(self, name: str) -> list[tuple[float, float]]:
        return list(self._history.get(name, ()))

    def ticked(self) -> list[str]:
        checked = QtCore.Qt.CheckState.Checked
        return [
            n for n, (tick, _) in self._rows.items() if tick.checkState() == checked
        ]

    def show_values(self, values: Sequence[Ck3mValue], elapsed_s: float) -> None:
        """
        Update the table and history from one poll.
        """

        now = time.monotonic() - self._start
        for v in values:
            if v.name in self._rows:
                self._rows[v.name][1].setText(f"! {v.error}" if v.error else v.text)
            number = v.number
            if number is not None:
                self._history.setdefault(v.name, deque(maxlen=HISTORY)).append(
                    (now, number)
                )
        self._redraw()
        self.status.setText(
            f"{len(values)} read in {1000 * elapsed_s:.0f} ms, "
            f"{time.strftime('%H:%M:%S')}"
        )

    def _redraw(self) -> None:
        self.plot.clear()
        for i, name in enumerate(self.ticked()):
            points = self._history.get(name)
            if not points:
                continue
            t, y = zip(*points, strict=True)
            pen = pg.mkPen(PALETTE[i % len(PALETTE)], width=DEFAULT_WIDTH)
            self.plot.plot(list(t), list(y), pen=pen, name=name)

    async def poll(self) -> None:
        """
        Read the current names at the chosen rate, reconnecting on a
        failure, until cancelled.
        """

        while True:
            try:
                async with Ck3mSession.for_spec(self._spec) as session:
                    while True:
                        if not self.pause.isChecked():
                            began = time.monotonic()
                            values = await session.read(self.names())
                            self.show_values(values, time.monotonic() - began)
                        await asyncio.sleep(1.0 / self.hz.value())
            except Ck3mError as exc:
                self.status.setText(f"CK3M: {exc} (retrying in {RETRY_S:g} s)")
                await asyncio.sleep(RETRY_S)

    async def run(self, app: QtWidgets.QApplication) -> None:
        """
        Poll until the last window closes, then close the session.
        """

        closed = asyncio.Event()
        app.lastWindowClosed.connect(closed.set)
        task = asyncio.ensure_future(self.poll())
        await closed.wait()
        task.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await task


def launch(spec: Ck3mSpec, names: Sequence[str]) -> None:
    """
    Run the live view: the given names, or the config's [watch] groups.
    """

    app = QtWidgets.QApplication.instance()
    if not isinstance(app, QtWidgets.QApplication):
        app = QtWidgets.QApplication([])
    loop = QEventLoop(app)
    asyncio.set_event_loop(loop)
    window = Ck3mWindow(spec, names)
    window.resize(900, 750)
    window.show()
    with loop:
        loop.run_until_complete(window.run(app))
