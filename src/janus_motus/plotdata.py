"""
What an interactive plot can show from a capture, and in which units.

Kept free of Qt so it can be tested headless. Raw datasets are offered as
they were captured, labelled raw. Physical (nm) series are derived only when
the capture's own scale check agrees with the rig file: setpoint and encoder
are in different raw units, and the wrong scale turns good tracking into an
enormous apparent error, so a capture that does not fit the rig's scales
(e.g. one from an older FPGA image) is shown raw rather than mislabelled.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import h5py
import numpy as np
from numpy.typing import NDArray

from janus_motus.config import ExperimentConfig
from janus_motus.following import (
    PERCENTILE_RANGES,
    dataset_names,
    following_error,
    infer_capture_scale,
    load_capture_scales,
    percentile_range,
)

Array = NDArray[np.float64]

# Datasets that are not signals: the time base, and packed bit words that
# read as meaningless integers.
_NOT_SIGNALS = ("PCAP.TS_", "PCAP.BITS", "PCAP.GATE_DURATION")

# Fraction by which the observed counts-per-setpoint may differ from the rig
# file before nm series are withheld.
SCALE_TOLERANCE = 0.02


@dataclass(frozen=True)
class Series:
    """
    One plottable signal.
    """

    key: str  # stable identifier
    label: str  # legend text
    unit: str  # "nm", or "raw" for a value as captured
    time: Array  # seconds
    values: Array
    derived: bool = False
    motion: bool = False  # recorded stage motion, which metrics describe


@dataclass(frozen=True)
class Capture:
    """
    Everything plottable from one capture file, plus why nm may be missing.
    """

    path: Path
    series: list[Series]
    note: str  # one line for the status bar
    # The hold (setpoint constant at the plateau), in seconds: the default
    # bounds for metrics and spectra. None when the setpoint never held.
    hold: tuple[float, float] | None = None

    @property
    def span(self) -> tuple[float, float]:
        if not self.series:
            return (0.0, 0.0)
        t = self.series[0].time
        return (float(t[0]), float(t[-1]))

    def default_visible(self) -> list[str]:
        """
        What to show on opening: the nm comparison if there is one.
        """

        derived = [s.key for s in self.series if s.derived]
        if derived:
            return [k for k in derived if k in ("setpoint_nm", "measured_nm")]

        # Raw only: the generator and the first encoder, if they are here.
        pair = [
            s.key
            for s in self.series
            if s.label.startswith("PGEN") or s.label.startswith("INENC1.")
        ]
        if pair:
            return pair

        return [self.series[0].key] if self.series else []


def _label(name: str) -> str:
    return name.removesuffix(".Value")


def _time_base(f: Any, n: int, fallback_rate: float | None) -> Array:
    for name in dataset_names("PCAP.TS_START"):
        if name in f:
            ts = np.asarray(f[name], np.float64)[1:]
            if ts.size == n:
                return ts - ts[0]

    rate = fallback_rate or 1.0
    return np.arange(n, dtype=np.float64) / rate


def load_capture(
    h5_path: str | Path, config: ExperimentConfig | None = None, axis: str = ""
) -> Capture:
    """
    Read every signal in a capture, and the nm series where the scales fit.

    The first row is dropped throughout: PCAP's opening row carries the
    arming state, not a sample.
    """

    path = Path(h5_path)
    raw: dict[str, Array] = {}
    with h5py.File(path, "r") as handle:
        f: Any = handle  # h5py is untyped
        names = [str(k) for k in f]
        signals = [
            k
            for k in names
            if not k.startswith(_NOT_SIGNALS) and np.ndim(f[k]) == 1 and len(f[k]) > 1
        ]
        for k in signals:
            raw[k] = np.asarray(f[k], np.float64)[1:]

        n = min((v.size for v in raw.values()), default=0)
        rate = config.rig.sample_rate_hz if config is not None else None
        time = _time_base(f, n, rate)

    series = [
        Series(key=k, label=_label(k), unit="raw", time=time, values=v[:n])
        for k, v in sorted(raw.items())
    ]

    if config is None:
        command = next((v for k, v in raw.items() if k.startswith("PGEN")), None)
        derived: list[Series] = []
        note = "Raw data only: no rig config given"
    else:
        command = _find(raw, config.rig.command_source)
        derived, note = _derived(config, axis or config.axes[0], raw, time, n, path)

    hold = hold_window(time, command[:n]) if command is not None else None
    return Capture(path, [_mark_motion(s) for s in derived + series], note, hold)


# Recorded motion, as opposed to commands and controller internals: what the
# metrics describe. Derived series by key; raw ones by encoder block.
_MOTION_KEYS = ("measured_nm", "error_nm", "stage_nm")
_MOTION_RAW = ("INENC",)


def _mark_motion(series: Series) -> Series:
    motion = series.key in _MOTION_KEYS or (
        not series.derived and series.label.startswith(_MOTION_RAW)
    )
    return replace(series, motion=motion)


def hold_window(
    time: Array, command: Array, min_seconds: float = 0.5
) -> tuple[float, float] | None:
    """
    The hold: the longest span where the setpoint sits still away from where
    it started (the plateau of a move out and back). Falls back to the
    longest still span of any kind, and None if it never sat still.
    """

    if command.size < 2:
        return None

    still = np.diff(command) == 0
    edges = np.diff(np.concatenate([[0], still.astype(np.int8), [0]]))
    starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    spans = [
        (int(a), int(b))  # samples a .. b inclusive are equal
        for a, b in zip(starts, ends, strict=True)
        if time[b] - time[a] >= min_seconds
    ]
    if not spans:
        return None

    away = [sp for sp in spans if command[sp[0]] != command[0]]
    a, b = max(away or spans, key=lambda sp: time[sp[1]] - time[sp[0]])

    return float(time[a]), float(time[b])


def _find(raw: dict[str, Array], field: str) -> Array | None:
    for name in dataset_names(field):
        if name in raw:
            return raw[name]
    return None


def _derived(
    config: ExperimentConfig,
    axis: str,
    raw: dict[str, Array],
    time: Array,
    n: int,
    path: Path,
) -> tuple[list[Series], str]:
    rig = config.rig
    command = _find(raw, rig.command_source)
    encoder = _find(raw, rig.axis(axis).encoder)
    if command is None or encoder is None or rig.pid is None:
        return [], "Raw data only: no setpoint/encoder pair for this rig"

    command, encoder = command[:n], encoder[:n]
    # A drive capture records its encoder at count x SCALE: recorded by janus,
    # or for older captures (scaled by hand) inferred from the data.
    recorded = load_capture_scales(str(path)).get(rig.axis(axis).encoder)
    if recorded is None and not path.stem.endswith("_injection"):
        recorded = infer_capture_scale(
            command, encoder, rig.setpoint_counts(), rig.encoder_capture_scale()
        )
    scale = recorded if recorded is not None else 1.0

    if path.stem.endswith("_injection"):
        # The injection is added to encoder counts, so both are counts.
        nm = rig.nm_per_count
        return [
            Series(
                "injected_nm",
                "injected (nm)",
                "nm",
                time,
                (command - command[0]) * nm,
                derived=True,
            ),
            Series(
                "stage_nm",
                "stage (nm)",
                "nm",
                time,
                (encoder - encoder[0]) * nm,
                derived=True,
            ),
        ], "Injection capture: injected offset and stage response in nm"

    error = following_error(
        command,
        encoder,
        rig.sample_rate_hz,
        axis,
        nm_per_setpoint=rig.pid.nm_per_setpoint,
        nm_per_count=rig.nm_per_count / scale,
    )
    expected = rig.setpoint_counts() * scale
    observed = error.observed_counts_per_setpoint
    if observed is None:
        return (
            [],
            "Raw data only: the setpoint never moved, so the scales cannot be checked",
        )

    if abs(observed / expected - 1.0) > SCALE_TOLERANCE:
        return [], (
            f"Raw data only: this capture moved {observed:.4f} encoder counts per "
            f"setpoint unit but the rig file implies {expected:.4f}, so its nm "
            "would be wrong (an older image or different encoder scaling?)"
        )

    return (
        [
            Series(
                "setpoint_nm", "setpoint (nm)", "nm", time, error.setpoint, derived=True
            ),
            Series(
                "measured_nm", "measured (nm)", "nm", time, error.position, derived=True
            ),
            Series(
                "error_nm",
                "following error (nm)",
                "nm",
                time,
                error.error,
                derived=True,
            ),
        ],
        f"Scales check out ({observed:.4f} counts per setpoint unit): "
        "nm series available",
    )


def amplitude_spectrum(time: Array, values: Array) -> tuple[Array, Array]:
    """
    Single-sided amplitude spectrum, in the series' own units.

    Mean removed and Hann-windowed, then scaled so a sine of amplitude A
    reads A at its frequency, so peaks can be read off as physical sizes.
    """

    if values.size < 4:
        raise ValueError("Too few samples for a spectrum")

    dt = float(np.median(np.diff(time)))
    if dt <= 0.0:
        raise ValueError("Time base is not increasing")

    window = np.hanning(values.size)
    spectrum = np.fft.rfft((values - values.mean()) * window)
    amplitude = 2.0 * np.abs(spectrum) / float(window.sum())
    freq = np.fft.rfftfreq(values.size, dt)

    return (
        np.asarray(freq[1:], np.float64),
        np.asarray(amplitude[1:], np.float64),
    )


# ---------------------------------------------------------------------------
# Window metrics, shown on the plot for whatever window is on screen.


@dataclass(frozen=True)
class WindowMetrics:
    """
    The deltabot window statistics for one series over one window.
    """

    n: int
    mean: float
    std: float
    ranges: dict[float, float]  # percentile span -> width
    max_range: float


def window_metrics(values: Array) -> WindowMetrics | None:
    """
    Distribution of a series' values, or None when too few to describe.

    Percentile ranges follow deltabot: an R range runs from the minimum to
    the Rth percentile, so the 80th is p0 to p80.
    """

    if values.size < 2:
        return None

    return WindowMetrics(
        n=int(values.size),
        mean=float(np.mean(values)),
        std=float(np.std(values)),
        ranges={span: percentile_range(values, span) for span in PERCENTILE_RANGES},
        max_range=float(np.max(values) - np.min(values)),
    )


def spectrum_peak(freq: Array, amp: Array) -> tuple[float, float] | None:
    """
    The strongest spectral line: (frequency, amplitude).
    """

    if amp.size == 0:
        return None

    i = int(np.argmax(amp))
    return float(freq[i]), float(amp[i])


# ---------------------------------------------------------------------------
# Remembered line settings.


@dataclass(frozen=True)
class LineStyle:
    colour: str  # "#rrggbb"
    width: float
    style: str  # a name from the viewer's style menu


class StyleStore:
    """
    Line settings remembered between sessions, keyed by series label.

    Keyed by label rather than by capture, so a series keeps its look across
    every capture that has it. Saved on every change and written atomically,
    so closing the viewer any way at all loses nothing. An unreadable file is
    set aside rather than allowed to stop the viewer opening.
    """

    def __init__(self, path: Path):
        self.path = path
        self._styles: dict[str, LineStyle] = {}
        try:
            raw: dict[str, Any] = json.loads(path.read_text())
            for label, entry in raw.items():
                self._styles[str(label)] = LineStyle(
                    colour=str(entry["colour"]),
                    width=float(entry["width"]),
                    style=str(entry["style"]),
                )
        except FileNotFoundError:
            pass
        except (ValueError, KeyError, TypeError, AttributeError):
            path.replace(path.with_suffix(".unreadable.json"))

    def get(self, label: str) -> LineStyle | None:
        return self._styles.get(label)

    def put(self, label: str, style: LineStyle) -> None:
        self._styles[label] = style
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(
            json.dumps(
                {
                    k: {"colour": v.colour, "width": v.width, "style": v.style}
                    for k, v in sorted(self._styles.items())
                },
                indent=2,
            )
        )
        tmp.replace(self.path)
