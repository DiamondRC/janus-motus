"""
Following-error analysis for closed-loop drive runs.

The error is the commanded setpoint minus the measured position, sampled over
the whole trajectory. The two arrive in DIFFERENT raw units -- PID setpoint
units and encoder counts -- so each is converted to nanometres with its own
scale before they are compared, and everything here is in nanometres.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from typing import Any

import h5py
import numpy as np
from numpy.typing import NDArray

Array = NDArray[np.float64]

# A block name's trailing instance number, e.g. the "1" of PID1.
_INSTANCE = re.compile(r"^([A-Z_]+?)(\d+)(\..+)$")

# Percentile ranges quoted alongside the max range. Defined as deltabot
# defines them, so numbers compare with the rig's benchmarks: an R range runs
# from the minimum to the Rth percentile (p0 to pR), so 80 is p0 to p80.
PERCENTILE_RANGES = (80.0, 90.0, 95.0)


def dataset_names(field: str) -> tuple[str, ...]:
    """
    The capture dataset names a PandA field could land under, best first.

    PCAP drops the instance number from a block that has only one instance,
    so PID1's output is written as "PID.REAL_OUTPUT.Value" while INENC1's
    stays "INENC1.VAL.Value" because INENC has four. Which applies depends on
    the FPGA image, so both spellings are tried rather than guessed at.
    """

    names = [f"{field}.Value"]
    match = _INSTANCE.match(field)
    if match:
        block, _, rest = match.groups()
        names.append(f"{block}{rest}.Value")

    return tuple(names)


def resolve_dataset(group: Any, field: str) -> str:
    """
    Pick the dataset a field was captured to, or say what the file holds.
    """

    for name in dataset_names(field):
        if name in group:
            return name

    held = sorted(str(name) for name in group)

    raise KeyError(
        f"No dataset for {field}; tried {list(dataset_names(field))}, file holds {held}"
    )


@dataclass(frozen=True)
class FollowingError:
    """
    One axis's tracking performance over a trajectory.
    """

    axis: str
    setpoint: Array  # nm
    position: Array  # nm
    error: Array  # nm, setpoint - position
    sample_rate: float
    spans: dict[str, float]  # percentile span label -> nm
    output: Array | None = None  # the loop's commanded output, raw
    # Encoder counts the stage actually moved per setpoint unit, fitted from
    # the raw capture, and how cleanly: the check on the configured scales.
    observed_counts_per_setpoint: float | None = None
    scale_fit: float | None = None

    @property
    def rms(self) -> float:
        return float(np.sqrt(np.mean(self.error**2)))

    @property
    def peak(self) -> float:
        return float(np.max(np.abs(self.error)))

    @property
    def mean(self) -> float:
        return float(np.mean(self.error))

    @property
    def std(self) -> float:
        return float(np.std(self.error))

    @property
    def peak_to_peak(self) -> float:
        return float(np.max(self.error) - np.min(self.error))

    @property
    def duration(self) -> float:
        return len(self.error) / self.sample_rate

    def settled_rms(self, settle: float = 0.1) -> float:
        """
        RMS error ignoring the first and last 'settle' fraction of the run.

        The ramps dominate the raw RMS, so the plateau is quoted separately as
        the number that describes how well the loop holds position.
        """

        margin = int(settle * len(self.error))
        core = self.error[margin : len(self.error) - margin]

        return float(np.sqrt(np.mean(core**2))) if core.size else float("nan")

    def saturated_fraction(self, limit: float) -> float:
        """
        Fraction of the run the loop spent pinned at its output cap.

        A high value means the reported following error measures saturation,
        not tracking: the loop asked for more than MAX_OUTPUT_I allows.
        """

        if self.output is None or limit <= 0.0 or self.output.size == 0:
            return float("nan")

        return float(np.mean(np.abs(self.output) >= limit))

    def window(self, start: float, end: float) -> tuple[int, int]:
        """
        Sample indices spanning a time window, clipped to the capture.
        """

        n = len(self.error)
        lo = max(0, int(round(start * self.sample_rate)))
        hi = min(n, int(round(end * self.sample_rate)))
        if hi <= lo:
            raise ValueError(
                f"Window {start:g}..{end:g} s selects no samples of a "
                f"{n / self.sample_rate:.3f} s capture"
            )

        return lo, hi

    def window_stats(
        self, start: float | None = None, end: float | None = None
    ) -> WindowStats:
        """
        Following-error distribution over a window, in nanometres.

        Defaults to the settled middle 80% of the run, since the ramps are
        not where tracking is judged.
        """

        duration = len(self.error) / self.sample_rate
        if start is None and end is None:
            start, end = 0.1 * duration, 0.9 * duration
        else:
            start = 0.0 if start is None else start
            end = duration if end is None else end

        lo, hi = self.window(start, end)
        values = self.error[lo:hi]

        return WindowStats(
            n=int(values.size),
            start=lo / self.sample_rate,
            end=hi / self.sample_rate,
            mean=float(np.mean(values)),
            std=float(np.std(values)),
            ranges={span: percentile_range(values, span) for span in PERCENTILE_RANGES},
            max_range=float(np.max(values) - np.min(values)),
        )

    def summary_nm(self) -> dict[str, float]:
        """
        The headline metrics converted to nanometres.
        """

        metrics = {
            "rms": self.rms,
            "settled_rms": self.settled_rms(),
            "peak": self.peak,
            "mean": self.mean,
            "std": self.std,
            "peak_to_peak": self.peak_to_peak,
            **self.spans,
        }

        return metrics


def percentile_range(values: Array, span: float) -> float:
    """
    Distance from the minimum to the 'span'th percentile, as deltabot has it.

    deltabot's GUI passes ranges [0, 80], [0, 90], [0, 95] to its window
    stats, so its "80th Percentile Range" is p80 - p0: one-sided, anchored at
    the minimum, not a central band. Matched exactly so a janus run reads the
    same as the benchmarks it is compared with.
    """

    lo, hi = np.percentile(values, [0.0, span])

    return float(hi - lo)


def percentile_spans(error: Array) -> dict[str, float]:
    """
    Width of each quoted percentile range, in the units of 'error'.
    """

    return {
        f"p{span:g}_range": percentile_range(error, span) for span in PERCENTILE_RANGES
    }


@dataclass(frozen=True)
class WindowStats:
    """
    Distribution of a signal over one time window, in nanometres.

    Mirrors the stats the deltabot GUI reports for a dragged-out window, so a
    janus run can be read against the rig's existing benchmarks.
    """

    n: int
    start: float
    end: float
    mean: float
    std: float
    ranges: dict[float, float]  # percentile span -> width
    max_range: float

    @property
    def elapsed(self) -> float:
        return self.end - self.start

    def lines(self) -> list[str]:
        """
        The block as the deltabot GUI prints it.
        """

        out = [
            f"N: {self.n}",
            f"Recorded Time Elapsed: {self.elapsed:.1f} seconds.",
            f"Window: {self.start:.1f} to {self.end:.1f}",
            f"Mean: {self.mean:.3f} nm",
            f"Std Dev: {self.std:.3f} nm",
        ]
        for span, width in self.ranges.items():
            out.append(
                f"{span:g}th Percentile Range: {width:.3f} nm "
                f"(+/- {width / 2.0:.3f} nm)"
            )
        out.append(
            f"Max Range: {self.max_range:.3f} nm (+/- {self.max_range / 2.0:.3f} nm)"
        )

        return out


def following_error(
    setpoint: Array,
    position: Array,
    sample_rate: float,
    axis: str,
    output: Array | None = None,
    nm_per_setpoint: float = 1.0,
    nm_per_count: float = 1.0,
) -> FollowingError:
    """
    Compare a commanded trajectory against the measured position.

    'setpoint' is in raw PID setpoint units and 'position' in raw encoder
    counts; each is scaled to nanometres before the subtraction.
    """

    # PCAP can emit a partial final sample, so compare over the common length
    # rather than trusting the two datasets to match exactly.
    n = min(len(setpoint), len(position))
    if n == 0:
        raise ValueError(f"Axis {axis!r} capture holds no samples")

    raw_sp = np.asarray(setpoint[:n], np.float64)
    raw_pv = np.asarray(position[:n], np.float64)
    ratio, fit = scale_ratio(raw_sp, raw_pv)
    sp = raw_sp * nm_per_setpoint
    pv = raw_pv * nm_per_count
    error = sp - pv

    return FollowingError(
        axis=axis,
        setpoint=sp,
        position=pv,
        error=error,
        sample_rate=sample_rate,
        spans=percentile_spans(error),
        output=None if output is None else np.asarray(output[:n], np.float64),
        observed_counts_per_setpoint=ratio,
        scale_fit=fit,
    )


def scale_ratio(setpoint: Array, position: Array) -> tuple[float | None, float | None]:
    """
    Encoder counts moved per setpoint unit, and the correlation behind it.

    Only meaningful when the stage tracked; when the setpoint never moved
    there is nothing to fit, and both are None.
    """

    ds = setpoint - setpoint.mean()
    spread = float(np.sum(ds**2))
    if spread == 0.0:
        return None, None

    dp = position - position.mean()
    ratio = float(np.sum(ds * dp)) / spread
    norm = float(np.sqrt(spread * float(np.sum(dp**2))))
    fit = float(np.sum(ds * dp)) / norm if norm > 0.0 else None

    return ratio, fit


def load_drive_capture(
    path: str,
    command_field: str,
    encoder_field: str,
    time_field: str,
    output_field: str | None = None,
) -> tuple[Array, Array, Array | None, float]:
    """
    Read (setpoint, position, loop output, sample rate) from a drive capture.

    Fields are named as the rig names them (PID1.REAL_OUTPUT); the dataset
    each landed in is resolved from the file. The first sample is dropped:
    PCAP's opening row carries the arming state, not a trajectory point.
    """

    with h5py.File(path, "r") as f:
        setpoint = np.asarray(f[resolve_dataset(f, command_field)], np.float64)[1:]
        position = np.asarray(f[resolve_dataset(f, encoder_field)], np.float64)[1:]
        ts = _optional(f, time_field)

        # The loop output is a diagnostic, so a capture taken without it
        # still analyses rather than failing.
        output = None if output_field is None else _optional(f, output_field)

    if ts is not None and ts.size > 1:
        sample_rate = 1.0 / float(np.median(np.diff(ts)))
    else:
        sample_rate = float("nan")

    return setpoint, position, output, sample_rate


def _optional(group: Any, field: str) -> Array | None:
    """
    Read a field that a capture may or may not carry.
    """

    for name in dataset_names(field):
        if name in group:
            return np.asarray(group[name], np.float64)[1:]

    return None


# ---------------------------------------------------------------------------
# Feedback-link health
#
# PCAP packs bit signals into 32-bit words whose layout depends on the FPGA
# image. The names for each captured word are read from the board at capture
# time and stamped onto the HDF5 as attributes, so a file can always be
# decoded by name, whatever image it came from.

_BIT_NAMES_ATTR = re.compile(r"^pcap_bits(\d)_names$")


def stamp_bit_names(path: str, words: dict[int, list[str]]) -> None:
    """
    Record which signal each bit of each captured PCAP word carries.
    """

    with h5py.File(path, "a") as f:
        for word, names in words.items():
            f.attrs[f"pcap_bits{word}_names"] = json.dumps(names)


_CAPTURE_SCALES_ATTR = "janus_capture_scales"
_SCALES_BEFORE_ATTR = "janus_capture_scales_before"


def stamp_capture_scales(
    path: str, scales: dict[str, float], before: dict[str, float] | None = None
) -> None:
    """
    Record the SCALE each field was captured with.

    PandA applies a field's SCALE as it writes the capture, so the file's
    numbers depend on board state at the time. Recorded here, a file can be
    read correctly long after the board has been set back.
    """

    with h5py.File(path, "a") as f:
        f.attrs[_CAPTURE_SCALES_ATTR] = json.dumps(scales)
        if before is not None:
            f.attrs[_SCALES_BEFORE_ATTR] = json.dumps(before)


def load_capture_scales(path: str) -> dict[str, float]:
    """
    The SCALE each field was captured with, where the capture recorded it.

    Empty for captures that predate this; their fields were raw (SCALE 1)
    when janus took them.
    """

    return _scales(path, _CAPTURE_SCALES_ATTR)


def load_scales_before(path: str) -> dict[str, float]:
    """
    The SCALE each field had on the board before the run changed it.
    """

    return _scales(path, _SCALES_BEFORE_ATTR)


def _scales(path: str, attr: str) -> dict[str, float]:
    with h5py.File(path, "r") as f:
        attrs: dict[str, Any] = {str(k): v for k, v in f.attrs.items()}  # type: ignore[misc]

    raw = attrs.get(attr)
    if raw is None:
        return {}

    parsed: dict[str, Any] = json.loads(str(raw))
    return {str(k): float(v) for k, v in parsed.items()}


_LQR_SHADOW_ATTR = "janus_lqr_shadow"


def stamp_lqr_shadow(path: str, record: str) -> None:
    """
    Record what an LQR shadow run held, and how GEN moved.
    """

    with h5py.File(path, "a") as f:
        f.attrs[_LQR_SHADOW_ATTR] = record


def load_lqr_shadow(path: str) -> dict[str, Any] | None:
    with h5py.File(path, "r") as f:
        attrs: dict[str, Any] = {str(k): v for k, v in f.attrs.items()}  # type: ignore[misc]

    raw = attrs.get(_LQR_SHADOW_ATTR)
    if raw is None:
        return None

    parsed: dict[str, Any] = json.loads(str(raw))
    return parsed


def load_bits(path: str) -> dict[str, Array]:
    """
    Every named bit captured in a file, as 0/1 arrays.

    Empty for a capture that recorded no bit words, e.g. one taken before
    link monitoring existed. The arming row is dropped to line up with the
    other datasets.
    """

    bits: dict[str, Array] = {}
    with h5py.File(path, "r") as f:
        attrs: dict[str, Any] = {str(k): v for k, v in f.attrs.items()}  # type: ignore[misc]
        for key, raw in attrs.items():
            match = _BIT_NAMES_ATTR.match(key)
            dataset = f"PCAP.BITS{match.group(1)}.Value" if match else ""
            if not match or dataset not in f:
                continue

            words = np.rint(np.asarray(f[dataset], np.float64)[1:]).astype(np.int64)
            words &= 0xFFFFFFFF  # a signed int32 capture of bit 31
            names: list[Any] = json.loads(str(raw))
            for index, name in enumerate(names):
                bits[str(name)] = ((words >> index) & 1).astype(np.float64)

    return bits


def _runs(mask: NDArray[np.bool_]) -> list[tuple[int, int]]:
    """
    (start, length) of every run of True in 'mask'.
    """

    edges = np.diff(np.concatenate([[0], mask.astype(np.int8), [0]]))
    starts = np.flatnonzero(edges == 1)
    ends = np.flatnonzero(edges == -1)

    return [(int(s), int(e - s)) for s, e in zip(starts, ends, strict=True)]


@dataclass(frozen=True)
class LinkHealth:
    """
    How often an encoder's link was down during a capture.

    A dropout freezes the PandA's reading at its last value and, because
    OUTENC's ENABLE follows CONN, silences the controller's feedback too, so
    any motion measured across one is not a tracking measurement.
    """

    name: str
    sample_rate: float
    down: NDArray[np.bool_]

    @property
    def dropouts(self) -> list[tuple[int, int]]:
        return _runs(self.down)

    @property
    def healthy(self) -> bool:
        return not bool(self.down.any())

    @property
    def down_time(self) -> float:
        return float(self.down.sum()) / self.sample_rate

    def lines(self) -> list[str]:
        if self.healthy:
            return [f"{self.name}: up for the whole capture"]

        runs = self.dropouts
        first, _ = runs[0]
        longest = max(length for _, length in runs)

        return [
            f"{self.name}: DOWN {len(runs)} time(s), "
            f"{self.down_time * 1000:.1f} ms in total "
            f"({100 * self.down.mean():.2f}% of the run)",
            f"  first at {first / self.sample_rate:.3f} s, "
            f"longest {longest / self.sample_rate * 1000:.1f} ms",
        ]


@dataclass(frozen=True)
class ClockActivity:
    """
    How often a controller's BISS read was caught in progress.

    Informational only. PCAP samples the clock line every 50 us while the
    controller reads at its own servo rate; the two are nearly in step, so
    the sampling phase drifts slowly through the reads and the caught
    fraction beats. On the deltabot that gives exact 1.137 s gaps at a steady
    0.71 Hz while the stage tracks perfectly, so a gap here is not evidence
    the controller stopped reading.
    """

    name: str
    sample_rate: float
    clk: Array

    @property
    def active_fraction(self) -> float:
        return float(np.count_nonzero(self.clk == 0)) / max(self.clk.size, 1)

    def lines(self) -> list[str]:
        return [
            f"{self.name}: reads caught in {100 * self.active_fraction:.1f}% "
            "of samples (sampling proxy; gaps may be aliasing)"
        ]


def describe_link(
    bits: dict[str, Array], sample_rate: float, wanted: tuple[str, ...]
) -> tuple[list[str], bool]:
    """
    Report lines for this rig's link signals, and whether an encoder dropped.

    A captured PCAP word carries every encoder on the board; only the ones
    the rig uses are reported, so an unused input sitting disconnected does
    not raise a false alarm.
    """

    if not bits:
        return ["Feedback link: not recorded in this capture"], False

    lines: list[str] = []
    bad = False
    for name in wanted:
        if name not in bits:
            lines.append(f"{name}: not in this capture")
        elif name.endswith(".CONN"):
            health = LinkHealth(name, sample_rate, bits[name] == 0)
            lines += health.lines()
            bad |= not health.healthy
        elif name.endswith(".CLK"):
            lines += ClockActivity(name, sample_rate, bits[name]).lines()

    if bad:
        lines.append(
            "WARNING: the feedback link was interrupted. While INENC.CONN is "
            "low the PandA holds its last reading and OUTENC stops answering "
            "the controller, so motion across a dropout is not tracking."
        )

    return lines, bad


def injection_response(
    injected: Array, position: Array, sample_rate: float, block: float = 0.5
) -> tuple[float, float]:
    """
    Slope of stage position against injected offset, with its standard error.

    A controller closing its loop on the reported position moves the stage by
    minus the injection, so -1 is full tracking and 0 is no response. Fitted
    on block means: the stage drifts and rings, so raw samples are far from
    independent and would understate the error badly.
    """

    n = int(block * sample_rate)
    if n < 1 or len(injected) < 3 * n:
        raise ValueError("Capture too short to fit a response over blocks")

    count = min(len(injected), len(position)) // n
    inj = np.asarray(injected[: count * n], np.float64).reshape(count, n).mean(1)
    pos = np.asarray(position[: count * n], np.float64).reshape(count, n).mean(1)

    spread = float(np.sum((inj - inj.mean()) ** 2))
    if spread == 0.0:
        raise ValueError("Injection never changed; there is no response to fit")

    slope = float(np.sum((inj - inj.mean()) * (pos - pos.mean()))) / spread
    offset = float(pos.mean()) - slope * float(inj.mean())
    resid: Array = pos - (slope * inj + offset)
    se = float(np.sqrt(np.sum(resid**2) / (count - 2) / spread))

    return slope, se


# A fitted ratio this close to a candidate, on a run this cleanly tracked,
# identifies the scale a capture was taken with.
SCALE_MATCH = 0.02
SCALE_MIN_CORRELATION = 0.99


def infer_capture_scale(
    setpoint: Array, position: Array, counts_per_setpoint: float, candidate: float
) -> float | None:
    """
    The SCALE a capture must have been taken with, judged from its data.

    For captures that predate janus recording it (the deltabot ones were
    scaled by hand on the board). A run that tracked moves a known number of
    counts per setpoint unit, so the captured ratio is that times the SCALE:
    'candidate' or 1 are accepted, anything else is left undecided (None).
    """

    ratio, fit = scale_ratio(
        np.asarray(setpoint, np.float64), np.asarray(position, np.float64)
    )
    if ratio is None or fit is None or abs(fit) < SCALE_MIN_CORRELATION:
        return None

    for scale in (candidate, 1.0):
        if abs(ratio / (counts_per_setpoint * scale) - 1.0) <= SCALE_MATCH:
            return scale

    return None
