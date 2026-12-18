"""
Rig TOML description: the physical stage and its PandA wiring.
"""

from __future__ import annotations

import tomllib
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

from janus_motus.rig.board import Board
from janus_motus.rig.controllers import KINDS, LoopKind, loop_kind
from janus_motus.rig.plant import Plant, PlantSpec

# PandA base clock: timestamps and clock periods are in these ticks.
PANDA_CLOCK_HZ = 125_000_000.0

# Default scales, overridden per rig. Captures hold raw encoder counts and
# raw setpoints; both are converted to nanometres before they are compared,
# because they are NOT in the same unit: the PID scales its encoder input by
# PV_SCALE = 0.256 before comparing it with the setpoint, so one setpoint
# unit is 1 / 0.256 = 3.906 encoder counts.
PM_PER_COUNT = 256.0  # interferometer resolution: 0.256 nm per count
SETPOINT_PM = 1000.0  # one PID setpoint unit: a nanometre

# The one PID register janus derives from the loop rate, so rate_hz and the
# hardware's loop period cannot disagree. DT_I and DT_INV_I are deliberately
# NOT derived: this image runs both at 1 and folds dt into the gains, so
# writing 1/rate there would rescale the whole loop.
DERIVED_PID_GAINS = ("PID_PERIOD_I",)

# Fixed-point layout of each PID register, from the FPGA's global_constants.vhd:
# (integer bits including sign, fractional bits), always summing to 32. These
# bound what the device can hold, so a gain outside the range cannot be written
# and one below the resolution is indistinguishable from zero.
PID_FIELD_FORMATS: dict[str, tuple[int, int]] = {
    "KP_I": (7, 25),
    "KV_I": (7, 25),
    "KI_I": (7, 25),
    "KD_I": (7, 25),
    "KVFF_I": (7, 25),
    "KAFF_I": (12, 20),
    "KPFF0_I": (7, 25),
    "KPFF1_I": (7, 25),
    "K_TOT_I": (2, 30),
    "DT_I": (7, 25),
    "DT_INV_I": (23, 9),
}


def field_range(name: str) -> tuple[float, float]:
    """
    Smallest and largest value the device can hold for a PID register.
    """

    int_bits, frac_bits = PID_FIELD_FORMATS[name]
    scale = float(1 << frac_bits)
    half = 1 << (int_bits + frac_bits - 1)

    return -half / scale, (half - 1) / scale


def field_resolution(name: str) -> float:
    """
    Smallest representable step for a PID register.
    """

    return 2.0 ** -PID_FIELD_FORMATS[name][1]


@dataclass(frozen=True)
class AxisWiring:
    """
    One axis: its encoder, its safe peak, and the DAC mux if the image has one.
    """

    name: str
    encoder: str  # e.g. INENC1.VAL (a pos_out)
    safe_amplitude: float  # max safe open-loop DAC magnitude in counts (peak)
    dac: str | None = None  # amplifier command output, e.g. OUTENC1.VAL
    safe_travel: float | None = None  # max closed-loop excursion in counts
    encoder_out: str | None = None  # the OUTENC block reporting this axis
    # The largest constant open-loop command (counts) that may hold the
    # stage away from rest: a spring stage sits where it is pushed. One
    # number for both ways, or (negative, positive) limits for a stage whose
    # rest is not centred in its travel. None allows no offset at all.
    safe_offset: float | tuple[float, float] | None = None
    # The largest command (counts) the travel search may push the axis to
    # while looking for its end stop. None allows no search.
    travel_search: float | None = None
    # Where the end stops are, um from rest (negative, positive), as the
    # travel command measured them. Bounds what any command may be predicted
    # to move the stage to.
    stops_um: tuple[float, float] | None = None
    # The static gain, um of stage per count of command, measured near rest
    # (the travel command's first level). What a held command moves.
    um_per_count: float | None = None

    @property
    def offset_range(self) -> tuple[float, float] | None:
        """
        The held offsets allowed, as (most negative, most positive) counts.
        """

        if self.safe_offset is None:
            return None
        if isinstance(self.safe_offset, tuple):
            return self.safe_offset
        return (-abs(self.safe_offset), abs(self.safe_offset))

    def require_dac(self) -> str:
        """
        The output that commands this axis's amplifier, or what to set.
        """

        if self.dac is None:
            raise ValueError(
                f"Axis {self.name!r} has no dac; an open-loop run needs the "
                "output its amplifier command goes out on (e.g. OUTENC1.VAL)."
            )

        return self.dac

    def require_encoder_out(self) -> str:
        """
        The encoder-output block for this axis, or what to set.
        """

        if self.encoder_out is None:
            raise ValueError(
                f"Axis {self.name!r} has no encoder_out; an injection test "
                "needs to know which OUTENC reports this axis."
            )

        return self.encoder_out

    def travel_limit(self) -> float:
        """
        The closed-loop excursion limit, or a message naming what to set.

        Deliberately not defaulted to safe_amplitude: that bounds a DAC
        command, while this bounds a position, and the two are different
        quantities in different units.
        """

        if self.safe_travel is None:
            raise ValueError(
                f"Axis {self.name!r} has no safe_travel; "
                "a drive run needs one to bound the trajectory."
            )

        return self.safe_travel


@dataclass(frozen=True)
class PidSpec:
    """
    The PID block, its loop rate, and the gains to load before a run.

    'gains' holds raw PandA field names (KV_I, KI_I, ...) so a new gain in the
    FPGA image needs a rig-file line, not a code change. The timing gains in
    DERIVED_PID_GAINS are computed from 'rate_hz' and must not appear here.
    """

    block: str  # e.g. PID1
    rate_hz: float
    setpoint_source: str  # pos_mux input, e.g. PGEN1.OUT
    feedback_source: str  # pos_mux input, e.g. INENC1.VAL
    gains: dict[str, float] = field(default_factory=lambda: {})
    # () captures the kind's own output (REAL_OUTPUT, OUTPUT).
    capture_fields: tuple[str, ...] = ()
    setpoint_pm: float = SETPOINT_PM  # picometres per setpoint unit
    kind: str = "brett"  # see rig.controllers.KINDS
    # What steps a ticked kind (servo): the PGEN clock, so the loop and the
    # setpoint move on the same edges. "" for brett, which has a period.
    tick_source: str = ""

    @property
    def nm_per_setpoint(self) -> float:
        return self.setpoint_pm / 1000.0

    @property
    def loop_kind(self) -> LoopKind:
        return loop_kind(self.kind)

    @property
    def output_field(self) -> str:
        """
        The loop's command output, e.g. PID1.REAL_OUTPUT.
        """

        return f"{self.block}.{self.loop_kind.output}"

    @property
    def feedback_field(self) -> str:
        return f"{self.block}.{self.loop_kind.feedback}"

    def __post_init__(self) -> None:
        kind = loop_kind(self.kind)
        if not self.capture_fields:
            object.__setattr__(self, "capture_fields", (kind.output,))
        clashes = sorted(set(self.gains) & set(kind.derived))
        if clashes:
            raise ValueError(
                f"[pid.gains] sets {clashes}, which janus derives from "
                "rate_hz. Remove them and set rate_hz instead."
            )
        absent = sorted(set(self.gains) & set(kind.absent))
        if absent:
            raise ValueError(
                f"{self.block} is a {kind.name} PID, which has no {', '.join(absent)}"
            )
        for name, value in kind.forced.items():
            if name in self.gains and self.gains[name] != value:
                raise ValueError(
                    f"{self.block}: {name} must be {value:g} for a {kind.name} PID"
                )
        if kind.ticked and not self.tick_source:
            raise ValueError(
                f"{self.block} is a {kind.name} PID: it needs a tick_source"
            )

        if self.rate_hz <= 0.0:
            raise ValueError(f"PID rate_hz must be positive, got {self.rate_hz}")

        for name, value in self.gains.items():
            self._check_representable(name, value)

    @staticmethod
    def _check_representable(name: str, value: float) -> None:
        """
        Refuse a gain the FPGA register cannot hold.

        Catches at config-parse time the failure where a tuned value is
        silently saturated or truncated to zero by the hardware.
        """

        if name not in PID_FIELD_FORMATS:
            return  # an int or bit register; no fixed-point range to check

        low, high = field_range(name)
        if not low <= value <= high:
            raise ValueError(
                f"{name}={value:g} is outside the device range [{low:g}, {high:g}]"
            )

        step = field_resolution(name)
        if value != 0.0 and abs(value) < step:
            raise ValueError(
                f"{name}={value:g} is below the device resolution {step:.3e}, "
                "so it would quantise to zero"
            )

    @property
    def period_ticks(self) -> int:
        """
        The loop period in PandA base-clock ticks.
        """

        return int(round(PANDA_CLOCK_HZ / self.rate_hz))

    def derived_gains(self) -> dict[str, float]:
        """
        The registers implied by the loop rate (and the kind's fixed ones).
        """

        derived = dict(self.loop_kind.forced)
        if "PID_PERIOD_I" in self.loop_kind.derived:
            derived["PID_PERIOD_I"] = float(self.period_ticks)
        return derived

    def all_gains(self) -> dict[str, float]:
        """
        Every gain to write, derived timing first so a rig file cannot
        silently override it.
        """

        return {**self.gains, **self.derived_gains()}

    def outputs(self) -> tuple[str, ...]:
        """
        The loop signals captured alongside the encoders.

        Which of these a PID block exposes is image-dependent, so the rig file
        names them: the deltabot image exposes only REAL_OUTPUT, while the
        error terms exist on other builds.
        """

        return tuple(f"{self.block}.{name}" for name in self.capture_fields)


@dataclass(frozen=True)
class LqrSpec:
    """
    The LQR block, run in shadow alongside the PID or driving in its place.

    Its axis i takes the rig's axis i (x, y, z in order). The LQR converts
    its SETPOINTS by 0.256 as well as its positions, so every setpoint it is
    given is in encoder counts, not nm. The driven axis gets the PID's own
    absolute setpoint, the trajectory replayed in counts on 'pgen' in lockstep
    with the PID's. The PID pulls the stage onto it as the run starts, so the
    LQR sees the same error the PID does. The other axes are held at their
    starts by the 'holds' counters.
    """

    block: str = "LQR1"
    pgen: str = "PGEN2"  # the trajectory again, in counts, for the LQR
    holds: tuple[str, ...] = ("COUNTER5", "COUNTER6", "COUNTER7")
    # U0-2 rails, if the image's output width is known. Left unset it is not
    # assumed: the source says 7-bit, but the board has output 72,439.
    output_range: tuple[int, int] | None = None
    # Closed-loop runs (drive --lqr) only. The LQR has no output clamp, so a
    # watchdog polls the driven axis and hands the report back to the
    # (reset) PID if its following error, in nm, or its output, in counts,
    # passes these. Holding needs up to ~3,400 counts (what the PID puts out
    # through trapezoid A), and the DMDc gains should hold within ~40 um.
    abort_error: float = 100_000.0
    abort_output: float = 10_000.0

    def __post_init__(self) -> None:
        if self.output_range is not None:
            lo, hi = self.output_range
            if lo >= hi:
                raise ValueError(f"LQR output_range {self.output_range} is empty")
        if self.abort_error <= 0.0 or self.abort_output <= 0.0:
            raise ValueError(
                f"LQR abort limits must be positive, got abort_error "
                f"{self.abort_error:g} nm and abort_output {self.abort_output:g}"
            )

    def outputs(self, axes: int) -> tuple[str, ...]:
        return tuple(f"{self.block}.U{i}" for i in range(axes))


@dataclass(frozen=True)
class RigSpec:
    """
    The stage plus the PandA blocks needed for excitation and trajectory runs.
    """

    name: str
    panda_address: str
    sample_rate_hz: float
    axes: tuple[AxisWiring, ...]
    command_source: str  # pos_out driving the stage (e.g. PGEN1.OUT)
    pgen_block: str  # e.g. PGEN1
    clock_block: str  # advances PGEN, e.g. CLOCK1
    capture_clock: str = ""  # triggers PCAP, e.g. CLOCK2; "" reuses clock_block
    calc_block: str = "CALC1"  # spare adder, used only by the injection test
    pm_per_count: float = PM_PER_COUNT  # encoder resolution
    lqr: LqrSpec | None = None
    # PGEN's rate for an open-loop drive (recon), when it should differ from
    # the closed-loop rate: nothing in the loop has to keep up with it, only
    # the amplifier path. 0 means pgen_rate_hz.
    open_loop_rate_hz: float = 0.0
    # A multisine whose every line is at or above raised_command_min_hz may
    # set its own envelope above an axis's safe_amplitude, up to
    # max_command_counts. safe_amplitude bounds displacement, which is all
    # low-frequency; up there a count moves the stage picometres. 0 allows
    # no raised envelope at all.
    max_command_counts: float = 0.0
    raised_command_min_hz: float = 0.0
    # A BITS block whose A starts an open-loop run's clocks on the same tick
    # (panda.start_clocks); "" starts them one after another.
    clock_sync: str = ""
    # PGENs past pgen_block, for driving several axes at once (each plays
    # its own table, started and clocked with pgen_block's).
    extra_pgens: tuple[str, ...] = ()
    # The share of each end stop a command may be predicted to reach, less
    # a margin (how far the other axes moved the stops at the corners).
    usable_fraction: float = 0.875
    stop_margin_um: float = 40.0
    # The plant model the rig is simulated and predicted with.
    plant: PlantSpec | None = None
    # The PandA image's blocks and fields (boards/<image>), when known.
    board: Board | None = None
    # Further PID loops by name (e.g. "servo_pid"), beside 'pid' ("pid").
    loops: dict[str, PidSpec] = field(default_factory=dict[str, PidSpec])

    def loop(self, name: str) -> PidSpec:
        """
        A PID loop by its rig-file section name; "pid" is the default loop.
        """

        if name == "pid":
            return self.require_pid()
        try:
            return self.loops[name]
        except KeyError:
            known = ", ".join(["pid", *self.loops])
            raise ValueError(
                f"Rig {self.name!r} has no loop {name!r} ({known})"
            ) from None

    def with_loop(self, name: str) -> RigSpec:
        """
        This rig with loop 'name' as its PID: what a drive on it runs.
        """

        return self if name == "pid" else replace(self, pid=self.loop(name))

    def allowed_um(self, axis: str) -> tuple[float, float]:
        """
        The (low, high) displacement, um from rest, a command may be
        predicted to reach on 'axis': usable_fraction of its stops, less
        stop_margin_um.
        """

        stops = self.axis(axis).stops_um
        if stops is None:
            raise ValueError(f"{axis} has no stops_um in the rig config")
        low, high = stops
        return (
            self.usable_fraction * low + self.stop_margin_um,
            self.usable_fraction * high - self.stop_margin_um,
        )

    def fields(self) -> list[str]:
        """
        Every PandA field this rig names: encoders and their outputs, the
        command outputs, the PGENs and clocks, the PID's and the LQR's.
        """

        out: list[str] = []
        for a in self.axes:
            out.append(a.encoder)
            out.append(a.encoder.split(".", 1)[0] + ".HEALTH")
            if a.dac:
                out.append(a.dac)
            if a.encoder_out:
                out.append(f"{a.encoder_out}.VAL")
        out += [self.command_source, f"{self.pgen_block}.TABLE"]
        out += [f"{p}.TABLE" for p in self.extra_pgens]
        out += [f"{self.clock_block}.PERIOD", f"{self.capture_clock}.PERIOD"]
        if self.clock_sync:
            out.append(f"{self.clock_sync}.A")
        for pid in [*([self.pid] if self.pid else []), *self.loops.values()]:
            out += [pid.setpoint_source, pid.feedback_source, f"{pid.block}.INIT"]
            out += [pid.feedback_field, *pid.outputs()]
            out += [f"{pid.block}.{g}" for g in pid.all_gains()]
            if pid.tick_source:
                out += [pid.tick_source, f"{pid.block}.TICK"]
            out += [f"{pid.block}.{w}" for w in pid.loop_kind.wiring]
        if self.lqr is not None:
            lqr = self.lqr
            out += [f"{lqr.block}.INIT", f"{lqr.pgen}.TABLE"]
            out += [f"{h}.START" for h in lqr.holds]
            out += list(lqr.outputs(len(self.axes)))
        return out

    def board_problems(self) -> list[str]:
        """
        Every field this rig names that its image does not have; empty with
        no board to check against.
        """

        if self.board is None:
            return []
        return [
            f"{f} is not in the {self.board.name} image"
            for f in self.board.missing(self.fields())
        ]

    def model(self) -> Plant:
        """
        The rig's plant, built from its [plant] section (cached).
        """

        if self.plant is None:
            raise ValueError(f"Rig {self.name!r} has no [plant] section")
        return self.plant.build(self)

    @property
    def nm_per_count(self) -> float:
        return self.pm_per_count / 1000.0

    def encoder_capture_scale(self) -> float:
        """
        SCALE to put on encoder captures so they record in setpoint units.

        The PID multiplies its encoder input by PV_SCALE (0.256) before
        comparing it with the setpoint; capturing with the same factor puts
        position and setpoint in one unit, as the deltabot captures were.
        """

        return self.pm_per_count / self.require_pid().setpoint_pm

    def setpoint_counts(self) -> float:
        """
        Encoder counts per setpoint unit: how far the stage moves, as the
        encoder sees it, for one unit of trajectory.
        """

        return self.require_pid().setpoint_pm / self.pm_per_count

    pid: PidSpec | None = None

    def __post_init__(self) -> None:
        # A rig with one clock runs PGEN and PCAP off it; resolving the
        # fallback here means the rest of the code never has to ask.
        if not self.capture_clock:
            object.__setattr__(self, "capture_clock", self.clock_block)

    def axis(self, name: str) -> AxisWiring:
        for axis in self.axes:
            if axis.name == name:
                return axis

        raise KeyError(f"Unknown axis {name!r}")

    @property
    def axis_names(self) -> tuple[str, ...]:
        return tuple(a.name for a in self.axes)

    @property
    def pgen_rate_hz(self) -> float:
        """
        The rate PGEN steps its table at.

        A closed-loop run must feed the PID one setpoint per loop iteration,
        so the trajectory advances at the loop rate; open loop it is the
        capture rate.
        """

        return self.pid.rate_hz if self.pid is not None else self.sample_rate_hz

    def multisine_envelope(
        self, axis: str, lowest_line_hz: float, envelope_counts: float
    ) -> float:
        """
        The peak a multisine on 'axis' may reach: the axis's safe_amplitude,
        or the band's own envelope_counts where the rig allows a raised one
        (every line at or above raised_command_min_hz, at most
        max_command_counts). Anything else raises ValueError.
        """

        safe = self.axis(axis).safe_amplitude
        if envelope_counts <= 0.0:
            return safe
        if self.max_command_counts <= 0.0:
            raise ValueError(
                f"Rig {self.name!r} allows no raised envelope "
                "(set max_command_counts and raised_command_min_hz)"
            )
        if lowest_line_hz < self.raised_command_min_hz:
            raise ValueError(
                f"A raised envelope needs every line at or above "
                f"{self.raised_command_min_hz:g} Hz; this band starts at "
                f"{lowest_line_hz:g} Hz"
            )
        if envelope_counts > self.max_command_counts:
            raise ValueError(
                f"envelope_counts {envelope_counts:g} is over the rig's "
                f"max_command_counts {self.max_command_counts:g}"
            )

        return envelope_counts

    @property
    def drive_rate_hz(self) -> float:
        """
        The rate PGEN steps an open-loop table at: open_loop_rate_hz if set,
        otherwise pgen_rate_hz.
        """

        return self.open_loop_rate_hz or self.pgen_rate_hz

    def require_lqr(self) -> LqrSpec:
        if self.lqr is None:
            raise ValueError(
                f"Rig {self.name!r} has no [lqr] section; a shadow run needs one."
            )
        if len(self.lqr.holds) < len(self.axes):
            raise ValueError(
                f"[lqr] holds names {len(self.lqr.holds)} counters for "
                f"{len(self.axes)} axes"
            )

        return self.lqr

    def require_pid(self) -> PidSpec:
        """
        The PID spec, or a message naming the rig file that lacks it.
        """

        if self.pid is None:
            raise ValueError(
                f"Rig {self.name!r} has no [pid] section; "
                "a drive run needs one to close the loop."
            )

        return self.pid

    def pid_axis(self) -> AxisWiring:
        """The axis the PID closes: the one whose encoder is its feedback."""

        pid = self.require_pid()
        for a in self.axes:
            if a.encoder == pid.feedback_source:
                return a
        raise ValueError(
            f"{pid.block}'s feedback {pid.feedback_source} is no rig axis's encoder"
        )

    def with_pid_axis(self, name: str) -> RigSpec:
        """
        This rig with its PID closed on axis 'name': the feedback from that
        axis's encoder, and (idle_state) its output on that axis's amplifier
        command, every other axis's at ZERO. Setpoint, tick and gains as set.
        """

        pid = self.require_pid()
        axis = self.axis(name)
        axis.require_dac()
        if axis.encoder == pid.feedback_source:
            return self
        return replace(self, pid=replace(pid, feedback_source=axis.encoder))

    @classmethod
    def from_toml(cls, path: str | Path) -> RigSpec:
        raw = tomllib.loads(Path(path).read_text())
        base = Path(path).resolve().parent
        axis_table = raw["axis"]
        stage: dict[str, Any] = dict(raw.get("stage", {}))
        axes = tuple(
            AxisWiring(
                name=str(name),
                encoder=str(axis_table[name]["encoder"]),
                safe_amplitude=float(axis_table[name]["safe_amplitude"]),
                dac=(
                    str(axis_table[name]["dac"]) if "dac" in axis_table[name] else None
                ),
                safe_travel=(
                    float(axis_table[name]["safe_travel"])
                    if "safe_travel" in axis_table[name]
                    else None
                ),
                encoder_out=(
                    str(axis_table[name]["encoder_out"])
                    if "encoder_out" in axis_table[name]
                    else None
                ),
                safe_offset=_safe_offset(name, axis_table[name].get("safe_offset")),
                stops_um=_pair(name, "stops_um", axis_table[name].get("stops_um")),
                um_per_count=(
                    float(axis_table[name]["um_per_count"])
                    if "um_per_count" in axis_table[name]
                    else None
                ),
                travel_search=(
                    float(axis_table[name]["travel_search"])
                    if "travel_search" in axis_table[name]
                    else None
                ),
            )
            for name in raw["axes"]
        )

        return cls(
            name=str(raw["name"]),
            panda_address=str(raw["panda_address"]),
            sample_rate_hz=float(raw["sample_rate_hz"]),
            axes=axes,
            command_source=str(raw["command_source"]),
            pgen_block=str(raw["pgen_block"]),
            clock_block=str(raw["clock_block"]),
            capture_clock=str(raw.get("capture_clock", "")),
            calc_block=str(raw.get("calc_block", "CALC1")),
            pm_per_count=float(raw.get("pm_per_count", PM_PER_COUNT)),
            open_loop_rate_hz=float(raw.get("open_loop_rate_hz", 0.0)),
            max_command_counts=float(raw.get("max_command_counts", 0.0)),
            raised_command_min_hz=float(raw.get("raised_command_min_hz", 0.0)),
            clock_sync=str(raw.get("clock_sync", "")),
            extra_pgens=tuple(str(p) for p in raw.get("extra_pgens", ())),
            lqr=_lqr(raw["lqr"]) if "lqr" in raw else None,
            pid=_pid(raw["pid"], str(raw["clock_block"])) if "pid" in raw else None,
            loops={
                str(name): _pid(section, str(raw["clock_block"]))  # pyright: ignore[reportUnknownArgumentType]
                for name, section in raw.items()
                if name != "pid"
                and isinstance(section, dict)
                and section.get("kind") in KINDS  # pyright: ignore[reportUnknownMemberType]
            },
            usable_fraction=float(stage.get("usable_fraction", 0.875)),
            stop_margin_um=float(stage.get("stop_margin_um", 40.0)),
            plant=PlantSpec.from_raw(raw["plant"], base) if "plant" in raw else None,
            board=(
                Board.from_config_d(_resolve(base, raw["board"]))
                if "board" in raw
                else None
            ),
        )


def _resolve(base: Path, rel: object) -> Path:
    path = Path(str(rel)).expanduser()
    return path if path.is_absolute() else base / path


def _pair(axis: str, key: str, raw: object) -> tuple[float, float] | None:
    if raw is None:
        return None
    values = [float(v) for v in raw]  # type: ignore[union-attr]  # pyright: ignore[reportUnknownVariableType, reportUnknownArgumentType, reportGeneralTypeIssues]
    if len(values) != 2 or not values[0] < 0.0 < values[1]:
        raise ValueError(f"axis {axis}: {key} is [negative, positive], not {raw}")
    return (values[0], values[1])


def _safe_offset(axis: str, raw: object) -> float | tuple[float, float] | None:
    """
    A rig file's safe_offset: a number, or [negative, positive] limits.
    """

    if raw is None:
        return None
    if isinstance(raw, list):
        values = [float(v) for v in raw]  # pyright: ignore[reportUnknownVariableType, reportUnknownArgumentType]
        if len(values) != 2 or not values[0] < 0.0 < values[1]:
            raise ValueError(
                f"axis {axis}: safe_offset as a list is [negative, positive] "
                f"limits, not {raw}"
            )
        return (values[0], values[1])
    return float(raw)  # pyright: ignore[reportArgumentType]


def _pid(raw: dict[str, object], clock: str = "") -> PidSpec:
    raw_gains: dict[str, object] = dict(raw.get("gains", {}))  # type: ignore[arg-type]
    raw_fields: list[object] = list(raw.get("capture_fields", []))  # type: ignore[arg-type]
    kind = str(raw.get("kind", "brett"))
    tick = str(raw.get("tick_source", ""))
    if not tick and loop_kind(kind).ticked and clock:
        tick = f"{clock}.OUT"

    return PidSpec(
        kind=kind,
        tick_source=tick,
        block=str(raw["block"]),
        rate_hz=float(raw["rate_hz"]),  # type: ignore[arg-type]
        setpoint_source=str(raw["setpoint_source"]),
        feedback_source=str(raw["feedback_source"]),
        gains={str(k): float(v) for k, v in raw_gains.items()},  # type: ignore[arg-type]
        capture_fields=tuple(str(f) for f in raw_fields),
        setpoint_pm=float(raw.get("setpoint_pm", SETPOINT_PM)),  # type: ignore[arg-type]
    )


def _lqr(raw: dict[str, Any]) -> LqrSpec:
    rng = raw.get("output_range")
    return LqrSpec(
        block=str(raw.get("block", "LQR1")),
        pgen=str(raw.get("pgen", "PGEN2")),
        holds=tuple(
            str(h) for h in raw.get("holds", ("COUNTER5", "COUNTER6", "COUNTER7"))
        ),
        output_range=None if rng is None else (int(rng[0]), int(rng[1])),
        abort_error=float(raw.get("abort_error", 100_000.0)),
        abort_output=float(raw.get("abort_output", 10_000.0)),
    )
