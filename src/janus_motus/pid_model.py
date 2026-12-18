"""
Bit-exact model of the PandA PID blocks: Brett's PID and the servo_pid rewrite.

Vendored from vhdl-panda-motion-controllers tb/pids/pid_model.py (commit
e0097b8), where it is the oracle the cocotb benches check the VHDL against.
Keep the two in step: a change there is copied here unchanged. janus's own
additions (the SERVO_PID1 configuration of the live image, built from a rig's
gains) are at the end, below "janus".
"""

from __future__ import annotations

from dataclasses import dataclass, field

PORT_W = 32
# The oracle's sum of eight terms: its width allows for their growth.
SUM_TERMS = 8
GATES = ("always", "moving", "still")
ROUNDINGS = ("HALF_AWAY", "HALF_EVEN")


def bits_for(v: int) -> int:
    """
    Signed bits holding 'v' (source is fp_utils.bits_for).
    """

    return (v if v >= 0 else -v - 1).bit_length() + 1


@dataclass(frozen=True)
class Formats:
    """
    The compile-time formats: the fraction bits of each 32-bit input.

    TODO - I've hardcoded the config here I used to match Brett's
    PID in p99, if we want to test other items you'll need to change
    these here to match exactly.
    """

    dt_frac: int = 25
    dt_inv_frac: int = 9
    k_tot_frac: int = 30
    kp_frac: int = 25
    kv_frac: int = 25
    ki_frac: int = 25
    kd_frac: int = 25
    kvff_frac: int = 25
    kaff_frac: int = 20
    kpff0_frac: int = 25
    kpff1_frac: int = 25
    # Position: 256 pm counts times pos_mult / 2^pos_frac is Q.des_frac nm.
    pos_mult: int = round(0.256 * 2**15)
    pos_frac: int = 15
    des_frac: int = 10
    integral_headroom: int = 8


@dataclass(frozen=True)
class Widths:
    """
    Every width and rounding shift, derived from the formats.
    """

    max_frac: int
    pm_mul: int
    pm_shift: int
    ri: int
    p_shift: int
    p: int
    vel: int
    v_shift: int
    v: int
    i_shift: int
    i_part: int
    i: int
    max_i: int
    d_shift: int
    d: int
    vff_shift: int
    vff: int
    a_shift: int
    a: int
    p1_shift: int
    p1: int
    p0_shift: int
    p0: int
    sum: int
    sum_int: int
    scale_out: int

    @classmethod
    def of(cls, f: Formats) -> Widths:
        max_frac = max(
            f.dt_frac,
            f.dt_inv_frac,
            f.kp_frac,
            f.kv_frac,
            f.ki_frac,
            f.kd_frac,
            f.kvff_frac,
            f.kaff_frac,
            f.kpff1_frac,
            f.kpff0_frac,
        )
        pm_mul = PORT_W + bits_for(f.pos_mult)
        pm_shift = f.pos_frac - f.des_frac
        ri = pm_mul - pm_shift
        vel = ri + PORT_W
        p_shift = f.kp_frac + f.des_frac - max_frac
        v_shift = f.kv_frac + f.dt_inv_frac + f.des_frac - max_frac
        i_shift = f.dt_frac + f.ki_frac + f.des_frac - max_frac
        i_part = ri + 2 * PORT_W - i_shift
        d_shift = f.dt_inv_frac + f.kd_frac - max_frac
        vff_shift = f.kvff_frac + f.dt_inv_frac + f.des_frac - max_frac
        a_shift = f.des_frac + f.kaff_frac + f.dt_inv_frac - max_frac
        p1_shift = f.kpff1_frac + f.des_frac - max_frac
        p0_shift = f.kpff0_frac + f.des_frac - max_frac
        terms = {
            "p": PORT_W + ri - p_shift,
            "v": PORT_W + vel - v_shift,
            "i": f.integral_headroom + i_part,
            "d": 2 * PORT_W + ri - d_shift,
            "vff": PORT_W + vel - vff_shift,
            "a": PORT_W + vel - a_shift,
            "p1": PORT_W + ri - p1_shift,
            # The oracle keeps this product at its full width.
            "p0": PORT_W + 2 * ri,
        }
        total = max(terms.values()) + (SUM_TERMS - 1).bit_length() + 1
        sum_int = total - max_frac

        return cls(
            max_frac=max_frac,
            pm_mul=pm_mul,
            pm_shift=pm_shift,
            ri=ri,
            p_shift=p_shift,
            vel=vel,
            v_shift=v_shift,
            i_shift=i_shift,
            i_part=i_part,
            max_i=PORT_W + max_frac,
            d_shift=d_shift,
            vff_shift=vff_shift,
            a_shift=a_shift,
            p1_shift=p1_shift,
            p0_shift=p0_shift,
            sum=total,
            sum_int=sum_int,
            scale_out=PORT_W + sum_int - f.k_tot_frac,
            **terms,
        )


@dataclass(frozen=True)
class Fixes:
    """
    Deliberate changes I added in my rewrite to make the PID more robust.

    These can be configured as below to exactly compile the PID which matches
    Brett's.
    """

    # A ROUNDINGS mode for every rescale. None is round_sym,
    # which floors negatives and can wrap.
    rounding: str | None = None
    # When the integral may move .
    gate: str = "moving"
    # Anti-windup on the last output, both sides, in output units.
    output_windup: bool = False
    # Clamp the integral every tick, not only while it moves.
    clamp_always: bool = False
    # Apply dir_toggle after the output clamp, so saturation keeps its sign.
    sign_after_clamp: bool = False
    # Saturate the differences that wrap (error, velocities, |setpoint|)
    # and add the sum exactly.
    saturate: bool = False
    # init_i clears the stored samples and the first tick after it uses its
    # own samples as the previous ones (no velocity or derivative kick).
    prime: bool = False
    # Honour do_vel_diff: the derivative of the measured position.
    vel_diff: bool = False
    # Negative limits mean zero.
    positive_limits: bool = False
    # No output scaling.
    no_k_tot: bool = False
    # The feedforward is a separate term (pid_ff) added to the sum,
    # not the original's four terms computed here.
    separate_ff: bool = False

    @classmethod
    def rewrite(cls, rounding: str = "HALF_AWAY", gate: str = "always"):
        return cls(
            rounding=rounding,
            gate=gate,
            output_windup=True,
            clamp_always=True,
            sign_after_clamp=True,
            saturate=True,
            prime=True,
            vel_diff=True,
            positive_limits=True,
            no_k_tot=True,
            separate_ff=True,
        )


def wrap(v: int, w: int) -> int:
    """
    'v' as a 'w'-bit two's complement value.
    """

    v &= (1 << w) - 1

    return v - (1 << w) if v >> (w - 1) else v


def saturate(v: int, w: int) -> int:
    top = (1 << (w - 1)) - 1

    return max(-top - 1, min(top, v))


def resize(v: int, w: int) -> int:
    """
    numeric_std resize of a signed value: narrowing keeps the sign bit.
    """

    low = v & ((1 << (w - 1)) - 1)

    return low - (1 << (w - 1)) if v < 0 else low


def round_sym(v: int, in_w: int, shift: int, out_w: int) -> int:
    """
    The oracle's round_sym: half up for positives, floor for negatives.
    """

    bias = 1 << (shift - 1) if v >= 0 else 0

    return resize(wrap(v + bias, in_w) >> shift, out_w)


def round_shift(v: int, shift: int, mode: str) -> int:
    """
    fp_utils' round_half_away / round_half_even of 'v / 2^shift'.
    """

    if shift == 0:
        return v
    if mode == "HALF_AWAY":
        return (v + (1 << (shift - 1)) - (1 if v < 0 else 0)) >> shift
    q = v >> shift
    r = v - (q << shift)
    half = 1 << (shift - 1)

    return q + 1 if r > half or (r == half and q & 1) else q


def pad(v: int, shift: int, w: int) -> int:
    return wrap(v << shift, w)


def measured_timing(period: int, f: Formats, clk_hz: int) -> tuple[int, int]:
    """
    pid_timing's dt and dt_inv on their grids from 'period' clock cycles per
    tick: exact quotients rounded half up, saturated to 31 bits.
    """

    top = (1 << (PORT_W - 1)) - 1
    dt = ((2 * period << f.dt_frac) + clk_hz) // (2 * clk_hz)
    dt_inv = ((2 * clk_hz << f.dt_inv_frac) + period) // (2 * period)

    return min(dt, top), min(dt_inv, top)


@dataclass
class Params:
    """
    The PandA parameters, as signed 32-bit integers.
    """

    k_tot: int = 0
    kp: int = 0
    kv: int = 0
    ki: int = 0
    kd: int = 0
    kvff: int = 0
    kaff: int = 0
    kpff0: int = 0
    kpff1: int = 0
    dir_toggle: int = 0
    do_vel_diff: int = 0
    dt: int = 0
    dt_inv: int = 0
    max_integral: int = 0
    max_output: int = 0


@dataclass
class Coverage:
    """
    Counts of the paths a tick took, to show the extremes were exercised.
    """

    counts: dict[str, int] = field(default_factory=dict)

    def hit(self, name: str, taken: bool = True) -> None:
        if taken:
            self.counts[name] = self.counts.get(name, 0) + 1


@dataclass
class Pid:
    """
    One axis' state between ticks.
    """

    formats: Formats = field(default_factory=Formats)
    fixes: Fixes = field(default_factory=Fixes)
    pos_store: int = 0
    set_store: int = 0
    pos_err: int = 0
    prev_v_des: int = 0
    integral: int = 0
    sum_int: int = 0
    # The last output was inside the limits (the rewrite's anti-windup).
    inside: bool = True
    primed: bool = False
    output: int = 0
    coverage: Coverage = field(default_factory=Coverage)

    def __post_init__(self) -> None:
        self.w = Widths.of(self.formats)

    def reset(self) -> None:
        """
        init_i. The oracle leaves the stored samples.
        """

        self.pos_err = 0
        self.prev_v_des = 0
        self.integral = 0
        self.sum_int = 0
        self.inside = True
        self.primed = False
        self.output = 0
        if self.fixes.prime:
            self.pos_store = 0
            self.set_store = 0

    def rescale(self, v: int, in_w: int, shift: int, out_w: int) -> int:
        if self.fixes.rounding is None:
            return round_sym(v, in_w, shift, out_w)

        return resize(round_shift(v, shift, self.fixes.rounding), out_w)

    def tick(
        self,
        real_input: int,
        setpoint: int,
        p: Params,
        enable: bool = True,
        held: int = 0,
        ff: int = 0,
    ) -> int:
        """
        One tick. Disabled (the rewrite only), the output is 'held' and the
        integral is preloaded so that enabling continues from it. With
        'separate_ff', 'ff' is the feedforward's term on the sum's grid.
        """

        f, w, fx, cov = self.formats, self.w, self.fixes, self.coverage
        diff = saturate if fx.saturate else wrap
        first = fx.prime and not self.primed
        cov.hit("primed tick", first)

        ri = self.rescale(
            resize(real_input * f.pos_mult, w.pm_mul),
            w.pm_mul,
            w.pm_shift,
            w.ri,
        )
        set_new = pad(setpoint, f.des_frac, w.ri)
        prev_pos = ri if first else self.pos_store
        prev_set = set_new if first else self.set_store
        pos_err = diff(set_new - ri, w.ri)
        cov.hit("error limited", pos_err != set_new - ri)
        prev_err = pos_err if first else self.pos_err

        vel = diff(ri - prev_pos, w.ri) * p.dt_inv
        v_des = diff(set_new - prev_set, w.ri) * p.dt_inv
        prev_v_des = v_des if first else self.prev_v_des
        p_mul = p.kp * pos_err
        i_mul_dt = p.ki * p.dt
        d_mul_dt = p.kd * p.dt_inv
        p1_mul = p.kpff1 * set_new
        p0_abs = p.kpff0 * diff(abs(set_new), w.ri)
        if fx.vel_diff and p.do_vel_diff & 1:
            d_err = diff(prev_pos - ri, w.ri)
            cov.hit("velocity derivative")
        else:
            d_err = diff(pos_err - prev_err, w.ri)

        v_mul = p.kv * vel
        i_mul_err = pos_err * i_mul_dt
        d_mul_err = d_mul_dt * d_err
        v_des_mul = p.kvff * v_des
        a_sub = diff(v_des - prev_v_des, w.vel)
        p0_mul = p0_abs * set_new
        a_mul = p.kaff * a_sub

        mul_w = PORT_W + w.ri
        wide_w = PORT_W + w.vel
        p_term = self.rescale(p_mul, mul_w, w.p_shift, w.p)
        v_term = wrap(-self.rescale(v_mul, wide_w, w.v_shift, w.v), w.v)
        i_part = self.rescale(i_mul_err, 2 * PORT_W + w.ri, w.i_shift, w.i_part)
        d_term = self.rescale(d_mul_err, 2 * PORT_W + w.ri, w.d_shift, w.d)
        # The original's feedforward; the rewrite takes its term as 'ff'.
        vff_term = p1_term = p0_term = a_term = 0
        if not fx.separate_ff:
            vff_term = self.rescale(v_des_mul, wide_w, w.vff_shift, w.vff)
            p1_term = self.rescale(p1_mul, mul_w, w.p1_shift, w.p1)
            p0_term = self.rescale(p0_mul, w.p0, w.p0_shift, w.p0)
            a_term = self.rescale(a_mul, wide_w, w.a_shift, w.a)

        # The integral: gated, then clamped.
        if fx.output_windup:
            unsaturated = self.inside
        else:
            unsaturated = self.sum_int < p.max_output
        moving = v_des != 0
        allowed = {"always": True, "moving": moving, "still": not moving}
        gate = unsaturated and allowed[fx.gate]
        cov.hit("gate open", gate)
        cov.hit("gate closed", not gate)
        max_integral = p.max_integral
        if fx.positive_limits:
            max_integral = max(max_integral, 0)
        integral = self.integral
        if gate:
            integral = wrap(integral + i_part, w.i)
        if gate or fx.clamp_always:
            limit = pad(max_integral, w.max_frac, w.max_i)
            lo = wrap(-limit, w.max_i)
            clamped = integral
            if integral > limit:
                clamped = limit
                cov.hit("integral clamp high")
            if integral < lo:
                clamped = lo
                cov.hit("integral clamp low")
            integral = clamped
        self.integral = integral

        # The sum. The oracle adds at each '+' at the wider operand's width;
        # the rewrite adds exactly in the sum's width, sized for every term.
        terms = [(p_term, w.p), (v_term, w.v), (integral, w.i), (d_term, w.d)]
        if not fx.separate_ff:
            terms += [
                (vff_term, w.vff),
                (a_term, w.a),
                (p1_term, w.p1),
                (p0_term, w.p0),
            ]
        total, width = 0, 1

        for term, tw in terms:
            width = max(width, tw)
            total = total + term if fx.saturate else wrap(total + term, width)
        if fx.separate_ff:
            total += ff

        if not enable:
            cov.hit("held")
            limit = pad(max_integral, w.max_frac, w.max_i)
            target = held << w.max_frac
            preload = target - (total - integral)
            self.integral = max(-limit, min(limit, preload))
            self.inside = True
            self.pos_store, self.set_store = ri, set_new
            self.pos_err = pos_err
            self.prev_v_des = v_des
            self.primed = True
            self.output = held

            return held

        self.sum_int = self.rescale(total, w.sum, w.max_frac, w.sum_int)
        if fx.no_k_tot:
            scale_out, out_w = self.sum_int, w.sum_int
        else:
            scale_out = self.rescale(
                p.k_tot * self.sum_int,
                PORT_W + w.sum_int,
                f.k_tot_frac,
                w.scale_out,
            )
            out_w = w.scale_out

        max_output = p.max_output
        if fx.positive_limits:
            max_output = max(max_output, 0)
        low = wrap(-max_output, PORT_W)
        toggle = bool(p.dir_toggle & 1)
        high_hit, low_hit = scale_out > max_output, scale_out < low
        cov.hit("output clamp high", high_hit)
        cov.hit("output clamp low", low_hit)
        cov.hit("output toggle clamped", toggle and (high_hit or low_hit))
        cov.hit("output toggled", toggle and not (high_hit or low_hit))
        if fx.sign_after_clamp:
            clamped = max_output if high_hit else low if low_hit else scale_out
            if toggle:
                out = resize(wrap(-clamped, out_w), PORT_W)
            else:
                out = resize(clamped, PORT_W)
        elif high_hit:
            out = max_output
        elif low_hit:
            out = low
        elif toggle:
            out = resize(wrap(-scale_out, out_w), PORT_W)
        else:
            out = resize(scale_out, PORT_W)
        self.inside = low < scale_out < max_output
        cov.hit("negative rounding", p_mul < 0 or v_mul < 0)

        self.pos_store, self.set_store = ri, set_new
        self.pos_err = pos_err
        self.prev_v_des = v_des
        self.primed = True
        self.output = out

        return out


@dataclass
class DeltabotFF:
    """
    One axis of pid_ff's deltabot feedforward:
    kvff*vdes + kaff*dvdes + kpff1*set + kpff0*|set|*set on the sum's grid,
    each rounded by 'rounding', summed exactly.
    """

    formats: Formats = field(default_factory=Formats)
    rounding: str = "HALF_AWAY"
    set_store: int = 0
    prev_v_des: int = 0
    primed: bool = False

    def __post_init__(self) -> None:
        self.w = Widths.of(self.formats)

    def reset(self) -> None:
        self.set_store = 0
        self.prev_v_des = 0
        self.primed = False

    def term(self, v: int, shift: int, out_w: int) -> int:
        return resize(round_shift(v, shift, self.rounding), out_w)

    def tick(self, setpoint: int, dt_inv: int, p: Params) -> int:
        f, w = self.formats, self.w
        set_new = pad(setpoint, f.des_frac, w.ri)
        prev_set = self.set_store if self.primed else set_new
        v_des = saturate(set_new - prev_set, w.ri) * dt_inv
        prev_v_des = self.prev_v_des if self.primed else v_des
        a_sub = saturate(v_des - prev_v_des, w.vel)
        p0_abs = p.kpff0 * saturate(abs(set_new), w.ri)
        total = (
            self.term(p.kvff * v_des, w.vff_shift, w.vff)
            + self.term(p.kaff * a_sub, w.a_shift, w.a)
            + self.term(p.kpff1 * set_new, w.p1_shift, w.p1)
            + self.term(p0_abs * set_new, w.p0_shift, w.p0)
        )
        self.set_store, self.prev_v_des = set_new, v_des
        self.primed = True

        return total


# --- janus ----------------------------------------------------------------

# servo_pid as built into the live image (fpga/modules/servo_pid/hdl/
# pid_consts.vhd): HALF_AWAY rounding, GATE_ALWAYS, FF_DELTABOT, and the
# position scale fixed in 0.2.2 (POS_MULT / 2^POS_FRAC = 0.256).
SERVO_FORMATS = Formats(pos_mult=4294967, pos_frac=24)
SERVO_ROUNDING = "HALF_AWAY"
SERVO_GATE = "always"

# Rig gain name -> Params field, for the fixed-point registers.
_FIXED = {
    "KP_I": ("kp", "kp_frac"),
    "KV_I": ("kv", "kv_frac"),
    "KI_I": ("ki", "ki_frac"),
    "KD_I": ("kd", "kd_frac"),
    "KVFF_I": ("kvff", "kvff_frac"),
    "KAFF_I": ("kaff", "kaff_frac"),
    "KPFF0_I": ("kpff0", "kpff0_frac"),
    "KPFF1_I": ("kpff1", "kpff1_frac"),
    "DT_I": ("dt", "dt_frac"),
    "DT_INV_I": ("dt_inv", "dt_inv_frac"),
}
# Plain integer registers.
_INTEGER = {
    "MAX_OUTPUT_I": "max_output",
    "MAX_INTEGRAL_I": "max_integral",
    "DIR_TOGGLE_I": "dir_toggle",
    "DO_VEL_DIFF_I": "do_vel_diff",
}


def params_from_gains(
    gains: dict[str, float], formats: Formats = SERVO_FORMATS
) -> Params:
    """
    The registers the PandA holds after janus writes 'gains' (a rig's
    [pid.gains], real values): each rounded onto its fixed-point grid.
    Gains the servo block does not have (K_TOT_I, PID_PERIOD_I) are ignored.
    """

    p = Params()
    for name, value in gains.items():
        if name in _FIXED:
            attr, frac = _FIXED[name]
            setattr(p, attr, round(float(value) * 2 ** getattr(formats, frac)))
        elif name in _INTEGER:
            setattr(p, _INTEGER[name], int(value))
    return p


class ServoPid:
    """
    SERVO_PID1 of the live image, one tick at a time: the rewrite's core with
    the deltabot feedforward computed alongside (as servo_pid.vhd wires it).
    Inputs are the block's: the encoder position in counts and the setpoint
    in its own unit (nm); the output is DAC counts.
    """

    def __init__(self, gains: dict[str, float], formats: Formats = SERVO_FORMATS):
        self.params = params_from_gains(gains, formats)
        self.pid = Pid(formats=formats, fixes=Fixes.rewrite(SERVO_ROUNDING, SERVO_GATE))
        self.ff = DeltabotFF(formats=formats, rounding=SERVO_ROUNDING)

    def reset(self) -> None:
        """INIT: clears the state; the next tick primes from its own inputs."""

        self.pid.reset()
        self.ff.reset()

    def tick(
        self, position: int, setpoint: int, enable: bool = True, held: int = 0
    ) -> int:
        ff = self.ff.tick(setpoint, self.params.dt_inv, self.params)
        return self.pid.tick(
            position, setpoint, self.params, enable=enable, held=held, ff=ff
        )
