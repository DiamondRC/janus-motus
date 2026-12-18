--------------------------------------------------------------------------------
--  File:   pid_formats.vhd
--  Desc:   The PID core's formats and every width, shift and timing derived
--          from them.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- PID formats
--
-- pid_core takes its formats as integer generics (PandA's wrapper sets them)
-- and gathers them into a pid_format; widths_of derives everything else once,
-- as tb/pids/pid_model.py's Widths does.
--
-- The widths keep the original PandA PID's: every 32-bit input times its
-- partner at full width, each term rounded to the sum's binary point. Its
-- derivative term carries an extra 2^DES_FRAC (its shift leaves out one
-- DES_FRAC), kept so the original's gains carry over.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.num_utils.all;
use work.fp_utils.all;
use work.mac_utils.all;
use work.pid_types.all;

package pid_formats is
    -- Fraction bits of each 32-bit input; the position's conversion
    -- (counts * pos_mult / 2^pos_frac is Q.des_frac nm); the sum's binary
    -- point, which a feedforward lands on too; the feedforward term's width.
    type pid_format is record
        dt_frac, dt_inv_frac : natural;
        kp_frac, kv_frac, ki_frac, kd_frac : natural;
        pos_mult : positive;
        pos_frac, des_frac : natural;
        integral_headroom : natural; -- integral bits above one step
        sum_frac : natural;
        ff_w : positive;
    end record;

    -- Measured timing, by division: dt = (2 N 2^dt_frac + clk) / 2 clk and
    -- dt_inv = (2 clk 2^dt_inv_frac + N) / 2 N, rounded half up, N the
    -- cycles between ticks.
    type pid_timing_widths is record
        period : positive;
        dt_num, dt_den, dti_num, dti_den : positive;
        -- The longer division, which a tick that misses the cache waits for.
        divide : positive;
    end record;

    type pid_widths is record
        -- Positions and their products
        pm_mul : positive; -- counts times pos_mult
        pm_shift : integer;
        ri : positive; -- positions and errors, Q.des_frac nm
        vel : positive; -- differences times dt_inv
        mul : positive; -- a gain times a position
        wide : positive; -- a gain times a velocity
        dt : positive; -- a gain times dt or dt_inv
        dt_mul : positive; -- that times an error

        -- Each term's rounding shift to Q.sum_frac, and its width
        p_shift, v_shift, i_shift, d_shift : integer;
        p, v, i_part, d : positive;
        i : positive; -- the integral
        max_i : positive; -- the integral's limit

        -- The sum of the terms and the feedforward, its whole units (the
        -- output before its limit), and the preload's arithmetic.
        sum, sum_int, preload : positive;

        -- The shared multiplier, and the edges from issuing a product to
        -- taking its result: the operand register, the lane, the capture.
        lane_a, lane_b, lane_acc, capture : positive;

        timing : pid_timing_widths;
    end record;

    function timing_widths_of(
        dt_frac, dt_inv_frac : natural; clk_hz : positive
    ) return pid_timing_widths;

    function widths_of(f : pid_format; clk_hz : positive) return pid_widths;

    -- What is wrong with these formats, or "" when nothing is.
    function format_problem(f : pid_format; w : pid_widths) return string;

    -- +-max_integral on the integral's grid.
    function integral_limit(v : signed; f : pid_format; w : pid_widths)
        return signed;

    -- Cycles from one axis' start to the next.
    function pid_axis_cycles(w : pid_widths) return natural;

    -- Cycles from an axis' start to its sum, by when it needs its
    -- feedforward term.
    function pid_to_sum_cycles(w : pid_widths) return natural;

    -- Cycles from the edge pid_core sees tick_i to valid_o, 'miss' when the
    -- tick's measured timing is not cached.
    function pid_tick_cycles(axes : positive; w : pid_widths; miss : boolean)
        return natural;
end package pid_formats;


package body pid_formats is

    function largest(v : integer_vector) return integer is
        variable n : integer := v(v'low);
    begin
        for k in v'range loop
            n := maximum(n, v(k));
        end loop;

        return n;
    end function;

    function timing_widths_of(
        dt_frac, dt_inv_frac : natural; clk_hz : positive
    ) return pid_timing_widths is
        constant CLK_W : positive := ceil_log2(clk_hz + 1);
        variable t : pid_timing_widths;
    begin
        t.period := PANDA_PORT_SIZE;
        t.dt_num := t.period + dt_frac + 2;
        t.dt_den := CLK_W + 1;
        t.dti_num := maximum(CLK_W + dt_inv_frac + 1, t.period) + 1;
        t.dti_den := t.period + 1;
        t.divide := maximum(t.dt_num, t.dti_num);

        return t;
    end function;

    function widths_of(f : pid_format; clk_hz : positive)
        return pid_widths is
        constant PORT_W : positive := PANDA_PORT_SIZE;
        -- The terms: proportional, velocity, integral, derivative and the
        -- feedforward; the sum's width allows their growth.
        constant SUM_TERMS : positive := 5;
        variable w : pid_widths;
    begin
        w.pm_mul := PORT_W + bits_for(f.pos_mult);
        w.pm_shift := f.pos_frac - f.des_frac;
        w.ri := w.pm_mul - w.pm_shift;
        w.vel := w.ri + PORT_W;
        w.mul := PORT_W + w.ri;
        w.wide := PORT_W + w.vel;
        w.dt := 2 * PORT_W;
        w.dt_mul := w.dt + w.ri;

        w.p_shift := f.kp_frac + f.des_frac - f.sum_frac;
        w.v_shift := f.kv_frac + f.dt_inv_frac + f.des_frac - f.sum_frac;
        w.i_shift := f.dt_frac + f.ki_frac + f.des_frac - f.sum_frac;
        w.d_shift := f.dt_inv_frac + f.kd_frac - f.sum_frac;

        w.p := w.mul - w.p_shift;
        w.v := w.wide - w.v_shift;
        w.i_part := w.dt_mul - w.i_shift;
        w.i := f.integral_headroom + w.i_part;
        w.max_i := PORT_W + f.sum_frac;
        w.d := w.dt_mul - w.d_shift;

        w.sum := ceil_log2(SUM_TERMS) + 1
            + largest(integer_vector'(w.p, w.v, w.i, w.d, f.ff_w));
        w.sum_int := w.sum - f.sum_frac;
        -- A held output on the sum's grid, less the sum, plus the integral.
        w.preload := maximum(PORT_W + 1 + f.sum_frac, w.sum) + 2;

        w.lane_a := maximum(w.vel, w.dt);
        w.lane_b := largest(
            integer_vector'(bits_for(f.pos_mult), PORT_W, w.ri)
        );
        w.lane_acc := w.lane_a + w.lane_b;
        w.capture := lane_result_cycles(w.lane_a, w.lane_b) + 2;

        w.timing := timing_widths_of(f.dt_frac, f.dt_inv_frac, clk_hz);

        return w;
    end function;

    function format_problem(f : pid_format; w : pid_widths) return string is
    begin
        if minimum(
            minimum(w.pm_shift, w.p_shift),
            minimum(minimum(w.v_shift, w.i_shift), w.d_shift)
        ) < 0 then
            return "a term has fewer fraction bits than the sum";
        end if;
        if PANDA_PORT_SIZE + f.des_frac > w.ri then
            return "a setpoint in Q.DES_FRAC must fit the position width";
        end if;
        if w.max_i > w.i then
            return "the integral limit must fit the integral";
        end if;

        return "";
    end function;

    function integral_limit(v : signed; f : pid_format; w : pid_widths)
        return signed is
    begin
        return shift_left(resize(non_negative(v), w.max_i), f.sum_frac);
    end function;

    function pid_axis_cycles(w : pid_widths) return natural is
    begin
        return PID_PRODUCTS + PID_GROUPS * w.capture + PID_STEPS;
    end function;

    function pid_to_sum_cycles(w : pid_widths) return natural is
    begin
        return PID_PRODUCTS + PID_GROUPS * w.capture + PID_TO_SUM_STEPS;
    end function;

    function pid_tick_cycles(axes : positive; w : pid_widths; miss : boolean)
        return natural is
        variable n : natural := PID_TICK_STEPS + axes * pid_axis_cycles(w);
    begin
        if miss then
            -- The divisions, their start and their result.
            n := n + w.timing.divide + 2;
        end if;

        return n;
    end function;

end package body pid_formats;
