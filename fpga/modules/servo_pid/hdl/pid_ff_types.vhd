--------------------------------------------------------------------------------
--  File:   pid_ff_types.vhd
--  Desc:   The PID's feedforward socket: its kinds, and the deltabot
--          feedforward's formats, widths, products and timing.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Feedforward socket
--
-- A feedforward sees only what a separate PandA block could: per tick, the
-- setpoints and dt_inv, its own gains and its own history. It gives each
-- axis a term on the PID's sum grid (output units, Q.sum_frac), with a
-- pulse when that axis' term is ready; pid_core adds it to the sum.
--
-- Kinds (servo_pid's G_FEEDFORWARD): none; the deltabot stage's, from its
-- original C,
--   kvff*vdes + kaff*dvdes + kpff1*set + kpff0*|set|*set
-- (vdes the setpoint's difference times dt_inv, dvdes its difference), on
-- its own multiplier; or external, another block's term from the position
-- bus at FF_BUS_FRAC fraction bits. The squared term carries an extra
-- 2^des_frac (its shift leaves out one des_frac), kept so the original's
-- gains carry over.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.num_utils.all;
use work.mac_utils.all;

package pid_ff_types is
    type pid_ff_kind is (FF_NONE, FF_DELTABOT, FF_EXTERNAL);

    -- The deltabot feedforward's gains, per axis, in this order.
    constant DELTABOT_GAINS : positive := 4;
    constant GAIN_KVFF : natural := 0;
    constant GAIN_KAFF : natural := 1;
    constant GAIN_KPFF0 : natural := 2;
    constant GAIN_KPFF1 : natural := 3;

    -- The deltabot feedforward's formats: its gains' fraction bits, the
    -- setpoint's (Q.des_frac nm, in set_w bits as the PID's positions) and
    -- dt_inv's, and the sum's binary point it lands on.
    type deltabot_format is record
        kvff_frac, kaff_frac, kpff0_frac, kpff1_frac : natural;
        des_frac, dt_inv_frac, sum_frac : natural;
        set_w : positive;
    end record;

    type deltabot_widths is record
        vel : positive; -- the setpoint's differences times dt_inv
        mul : positive; -- a gain times the setpoint
        wide : positive; -- a gain times a velocity
        p0_mul : positive; -- the squared term's product
        vff_shift, a_shift, p1_shift, p0_shift : integer;
        vff, a, p1, p0 : positive;
        term : positive; -- their sum
        lane_a, lane_b, lane_acc, capture : positive;
    end record;

    function deltabot_widths_of(f : deltabot_format) return deltabot_widths;

    -- The deltabot feedforward's products, in two groups as pid_core's.
    type ff_op is (
        FOP_NONE,
        FOP_VDES, FOP_P1, FOP_P0A, -- the setpoint's velocity and gains
        FOP_VFFM, FOP_AMUL, FOP_P0M -- the gains on those
    );
    type ff_op_list is array (natural range <>) of ff_op;
    type ff_group is (FGRP_FIRST, FGRP_SECOND);
    constant FF_FIRST_OPS : ff_op_list := (FOP_VDES, FOP_P1, FOP_P0A);
    constant FF_SECOND_OPS : ff_op_list := (FOP_VFFM, FOP_AMUL, FOP_P0M);
    function ff_group_op(g : ff_group; k : natural) return ff_op;
    constant FF_GROUP_LEN : positive := FF_FIRST_OPS'length;

    type ff_state is (
        F_IDLE, F_DIFFERENCE, F_ISSUE, F_WAIT, F_ACCELERATION, F_ROUND, F_SUM
    );

    -- Per axis: products, the groups that wait for them, and the
    -- single-cycle steps between them.
    constant FF_PRODUCTS : natural :=
        FF_FIRST_OPS'length + FF_SECOND_OPS'length;
    constant FF_GROUPS : natural := 2;
    constant FF_STEPS : natural := 4;
    function deltabot_axis_cycles(w : deltabot_widths) return natural;

    -- The width of a kind's term on the sum's grid; 'bus_shift' is the sum's
    -- fraction bits less the bus's.
    function ff_term_width(
        kind : pid_ff_kind; w : deltabot_widths; bus_shift : natural
    ) return positive;
end package pid_ff_types;


package body pid_ff_types is

    function deltabot_widths_of(f : deltabot_format)
        return deltabot_widths is
        constant PORT_W : positive := PANDA_PORT_SIZE;
        -- Its four terms; the sum's width allows their growth.
        constant TERMS : positive := 4;
        variable w : deltabot_widths;
    begin
        w.vel := f.set_w + PORT_W;
        w.mul := PORT_W + f.set_w;
        w.wide := PORT_W + w.vel;
        w.p0_mul := PORT_W + 2 * f.set_w;

        w.vff_shift := f.kvff_frac + f.dt_inv_frac + f.des_frac - f.sum_frac;
        w.a_shift := f.des_frac + f.kaff_frac + f.dt_inv_frac - f.sum_frac;
        w.p1_shift := f.kpff1_frac + f.des_frac - f.sum_frac;
        w.p0_shift := f.kpff0_frac + f.des_frac - f.sum_frac;

        w.vff := w.wide - w.vff_shift;
        w.a := w.wide - w.a_shift;
        w.p1 := w.mul - w.p1_shift;
        -- The original keeps the squared term at its product's width.
        w.p0 := w.p0_mul;
        w.term := ceil_log2(TERMS) + 1
            + maximum(maximum(w.vff, w.a), maximum(w.p1, w.p0));

        w.lane_a := maximum(w.vel, w.mul);
        w.lane_b := maximum(PORT_W, f.set_w);
        w.lane_acc := w.lane_a + w.lane_b;
        w.capture := lane_result_cycles(w.lane_a, w.lane_b) + 2;

        return w;
    end function;

    function ff_group_op(g : ff_group; k : natural) return ff_op is
    begin
        case g is
            when FGRP_FIRST => return FF_FIRST_OPS(k);
            when FGRP_SECOND => return FF_SECOND_OPS(k);
        end case;
    end function;

    function deltabot_axis_cycles(w : deltabot_widths) return natural is
    begin
        return FF_PRODUCTS + FF_GROUPS * w.capture + FF_STEPS;
    end function;

    function ff_term_width(
        kind : pid_ff_kind; w : deltabot_widths; bus_shift : natural
    ) return positive is
    begin
        case kind is
            when FF_NONE => return 1;
            when FF_DELTABOT => return w.term;
            when FF_EXTERNAL => return PANDA_PORT_SIZE + bus_shift;
        end case;
    end function;

end package body pid_ff_types;
