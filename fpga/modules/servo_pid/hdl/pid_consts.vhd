--------------------------------------------------------------------------------
--  File:   pid_consts.vhd
--  Desc:   Formats and build choices of the PandA PID block (servo_pid).
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- PID constants
--
-- The original PandA PID's formats, so gains tuned for it carry over: the
-- fraction bits of each 32-bit parameter must equal its field's scale in
-- configs/servo_pid.block.ini and configs/servo_ff.block.ini
-- (scale = 2^-FRAC), which tb/pids/test_pid_config.py checks.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;

use work.panda_consts.all;
use work.num_utils.all;
use work.fp_utils.all;
use work.pid_types.all;
use work.pid_formats.all;
use work.pid_ff_types.all;

package pid_consts is
    -- The PID
    constant PID_DT_FRAC : natural := 25;
    constant PID_DT_INV_FRAC : natural := 9;
    constant PID_KP_FRAC : natural := 25;
    constant PID_KV_FRAC : natural := 25;
    constant PID_KI_FRAC : natural := 25;
    constant PID_KD_FRAC : natural := 25;
    constant PID_DES_FRAC : natural := 10;
    constant PID_INTEGRAL_HEADROOM : natural := 8;
    -- Counts to nm: round(0.256 * 2^24) / 2^24, -0.07 ppm. Brett's 8389 / 2^15
    -- is +46.7 ppm, which the setpoint (in nm) does not share: -23 nm on a
    -- 500 um hold. The extra multiplier bits shift straight back off, so no
    -- width changes.
    constant PID_POS_FRAC : natural := 24;
    constant PID_POS_MULT : positive := 4294967;
    constant PID_ROUNDING : round_mode := HALF_AWAY;
    constant PID_INTEGRAL_GATE : pid_gate := GATE_ALWAYS;

    -- Its feedforward: the deltabot's gains, and an external one's bus
    constant PID_FEEDFORWARD : pid_ff_kind := FF_DELTABOT; -- the reference PID's (janus)
    constant PID_KVFF_FRAC : natural := 25;
    constant PID_KAFF_FRAC : natural := 20;
    constant PID_KPFF0_FRAC : natural := 25;
    constant PID_KPFF1_FRAC : natural := 25;
    constant PID_FF_BUS_FRAC : natural := 8;

    -- The sum's binary point: the finest of every term's, as the original.
    constant PID_SUM_FRAC : natural := max_nat((
        PID_DT_FRAC, PID_DT_INV_FRAC, PID_KP_FRAC, PID_KV_FRAC, PID_KI_FRAC,
        PID_KD_FRAC, PID_KVFF_FRAC, PID_KAFF_FRAC, PID_KPFF0_FRAC,
        PID_KPFF1_FRAC
    ));

    -- Derived: the positions' width (the setpoint's, which a feedforward
    -- shares), the deltabot feedforward's format, the bus's shift onto the
    -- sum's grid and the feedforward term's width.
    constant PID_SET_W : positive := widths_of((
        dt_frac => PID_DT_FRAC,
        dt_inv_frac => PID_DT_INV_FRAC,
        kp_frac => PID_KP_FRAC,
        kv_frac => PID_KV_FRAC,
        ki_frac => PID_KI_FRAC,
        kd_frac => PID_KD_FRAC,
        pos_mult => PID_POS_MULT,
        pos_frac => PID_POS_FRAC,
        des_frac => PID_DES_FRAC,
        integral_headroom => PID_INTEGRAL_HEADROOM,
        sum_frac => PID_SUM_FRAC,
        ff_w => 1
    ), MASTER_CLK_HZ).ri;
    constant PID_DELTABOT : deltabot_format := (
        kvff_frac => PID_KVFF_FRAC,
        kaff_frac => PID_KAFF_FRAC,
        kpff0_frac => PID_KPFF0_FRAC,
        kpff1_frac => PID_KPFF1_FRAC,
        des_frac => PID_DES_FRAC,
        dt_inv_frac => PID_DT_INV_FRAC,
        sum_frac => PID_SUM_FRAC,
        set_w => PID_SET_W
    );
    constant PID_DELTABOT_W : positive :=
        deltabot_widths_of(PID_DELTABOT).term;
    constant PID_FF_BUS_SHIFT : natural := PID_SUM_FRAC - PID_FF_BUS_FRAC;
    constant PID_FF_W : positive := ff_term_width(
        PID_FEEDFORWARD, deltabot_widths_of(PID_DELTABOT), PID_FF_BUS_SHIFT
    );
    -- The PID's whole format, for its widths.
    constant PID_CORE_FORMAT : pid_format := (
        dt_frac => PID_DT_FRAC,
        dt_inv_frac => PID_DT_INV_FRAC,
        kp_frac => PID_KP_FRAC,
        kv_frac => PID_KV_FRAC,
        ki_frac => PID_KI_FRAC,
        kd_frac => PID_KD_FRAC,
        pos_mult => PID_POS_MULT,
        pos_frac => PID_POS_FRAC,
        des_frac => PID_DES_FRAC,
        integral_headroom => PID_INTEGRAL_HEADROOM,
        sum_frac => PID_SUM_FRAC,
        ff_w => PID_FF_W
    );
    -- The deltabot feedforward's gains' fraction bits, in its gain order.
    constant PID_DELTABOT_FRACS : integer_vector(0 to DELTABOT_GAINS - 1) :=
        (PID_KVFF_FRAC, PID_KAFF_FRAC, PID_KPFF0_FRAC, PID_KPFF1_FRAC);
end package pid_consts;
