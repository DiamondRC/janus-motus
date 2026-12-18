--------------------------------------------------------------------------------
--  File:   servo_pid.vhd
--  Desc:   The PandA PID block: one axis of pid_core and its feedforward.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Servo PID
--
-- The PandA block (configs/servo_pid.block.ini) around a one-axis pid_core,
-- its formats and build choices from pid_consts, its clock the board's
-- (panda_consts). Parameters arrive as 32-bit fields, a bit parameter in
-- bit 0; POSITION, SETPOINT and HELD from the position bus.
--
-- PID_FEEDFORWARD chooses the feedforward socket's occupant:
--   FF_NONE: nothing, the PID alone;
--   FF_DELTABOT: pid_ff(deltabot) on its own multiplier, its gains the
--   KVFF, KAFF, KPFF0 and KPFF1 fields;
--   FF_EXTERNAL: another block's term (servo_ff) from the FF field, at
--   PID_FF_BUS_FRAC fraction bits, in the tick FF_VALID pulses.
-- The fields an occupant does not use are left unconnected.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.global_subtypes.all;
use work.matrix_consts.all;
use work.pid_types.all;
use work.pid_formats.all;
use work.pid_ff_types.all;
use work.pid_consts.all;

entity servo_pid is
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset
        tick_i : in std_logic; -- Servo tick
        enable_i : in std_logic;

        position_i : in panda_port; -- Encoder counts
        setpoint_i : in panda_port; -- nm
        held_i : in panda_port; -- The output while disabled

        kp_i : in panda_port;
        kv_i : in panda_port;
        ki_i : in panda_port;
        kd_i : in panda_port;
        dt_i : in panda_port;
        dt_inv_i : in panda_port;
        max_integral_i : in panda_port;
        max_output_i : in panda_port;
        dir_toggle_i : in panda_port;
        do_vel_diff_i : in panda_port;
        dt_source_i : in panda_port;

        -- The deltabot feedforward's gains
        kvff_i : in panda_port;
        kaff_i : in panda_port;
        kpff0_i : in panda_port;
        kpff1_i : in panda_port;

        -- An external feedforward
        ff_i : in panda_port;
        ff_valid_i : in std_logic;

        output_o : out panda_port;
        valid_o : out std_logic;
        overrun_o : out std_logic
    );
end entity servo_pid;

architecture rtl of servo_pid is
    constant W : pid_widths := widths_of(PID_CORE_FORMAT, MASTER_CLK_HZ);

    signal position, setpoint, held, output : pid_words(0 to 0);
    signal kp, kv, ki, kd : pid_words(0 to 0);
    signal max_integral, max_output : pid_words(0 to 0);
    signal enable, dir_toggle, do_vel_diff : std_logic_vector(0 to 0);

    -- The feedforward socket
    signal ff : acc_array(0 to 0)(PID_FF_W - 1 downto 0);
    signal ff_valid : std_logic_vector(0 to 0);
    signal step : std_logic;
    signal set_s : pid_words(0 to 0);
    signal dt_inv : pid_word;

begin
    position(0) <= signed(position_i);
    setpoint(0) <= signed(setpoint_i);
    held(0) <= signed(held_i);
    kp(0) <= signed(kp_i);
    kv(0) <= signed(kv_i);
    ki(0) <= signed(ki_i);
    kd(0) <= signed(kd_i);
    max_integral(0) <= signed(max_integral_i);
    max_output(0) <= signed(max_output_i);
    enable(0) <= enable_i;
    dir_toggle(0) <= dir_toggle_i(0);
    do_vel_diff(0) <= do_vel_diff_i(0);
    output_o <= std_logic_vector(output(0));

    u_core : entity work.pid_core
        generic map (
            N_AXES => 1,
            DT_FRAC => PID_DT_FRAC,
            DT_INV_FRAC => PID_DT_INV_FRAC,
            KP_FRAC => PID_KP_FRAC,
            KV_FRAC => PID_KV_FRAC,
            KI_FRAC => PID_KI_FRAC,
            KD_FRAC => PID_KD_FRAC,
            POS_MULT => PID_POS_MULT,
            POS_FRAC => PID_POS_FRAC,
            DES_FRAC => PID_DES_FRAC,
            INTEGRAL_HEADROOM => PID_INTEGRAL_HEADROOM,
            SUM_FRAC => PID_SUM_FRAC,
            FF_W => PID_FF_W,
            ROUNDING => PID_ROUNDING,
            GATE => PID_INTEGRAL_GATE
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            tick_i => tick_i,
            pos_i => position,
            set_i => setpoint,
            enable_i => enable,
            held_i => held,
            kp_i => kp,
            kv_i => kv,
            ki_i => ki,
            kd_i => kd,
            max_integral_i => max_integral,
            max_output_i => max_output,
            dir_toggle_i => dir_toggle,
            do_vel_diff_i => do_vel_diff,
            dt_source_i => dt_source_i(0),
            dt_i => signed(dt_i),
            dt_inv_i => signed(dt_inv_i),
            ff_i => ff,
            ff_valid_i => ff_valid,
            step_o => step,
            set_o => set_s,
            dt_inv_o => dt_inv,
            out_o => output,
            valid_o => valid_o,
            busy_o => open,
            overrun_o => overrun_o
        );

    gen_ff : case PID_FEEDFORWARD generate
        when FF_NONE =>
            signal no_gains : pid_words(0 to 0) := (others => (others => '0'));
        begin
            u_ff : entity work.pid_ff(none)
                generic map (N_AXES => 1, GAINS => 1, FF_W => PID_FF_W)
                port map (
                    clk_i => clk_i,
                    init_i => init_i,
                    start_i => step,
                    set_i => set_s,
                    dt_inv_i => dt_inv,
                    gains_i => no_gains,
                    ff_o => ff,
                    valid_o => ff_valid
                );

        when FF_DELTABOT =>
            signal gains : pid_words(0 to DELTABOT_GAINS - 1);
        begin
            -- Its term is ready before the PID's sum needs it, so the PID
            -- never waits.
            assert 1 + deltabot_axis_cycles(deltabot_widths_of(PID_DELTABOT))
                <= pid_to_sum_cycles(W)
                report "servo_pid: the feedforward is slower than the PID"
                severity failure;

            gains(GAIN_KVFF) <= signed(kvff_i);
            gains(GAIN_KAFF) <= signed(kaff_i);
            gains(GAIN_KPFF0) <= signed(kpff0_i);
            gains(GAIN_KPFF1) <= signed(kpff1_i);

            u_ff : entity work.pid_ff(deltabot)
                generic map (
                    N_AXES => 1,
                    GAINS => DELTABOT_GAINS,
                    GAIN_FRAC => PID_DELTABOT_FRACS,
                    SET_W => PID_SET_W,
                    DES_FRAC => PID_DES_FRAC,
                    DT_INV_FRAC => PID_DT_INV_FRAC,
                    SUM_FRAC => PID_SUM_FRAC,
                    FF_W => PID_FF_W,
                    ROUNDING => PID_ROUNDING
                )
                port map (
                    clk_i => clk_i,
                    init_i => init_i,
                    start_i => step,
                    set_i => set_s,
                    dt_inv_i => dt_inv,
                    gains_i => gains,
                    ff_o => ff,
                    valid_o => ff_valid
                );

        -- The bus' term onto the sum's grid.
        when FF_EXTERNAL =>
            ff(0) <= shift_left(
                resize(signed(ff_i), PID_FF_W), PID_FF_BUS_SHIFT
            );
            ff_valid(0) <= ff_valid_i;
    end generate;

end architecture rtl;
