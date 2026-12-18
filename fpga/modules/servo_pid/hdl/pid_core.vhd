--------------------------------------------------------------------------------
--  File:   pid_core.vhd
--  Desc:   A PID for N axes on one shared wide multiplier.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- PID core
--
-- The PandA PID (src/pids/brett_pid) rebuilt on generics: the CK3M C
-- (PIDpositionalFF) is its reference, the original block its oracle, with
-- these deliberate changes:
--   every rescale rounds by ROUNDING,
--   GATE decides when the integral moves; anti-windup uses the last output,
--   both sides; the integral is clamped every tick,
--   dir_toggle applies after the output clamp,
--   differences saturate and the sum is exact,
--   init_i clears the stored samples, and the first tick after it takes its
--   own samples as the previous ones,
--   do_vel_diff_i takes the derivative of the measured position,
--   negative limits mean zero,
--   an external tick_i replaces the internal period counter,
--   the output scale k_tot is gone (the original's at 1.0),
--   the feedforward is a socket (pid_ff), its term an input.
--
-- Added: dt_source_i chooses dt and dt_inv from their parameters or measured
-- from the tick (pid_timing). And an axis whose enable_i is low outputs
-- held_i and preloads its integral so that its sum is held_i, making its
-- first enabled output continue from it.
--
-- Per axis, with error e = setpoint - position (Q.DES_FRAC nm), each term
-- rounded to Q.SUM_FRAC, the sum's grid in output units:
--   kp*e - kv*vel + integral + kd*dt_inv*de + ff_i,
-- vel the position's difference times dt_inv and integral += ki*dt*e
-- (clamped to +-max_integral), then the sum rounded to whole units and
-- clamped to +-max_output.
--
-- Positions arrive in 256 pm counts, scaled to nm by POS_MULT/2^POS_FRAC.
-- Every 32-bit input has FRAC fraction bits, set to match the PandA scales.
--
-- tick_i samples the positions, setpoints, enables and held outputs; with
-- the tick's timing, step_o pulses and set_o and dt_inv_o carry the setpoints
-- and dt_inv a feedforward needs. The axes are worked in turn, each product
-- issued to one mac_lane, sized for the widest, and taken back a fixed
-- number of edges later; an axis waits at its sum for ff_valid_i. valid_o
-- pulses with every axis out; a tick while busy is dropped with an
-- overrun_o pulse. The parameters are read during the tick, so they must not
-- change within one.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.fp_utils.all;
use work.cost_utils.all;
use work.matrix_consts.all;
use work.mac_utils.all;
use work.pid_types.all;
use work.pid_formats.all;

entity pid_core is
    generic (
        N_AXES : positive := 1;

        -- Fraction bits of the 32-bit inputs
        DT_FRAC : natural := 25;
        DT_INV_FRAC : natural := 9;
        KP_FRAC : natural := 25;
        KV_FRAC : natural := 25;
        KI_FRAC : natural := 25;
        KD_FRAC : natural := 25;

        -- Position: counts * POS_MULT / 2^POS_FRAC is Q.DES_FRAC nm.
        POS_MULT : positive := 8389;
        POS_FRAC : natural := 15;
        DES_FRAC : natural := 10;

        INTEGRAL_HEADROOM : natural := 8; -- Integral bits above one step
        SUM_FRAC : natural := 25; -- The sum's, and ff_i's, binary point
        FF_W : positive := 1; -- ff_i's width
        ROUNDING : round_mode := HALF_AWAY;
        GATE : pid_gate := GATE_ALWAYS;
        CLK_HZ : positive := MASTER_CLK_HZ -- For the measured dt
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset
        tick_i : in std_logic; -- Servo tick

        pos_i : in pid_words(0 to N_AXES - 1); -- encoder counts
        set_i : in pid_words(0 to N_AXES - 1); -- nm

        -- Takeover: a disabled axis outputs held_i.
        enable_i : in std_logic_vector(0 to N_AXES - 1);
        held_i : in pid_words(0 to N_AXES - 1);

        -- Per-axis parameters
        kp_i : in pid_words(0 to N_AXES - 1);
        kv_i : in pid_words(0 to N_AXES - 1);
        ki_i : in pid_words(0 to N_AXES - 1);
        kd_i : in pid_words(0 to N_AXES - 1);
        max_integral_i : in pid_words(0 to N_AXES - 1);
        max_output_i : in pid_words(0 to N_AXES - 1);
        dir_toggle_i : in std_logic_vector(0 to N_AXES - 1);
        do_vel_diff_i : in std_logic_vector(0 to N_AXES - 1);

        -- Shared timing: '1' measures it from the ticks.
        dt_source_i : in std_logic;
        dt_i : in pid_word;
        dt_inv_i : in pid_word;

        -- The feedforward socket
        ff_i : in acc_array(0 to N_AXES - 1)(FF_W - 1 downto 0);
        ff_valid_i : in std_logic_vector(0 to N_AXES - 1);
        step_o : out std_logic := '0';
        set_o : out pid_words(0 to N_AXES - 1);
        dt_inv_o : out pid_word;

        out_o : out pid_words(0 to N_AXES - 1) := (others => (others => '0'));
        valid_o : out std_logic := '0';
        busy_o : out std_logic;
        overrun_o : out std_logic := '0'
    );
end entity pid_core;

architecture rtl of pid_core is
    constant PORT_W : positive := PANDA_PORT_SIZE;
    constant F : pid_format := (
        dt_frac => DT_FRAC,
        dt_inv_frac => DT_INV_FRAC,
        kp_frac => KP_FRAC,
        kv_frac => KV_FRAC,
        ki_frac => KI_FRAC,
        kd_frac => KD_FRAC,
        pos_mult => POS_MULT,
        pos_frac => POS_FRAC,
        des_frac => DES_FRAC,
        integral_headroom => INTEGRAL_HEADROOM,
        sum_frac => SUM_FRAC,
        ff_w => FF_W
    );
    -- Every width and shift (pid_formats).
    constant W : pid_widths := widths_of(F, CLK_HZ);
    -- The sum's partial sums: two pairs of terms, then the feedforward.
    constant PARTIALS : positive := 3;

    -- FSM
    signal state : pid_state := S_IDLE;
    signal grp : pid_group := GRP_POSITION;
    signal idx : natural range 0 to LONGEST_GROUP - 1 := 0;
    signal axis : natural range 0 to N_AXES - 1 := 0;
    signal primed : std_logic := '0';
    signal accept : std_logic;

    -- Timing
    signal dt_r, dt_inv_r : pid_word;
    signal timing_valid : std_logic;

    -- Lane and its result tags
    type tag_pipe is array (1 to W.capture) of pid_op;
    signal tags : tag_pipe := (others => OP_NONE);
    signal lasts : std_logic_vector(1 to W.capture) := (others => '0');
    signal lane_a : signed(W.lane_a - 1 downto 0) := (others => '0');
    signal lane_b : signed(W.lane_b - 1 downto 0) := (others => '0');
    signal lane_en : std_logic := '0';
    signal lane_acc : signed(W.lane_acc - 1 downto 0);

    -- Samples and per-axis state
    signal pos_s, set_s, held_s : pid_words(0 to N_AXES - 1) :=
        (others => (others => '0'));
    signal en_s : std_logic_vector(0 to N_AXES - 1) := (others => '1');
    signal ff_seen : std_logic_vector(0 to N_AXES - 1) := (others => '0');
    signal pos_store, set_store, prev_err : acc_array(0 to N_AXES - 1)
        (W.ri - 1 downto 0) := (others => (others => '0'));
    signal integral : acc_array(0 to N_AXES - 1)(W.i - 1 downto 0) :=
        (others => (others => '0'));
    signal inside : std_logic_vector(0 to N_AXES - 1) := (others => '1');

    -- The working axis
    signal ri, set_new, pos_err, dpos, dset, d_err :
        signed(W.ri - 1 downto 0) := (others => '0');
    signal pm_r : signed(W.pm_mul - 1 downto 0) := (others => '0');
    signal vel_r : signed(W.vel - 1 downto 0) := (others => '0');
    signal pmul_r : signed(W.mul - 1 downto 0) := (others => '0');
    signal imdt_r, dmdt_r : signed(W.dt - 1 downto 0) := (others => '0');
    signal vmul_r : signed(W.wide - 1 downto 0) := (others => '0');
    signal imer_r, dmer_r : signed(W.dt_mul - 1 downto 0) := (others => '0');

    -- Terms and the sum
    signal p_t : signed(W.p - 1 downto 0) := (others => '0');
    signal v_t : signed(W.v - 1 downto 0) := (others => '0');
    signal i_part : signed(W.i_part - 1 downto 0) := (others => '0');
    signal d_t : signed(W.d - 1 downto 0) := (others => '0');
    signal sums : acc_array(0 to PARTIALS - 1)(W.sum - 1 downto 0) :=
        (others => (others => '0'));
    signal total : signed(W.sum - 1 downto 0) := (others => '0');
    signal sum_int : signed(W.sum_int - 1 downto 0) := (others => '0');

begin
    assert format_problem(F, W) = ""
        report "pid_core: " & format_problem(F, W) severity failure;
    assert false
        report cost_line(
            "pid_core (worst: timing measured anew)",
            pid_tick_cycles(N_AXES, W, true),
            lane_cells(W.lane_a, W.lane_b), 0
        )
        severity note;

    accept <= tick_i when state = S_IDLE and init_i = '0' else '0';
    busy_o <= '0' when state = S_IDLE else '1';
    set_o <= set_s;
    dt_inv_o <= dt_inv_r;

    u_timing : entity work.pid_timing
        generic map (
            DT_FRAC => DT_FRAC, DT_INV_FRAC => DT_INV_FRAC, CLK_HZ => CLK_HZ
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => accept,
            measure_i => dt_source_i,
            dt_i => dt_i,
            dt_inv_i => dt_inv_i,
            dt_o => dt_r,
            dt_inv_o => dt_inv_r,
            valid_o => timing_valid
        );

    u_lane : entity work.mac_lane
        generic map (A_W => W.lane_a, B_W => W.lane_b, ACC_W => W.lane_acc)
        port map (
            clk_i => clk_i,
            init_i => init_i,
            a_i => lane_a,
            b_i => lane_b,
            load_i => '1',
            en_i => lane_en,
            acc_o => lane_acc
        );

    process(clk_i)
        variable op : pid_op;
        variable a : signed(W.lane_a - 1 downto 0);
        variable b : signed(W.lane_b - 1 downto 0);
        variable pe : signed(W.ri - 1 downto 0);
        variable moving, allow : boolean;
        variable limit : signed(W.max_i - 1 downto 0);
        variable next_int : signed(W.i - 1 downto 0);
        variable max_out, clamped : signed(W.sum_int - 1 downto 0);
        variable preload : signed(W.preload - 1 downto 0);

        procedure begin_axis(k : natural) is
        begin
            axis <= k;
            grp <= GRP_POSITION;
            idx <= 0;
            state <= S_ISSUE;
        end procedure;

        -- Keep this axis' samples, then the next axis or the end.
        procedure finish_axis is
        begin
            pos_store(axis) <= ri;
            set_store(axis) <= set_new;
            prev_err(axis) <= pos_err;
            if axis = N_AXES - 1 then
                state <= S_DONE;
            else
                begin_axis(axis + 1);
            end if;
        end procedure;
    begin
        if rising_edge(clk_i) then
            valid_o <= '0';
            overrun_o <= '0';
            step_o <= '0';
            lane_en <= '0';
            tags(1) <= OP_NONE;
            lasts(1) <= '0';
            ff_seen <= ff_seen or ff_valid_i;

            for k in 2 to W.capture loop
                tags(k) <= tags(k - 1);
                lasts(k) <= lasts(k - 1);
            end loop;

            -- Take each product as it leaves the lane.
            case tags(W.capture) is
                when OP_PM => pm_r <= resize(lane_acc, W.pm_mul);
                when OP_VEL => vel_r <= resize(lane_acc, W.vel);
                when OP_PMUL => pmul_r <= resize(lane_acc, W.mul);
                when OP_IMDT => imdt_r <= resize(lane_acc, W.dt);
                when OP_DMDT => dmdt_r <= resize(lane_acc, W.dt);
                when OP_VMUL => vmul_r <= resize(lane_acc, W.wide);
                when OP_IMER => imer_r <= resize(lane_acc, W.dt_mul);
                when OP_DMER => dmer_r <= resize(lane_acc, W.dt_mul);
                when OP_NONE => null;
            end case;

            if init_i = '1' then
                state <= S_IDLE;
                primed <= '0';
                pos_store <= (others => (others => '0'));
                set_store <= (others => (others => '0'));
                prev_err <= (others => (others => '0'));
                integral <= (others => (others => '0'));
                inside <= (others => '1');
                out_o <= (others => (others => '0'));
                tags <= (others => OP_NONE);
                lasts <= (others => '0');
            else
                if tick_i = '1' and state /= S_IDLE then
                    overrun_o <= '1';
                end if;

                case state is
                    when S_IDLE =>
                        if accept = '1' then
                            pos_s <= pos_i;
                            set_s <= set_i;
                            held_s <= held_i;
                            en_s <= enable_i;
                            ff_seen <= (others => '0');
                            state <= S_START;
                        end if;

                    -- The tick's timing, then the axes and the feedforward.
                    when S_START =>
                        if timing_valid = '1' then
                            step_o <= '1';
                            begin_axis(0);
                        end if;

                    -- One product a cycle into the lane.
                    when S_ISSUE =>
                        op := group_op(grp, idx);
                        case op is
                            when OP_PM =>
                                a := resize(pos_s(axis), W.lane_a);
                                b := to_signed(POS_MULT, W.lane_b);
                            when OP_VEL =>
                                a := resize(dpos, W.lane_a);
                                b := resize(dt_inv_r, W.lane_b);
                            when OP_PMUL =>
                                a := resize(pos_err, W.lane_a);
                                b := resize(kp_i(axis), W.lane_b);
                            when OP_IMDT =>
                                a := resize(dt_r, W.lane_a);
                                b := resize(ki_i(axis), W.lane_b);
                            when OP_DMDT =>
                                a := resize(dt_inv_r, W.lane_a);
                                b := resize(kd_i(axis), W.lane_b);
                            when OP_VMUL =>
                                a := resize(vel_r, W.lane_a);
                                b := resize(kv_i(axis), W.lane_b);
                            when OP_IMER =>
                                a := resize(imdt_r, W.lane_a);
                                b := resize(pos_err, W.lane_b);
                            when others =>
                                a := resize(dmdt_r, W.lane_a);
                                b := resize(d_err, W.lane_b);
                        end case;
                        lane_a <= a;
                        lane_b <= b;
                        lane_en <= '1';
                        tags(1) <= op;
                        if idx = group_len(grp) - 1 then
                            lasts(1) <= '1';
                            idx <= 0;
                            state <= S_WAIT;
                        else
                            idx <= idx + 1;
                        end if;

                    -- Until the group's last product is taken.
                    when S_WAIT =>
                        if lasts(W.capture) = '1' then
                            case grp is
                                when GRP_POSITION => state <= S_POSITION;
                                when GRP_FIRST =>
                                    grp <= GRP_SECOND;
                                    state <= S_ISSUE;
                                when GRP_SECOND => state <= S_ROUND;
                            end case;
                        end if;

                    when S_POSITION =>
                        ri <= rescale(pm_r, W.pm_shift, W.ri, ROUNDING);
                        set_new <= shift_left(
                            resize(set_s(axis), W.ri), DES_FRAC
                        );
                        state <= S_DIFFERENCES;

                    -- The first tick after init_i takes its own samples as
                    -- the previous ones.
                    when S_DIFFERENCES =>
                        pe := saturate(
                            resize(set_new, W.ri + 1) - resize(ri, W.ri + 1),
                            W.ri
                        );
                        pos_err <= pe;
                        if primed = '0' then
                            dpos <= (others => '0');
                            dset <= (others => '0');
                            d_err <= (others => '0');
                        else
                            dpos <= saturate(
                                resize(ri, W.ri + 1)
                                    - resize(pos_store(axis), W.ri + 1),
                                W.ri
                            );
                            dset <= saturate(
                                resize(set_new, W.ri + 1)
                                    - resize(set_store(axis), W.ri + 1),
                                W.ri
                            );
                            if do_vel_diff_i(axis) = '1' then
                                d_err <= saturate(
                                    resize(pos_store(axis), W.ri + 1)
                                        - resize(ri, W.ri + 1),
                                    W.ri
                                );
                            else
                                d_err <= saturate(
                                    resize(pe, W.ri + 1)
                                        - resize(prev_err(axis), W.ri + 1),
                                    W.ri
                                );
                            end if;
                        end if;
                        grp <= GRP_FIRST;
                        state <= S_ISSUE;

                    when S_ROUND =>
                        p_t <= rescale(pmul_r, W.p_shift, W.p, ROUNDING);
                        v_t <= -rescale(vmul_r, W.v_shift, W.v, ROUNDING);
                        i_part <= rescale(
                            imer_r, W.i_shift, W.i_part, ROUNDING
                        );
                        d_t <= rescale(dmer_r, W.d_shift, W.d, ROUNDING);
                        state <= S_INTEGRAL;

                    -- Gated by GATE and the last output, clamped every tick.
                    -- The setpoint moves when its velocity, its difference
                    -- times dt_inv, is not zero.
                    when S_INTEGRAL =>
                        moving := dset /= 0 and dt_inv_r /= 0;
                        case GATE is
                            when GATE_ALWAYS => allow := true;
                            when GATE_MOVING => allow := moving;
                            when GATE_STILL => allow := not moving;
                        end case;
                        allow := allow and inside(axis) = '1';
                        next_int := integral(axis);
                        if allow then
                            next_int := next_int + resize(i_part, W.i);
                        end if;
                        limit := integral_limit(max_integral_i(axis), F, W);
                        if next_int > limit then
                            next_int := resize(limit, W.i);
                        elsif next_int < -limit then
                            next_int := resize(-limit, W.i);
                        end if;
                        integral(axis) <= next_int;
                        state <= S_SUM_PAIRS;

                    -- The exact sum, once the axis' feedforward is in.
                    when S_SUM_PAIRS =>
                        if ff_seen(axis) = '1' or ff_valid_i(axis) = '1' then
                            sums(0) <= resize(p_t, W.sum)
                                + resize(v_t, W.sum);
                            sums(1) <= resize(integral(axis), W.sum)
                                + resize(d_t, W.sum);
                            sums(2) <= resize(ff_i(axis), W.sum);
                            state <= S_SUM_HALVES;
                        end if;

                    when S_SUM_HALVES =>
                        sums(0) <= sums(0) + sums(1);
                        sums(1) <= sums(2);
                        state <= S_SUM;

                    when S_SUM =>
                        total <= sums(0) + sums(1);
                        if en_s(axis) = '1' then
                            state <= S_SUM_INT;
                        else
                            state <= S_PRELOAD;
                        end if;

                    -- Disabled: the integral that makes the sum held.
                    when S_PRELOAD =>
                        preload := shift_left(
                            resize(held_s(axis), W.preload), SUM_FRAC
                        ) - resize(total, W.preload)
                            + resize(integral(axis), W.preload);
                        limit := integral_limit(max_integral_i(axis), F, W);
                        if preload > limit then
                            preload := resize(limit, W.preload);
                        elsif preload < -limit then
                            preload := resize(-limit, W.preload);
                        end if;
                        integral(axis) <= resize(preload, W.i);
                        state <= S_HOLD;

                    when S_HOLD =>
                        out_o(axis) <= held_s(axis);
                        inside(axis) <= '1';
                        finish_axis;

                    when S_SUM_INT =>
                        sum_int <= rescale(
                            total, SUM_FRAC, W.sum_int, ROUNDING
                        );
                        state <= S_OUTPUT;

                    -- Clamp, then the direction, then the next axis.
                    when S_OUTPUT =>
                        max_out := resize(
                            non_negative(max_output_i(axis)), W.sum_int
                        );
                        if sum_int > max_out then
                            clamped := max_out;
                        elsif sum_int < -max_out then
                            clamped := -max_out;
                        else
                            clamped := sum_int;
                        end if;
                        if dir_toggle_i(axis) = '1' then
                            out_o(axis) <= resize(-clamped, PORT_W);
                        else
                            out_o(axis) <= resize(clamped, PORT_W);
                        end if;
                        if sum_int < max_out and sum_int > -max_out then
                            inside(axis) <= '1';
                        else
                            inside(axis) <= '0';
                        end if;
                        finish_axis;

                    when S_DONE =>
                        primed <= '1';
                        valid_o <= '1';
                        state <= S_IDLE;
                end case;
            end if;
        end if;
    end process;

end architecture rtl;
