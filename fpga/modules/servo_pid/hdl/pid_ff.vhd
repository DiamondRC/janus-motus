--------------------------------------------------------------------------------
--  File:   pid_ff.vhd
--  Desc:   The PID's feedforward socket: one entity, an architecture per
--          feedforward.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Feedforward
--
-- The socket's contract (pid_ff_types): start_i marks a tick whose setpoints
-- (set_i, nm) and dt_inv_i hold until the next; ff_o(k) is axis k's term on
-- the sum's grid (Q.SUM_FRAC, FF_W bits), valid from its valid_o(k) pulse
-- until the next tick. gains_i holds GAINS words per axis, axis k's from
-- k * GAINS, gain g with GAIN_FRAC(g) fraction bits.
--
-- Architectures:
--   none: no feedforward, every term zero and always valid;
--   deltabot: the deltabot stage's (pid_ff_types), GAINS = DELTABOT_GAINS,
--   on its own mac_lane, the axes in turn.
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
use work.pid_ff_types.all;

entity pid_ff is
    generic (
        N_AXES : positive := 1;
        GAINS : positive := DELTABOT_GAINS; -- per axis
        GAIN_FRAC : integer_vector := (25, 20, 25, 25);
        SET_W : positive := 42; -- the PID's position width
        DES_FRAC : natural := 10;
        DT_INV_FRAC : natural := 9;
        SUM_FRAC : natural := 25;
        FF_W : positive := 1;
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        set_i : in pid_words(0 to N_AXES - 1);
        dt_inv_i : in pid_word;
        gains_i : in pid_words(0 to N_AXES * GAINS - 1);

        ff_o : out acc_array(0 to N_AXES - 1)(FF_W - 1 downto 0);
        valid_o : out std_logic_vector(0 to N_AXES - 1)
    );
end entity pid_ff;


architecture none of pid_ff is
begin
    ff_o <= (others => (others => '0'));
    valid_o <= (others => '1');
end architecture none;


architecture deltabot of pid_ff is
    constant PORT_W : positive := PANDA_PORT_SIZE;
    constant F : deltabot_format := (
        kvff_frac => GAIN_FRAC(GAIN_FRAC'low + GAIN_KVFF),
        kaff_frac => GAIN_FRAC(GAIN_FRAC'low + GAIN_KAFF),
        kpff0_frac => GAIN_FRAC(GAIN_FRAC'low + GAIN_KPFF0),
        kpff1_frac => GAIN_FRAC(GAIN_FRAC'low + GAIN_KPFF1),
        des_frac => DES_FRAC,
        dt_inv_frac => DT_INV_FRAC,
        sum_frac => SUM_FRAC,
        set_w => SET_W
    );
    constant W : deltabot_widths := deltabot_widths_of(F);

    -- FSM
    signal state : ff_state := F_IDLE;
    signal grp : ff_group := FGRP_FIRST;
    signal idx : natural range 0 to FF_GROUP_LEN - 1 := 0;
    signal axis : natural range 0 to N_AXES - 1 := 0;
    signal primed : std_logic := '0';

    -- Lane and its result tags
    type tag_pipe is array (1 to W.capture) of ff_op;
    signal tags : tag_pipe := (others => FOP_NONE);
    signal lasts : std_logic_vector(1 to W.capture) := (others => '0');
    signal lane_a : signed(W.lane_a - 1 downto 0) := (others => '0');
    signal lane_b : signed(W.lane_b - 1 downto 0) := (others => '0');
    signal lane_en : std_logic := '0';
    signal lane_acc : signed(W.lane_acc - 1 downto 0);

    -- The tick's samples and each axis' history
    signal set_s : pid_words(0 to N_AXES - 1) := (others => (others => '0'));
    signal dt_inv_s : pid_word := (others => '0');
    signal set_store : acc_array(0 to N_AXES - 1)(SET_W - 1 downto 0) :=
        (others => (others => '0'));
    signal prev_v_des : acc_array(0 to N_AXES - 1)(W.vel - 1 downto 0) :=
        (others => (others => '0'));

    -- The working axis
    signal set_new, abs_set, dset : signed(SET_W - 1 downto 0) :=
        (others => '0');
    signal a_sub : signed(W.vel - 1 downto 0) := (others => '0');
    signal vdes_r : signed(W.vel - 1 downto 0) := (others => '0');
    signal p1_r, p0a_r : signed(W.mul - 1 downto 0) := (others => '0');
    signal vffm_r, amul_r : signed(W.wide - 1 downto 0) := (others => '0');
    signal p0m_r : signed(W.p0_mul - 1 downto 0) := (others => '0');
    signal vff_t : signed(W.vff - 1 downto 0) := (others => '0');
    signal a_t : signed(W.a - 1 downto 0) := (others => '0');
    signal p1_t : signed(W.p1 - 1 downto 0) := (others => '0');
    signal p0_t : signed(W.p0 - 1 downto 0) := (others => '0');

    -- Axis 'k''s gain 'g'.
    function gain(g : pid_words; k, n : natural) return pid_word is
    begin
        return g(g'low + k * GAINS + n);
    end function;

begin
    assert GAINS = DELTABOT_GAINS and GAIN_FRAC'length = DELTABOT_GAINS
        report "pid_ff(deltabot): needs its four gains and their fractions"
        severity failure;
    assert minimum(
        minimum(W.vff_shift, W.a_shift), minimum(W.p1_shift, W.p0_shift)
    ) >= 0
        report "pid_ff(deltabot): a term has fewer fraction bits than the sum"
        severity failure;
    assert FF_W >= W.term
        report "pid_ff(deltabot): FF_W must hold its term" severity failure;
    assert false
        report cost_line(
            "pid_ff(deltabot)", N_AXES * deltabot_axis_cycles(W),
            lane_cells(W.lane_a, W.lane_b), 0
        )
        severity note;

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
        variable op : ff_op;
        variable a : signed(W.lane_a - 1 downto 0);
        variable b : signed(W.lane_b - 1 downto 0);
    begin
        if rising_edge(clk_i) then
            valid_o <= (others => '0');
            lane_en <= '0';
            tags(1) <= FOP_NONE;
            lasts(1) <= '0';

            for k in 2 to W.capture loop
                tags(k) <= tags(k - 1);
                lasts(k) <= lasts(k - 1);
            end loop;

            -- Take each product as it leaves the lane.
            case tags(W.capture) is
                when FOP_VDES => vdes_r <= resize(lane_acc, W.vel);
                when FOP_P1 => p1_r <= resize(lane_acc, W.mul);
                when FOP_P0A => p0a_r <= resize(lane_acc, W.mul);
                when FOP_VFFM => vffm_r <= resize(lane_acc, W.wide);
                when FOP_AMUL => amul_r <= resize(lane_acc, W.wide);
                when FOP_P0M => p0m_r <= resize(lane_acc, W.p0_mul);
                when FOP_NONE => null;
            end case;

            if init_i = '1' then
                state <= F_IDLE;
                primed <= '0';
                set_store <= (others => (others => '0'));
                prev_v_des <= (others => (others => '0'));
                tags <= (others => FOP_NONE);
                lasts <= (others => '0');
            else
                case state is
                    when F_IDLE =>
                        if start_i = '1' then
                            set_s <= set_i;
                            dt_inv_s <= dt_inv_i;
                            axis <= 0;
                            state <= F_DIFFERENCE;
                        end if;

                    -- The first tick after init_i takes its own samples as
                    -- the previous ones.
                    when F_DIFFERENCE =>
                        set_new <= shift_left(
                            resize(set_s(axis), SET_W), DES_FRAC
                        );
                        abs_set <= saturate(
                            abs(shift_left(
                                resize(set_s(axis), SET_W + 1), DES_FRAC
                            )),
                            SET_W
                        );
                        if primed = '0' then
                            dset <= (others => '0');
                        else
                            dset <= saturate(
                                shift_left(
                                    resize(set_s(axis), SET_W + 1), DES_FRAC
                                ) - resize(set_store(axis), SET_W + 1),
                                SET_W
                            );
                        end if;
                        grp <= FGRP_FIRST;
                        idx <= 0;
                        state <= F_ISSUE;

                    -- One product a cycle into the lane.
                    when F_ISSUE =>
                        op := ff_group_op(grp, idx);
                        case op is
                            when FOP_VDES =>
                                a := resize(dset, W.lane_a);
                                b := resize(dt_inv_s, W.lane_b);
                            when FOP_P1 =>
                                a := resize(set_new, W.lane_a);
                                b := resize(
                                    gain(gains_i, axis, GAIN_KPFF1), W.lane_b
                                );
                            when FOP_P0A =>
                                a := resize(abs_set, W.lane_a);
                                b := resize(
                                    gain(gains_i, axis, GAIN_KPFF0), W.lane_b
                                );
                            when FOP_VFFM =>
                                a := resize(vdes_r, W.lane_a);
                                b := resize(
                                    gain(gains_i, axis, GAIN_KVFF), W.lane_b
                                );
                            when FOP_AMUL =>
                                a := resize(a_sub, W.lane_a);
                                b := resize(
                                    gain(gains_i, axis, GAIN_KAFF), W.lane_b
                                );
                            when others =>
                                a := resize(p0a_r, W.lane_a);
                                b := resize(set_new, W.lane_b);
                        end case;
                        lane_a <= a;
                        lane_b <= b;
                        lane_en <= '1';
                        tags(1) <= op;
                        if idx = FF_GROUP_LEN - 1 then
                            lasts(1) <= '1';
                            idx <= 0;
                            state <= F_WAIT;
                        else
                            idx <= idx + 1;
                        end if;

                    -- Until the group's last product is taken.
                    when F_WAIT =>
                        if lasts(W.capture) = '1' then
                            if grp = FGRP_FIRST then
                                state <= F_ACCELERATION;
                            else
                                state <= F_ROUND;
                            end if;
                        end if;

                    when F_ACCELERATION =>
                        if primed = '0' then
                            a_sub <= (others => '0');
                        else
                            a_sub <= saturate(
                                resize(vdes_r, W.vel + 1)
                                    - resize(prev_v_des(axis), W.vel + 1),
                                W.vel
                            );
                        end if;
                        grp <= FGRP_SECOND;
                        state <= F_ISSUE;

                    when F_ROUND =>
                        vff_t <= rescale(
                            vffm_r, W.vff_shift, W.vff, ROUNDING
                        );
                        a_t <= rescale(amul_r, W.a_shift, W.a, ROUNDING);
                        p1_t <= rescale(p1_r, W.p1_shift, W.p1, ROUNDING);
                        p0_t <= rescale(p0m_r, W.p0_shift, W.p0, ROUNDING);
                        state <= F_SUM;

                    -- The exact sum, this axis' history, the next axis.
                    when F_SUM =>
                        ff_o(axis) <= resize(vff_t, FF_W)
                            + resize(a_t, FF_W) + resize(p1_t, FF_W)
                            + resize(p0_t, FF_W);
                        valid_o(axis) <= '1';
                        set_store(axis) <= set_new;
                        prev_v_des(axis) <= vdes_r;
                        if axis = N_AXES - 1 then
                            primed <= '1';
                            state <= F_IDLE;
                        else
                            axis <= axis + 1;
                            state <= F_DIFFERENCE;
                        end if;
                end case;
            end if;
        end if;
    end process;

end architecture deltabot;
