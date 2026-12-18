--------------------------------------------------------------------------------
--  File:   nn_features.vhd
--  Desc:   Per-tick features of the neural-network controller.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Handles the input features to the network.
--
-- From this tick's position and rest frame reference as well as last tick's,
-- calculate per axis:
--   Velocity and reference velocity, as first finite differences,
--   The error, soft-clipped as clip * tanh(error / clip),
--   The hold feedforward, the reference through HOLD_GAIN (row-major,
--   Q.CMD_FRAC counts after HOLD_SHIFT), clamped to SAFE_LO..SAFE_HI counts.
--
-- Two paths run side by side, each through scale pipes (nn_scale_pipe):
--   The hold, one product per cycle, accumulated per axis then rounded and
--   clamped,
--   The clip, each error scaled into the shaping function and back out.
-- start_i samples the inputs, done_o pulses when every output is valid.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.num_utils.all;
use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_features is
    generic (
        N_AXES : positive := 3;
        POS_W : positive := 42;
        CMD_W : positive := 24;
        CMD_FRAC : natural := 8;
        HOLD_GAIN : integer_vector := (0 => 0);
        HOLD_SHIFT : natural := 0;
        SAFE_LO : integer_vector := (0 => 0);
        SAFE_HI : integer_vector := (0 => 0);
        CLIP_TO_MULT : integer := 1;
        CLIP_TO_SHIFT : natural := 0;
        CLIP_FROM_MULT : integer := 1;
        CLIP_FROM_SHIFT : natural := 0;
        -- The shaping function (nn_pwl)
        PWL_IN_W : positive := 29;
        PWL_IN_FRAC : natural := 24;
        PWL_SEGMENTS : positive := 1024;
        PWL_SEG_SHIFT : natural := 17;
        PWL_TABLE_W : positive := 26;
        PWL_END : integer := 0;
        PWL_VALUES_FILE : string := "";
        PWL_SLOPES_FILE : string := "";
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        pos_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        ref_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        pos_prev_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        ref_prev_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);

        clipped_o : out acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        vel_o : out acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        ref_vel_o : out acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        hold_o : out acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);
        done_o : out std_logic := '0'
    );
end entity nn_features;

architecture rtl of nn_features is
    -- Constants
    constant GAIN_W : positive := max_bits(HOLD_GAIN);
    constant SUM_W : positive := POS_W + GAIN_W + N_AXES;
    constant TO_W : positive := bits_for(CLIP_TO_MULT);
    constant FROM_W : positive := bits_for(CLIP_FROM_MULT);
    -- Wide enough that the way back never saturates: it is resized to
    -- POS_W after, as the rounding always was.
    constant BACK_W : positive := PWL_TABLE_W + FROM_W + 2;
    constant AX_W : positive := maximum(ceil_log2(N_AXES), 1);
    constant CYCLES : natural := features_cycles(N_AXES);

    -- Signals
    signal running : std_logic := '0';
    signal ref : acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
    signal error : acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);

    -- The hold: which product to issue, the issued operands, tagged by
    -- axis then flags: the axis' last product, the last of all, the
    -- axis' first.
    signal hold_issuing : std_logic := '0';
    signal ax : natural range 0 to N_AXES - 1 := 0;
    signal col : natural range 0 to N_AXES - 1 := 0;
    signal prod_valid : std_logic := '0';
    signal prod_tag : std_logic_vector(AX_W + 2 downto 0)
        := (others => '0');
    signal prod_ref : signed(POS_W - 1 downto 0) := (others => '0');
    signal prod_gain : signed(GAIN_W - 1 downto 0) := (others => '0');
    signal prod_res_valid : std_logic;
    signal prod_res_tag : std_logic_vector(AX_W + 2 downto 0);
    signal prod_res : signed(SUM_W - 1 downto 0);

    -- The hold accumulated, then rounded, per axis.
    signal hold_sum : signed(SUM_W - 1 downto 0) := (others => '0');
    signal sum_valid : std_logic := '0';
    signal sum_tag : std_logic_vector(AX_W downto 0) := (others => '0');
    signal rounded : signed(SUM_W - 1 downto 0) := (others => '0');
    signal rounded_valid : std_logic := '0';
    signal rounded_tag : std_logic_vector(AX_W downto 0) := (others => '0');
    signal hold_done : std_logic := '0';

    -- The clip: which error to issue, into and out of the shaping function.
    signal clip_issuing : std_logic := '0';
    signal clip_ax : natural range 0 to N_AXES - 1 := 0;
    signal clip_valid : std_logic := '0';
    signal clip_x : signed(POS_W - 1 downto 0) := (others => '0');
    signal pwl_x : signed(PWL_IN_W - 1 downto 0);
    signal pwl_x_valid : std_logic;
    signal pwl_y : signed(PWL_TABLE_W - 1 downto 0);
    signal pwl_y_valid : std_logic;
    signal back_valid : std_logic;
    signal back : signed(BACK_W - 1 downto 0);
    signal collect_ax : natural range 0 to N_AXES - 1 := 0;
    signal clip_done : std_logic := '0';

begin
    assert HOLD_GAIN'length = N_AXES * N_AXES
        report "nn_features: HOLD_GAIN needs N_AXES * N_AXES entries"
        severity failure;
    assert SAFE_LO'length = N_AXES and SAFE_HI'length = N_AXES
        report "nn_features: SAFE_LO and SAFE_HI need N_AXES entries"
        severity failure;
    assert false
        report cost_line(
            "nn_features", CYCLES,
            features_dsp(
                POS_W, HOLD_GAIN, CLIP_TO_MULT, CLIP_FROM_MULT, PWL_TABLE_W
            ),
            0
        )
        severity note;

    -- The hold's products, exact (no shift, no saturation).
    u_hold : entity work.nn_scale_pipe
        generic map (
            A_W => POS_W,
            B_W => 1,
            M_W => GAIN_W,
            C_W => 1,
            SHIFT => 0,
            OUT_BITS => SUM_W,
            OUT_W => SUM_W,
            TAG_W => AX_W + 3,
            ROUNDING => ROUNDING
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            valid_i => prod_valid,
            tag_i => prod_tag,
            a_i => prod_ref,
            b_i => (others => '0'),
            m_i => prod_gain,
            c_i => (others => '0'),
            valid_o => prod_res_valid,
            tag_o => prod_res_tag,
            busy_o => open,
            y_o => prod_res
        );

    -- Each error scaled onto the shaping function's input.
    u_clip_to : entity work.nn_scale_pipe
        generic map (
            A_W => POS_W,
            B_W => 1,
            M_W => TO_W,
            C_W => 1,
            SHIFT => CLIP_TO_SHIFT,
            OUT_BITS => PWL_IN_W,
            OUT_W => PWL_IN_W,
            TAG_W => 1,
            ROUNDING => ROUNDING
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            valid_i => clip_valid,
            tag_i => "0",
            a_i => clip_x,
            b_i => (others => '0'),
            m_i => to_signed(CLIP_TO_MULT, TO_W),
            c_i => (others => '0'),
            valid_o => pwl_x_valid,
            tag_o => open,
            busy_o => open,
            y_o => pwl_x
        );

    u_pwl : entity work.nn_pwl
        generic map (
            SEGMENTS => PWL_SEGMENTS,
            IN_W => PWL_IN_W,
            IN_FRAC => PWL_IN_FRAC,
            SEG_SHIFT => PWL_SEG_SHIFT,
            TABLE_W => PWL_TABLE_W,
            END_VALUE => PWL_END,
            G_ODD => true,
            ROUNDING => ROUNDING,
            VALUES_FILE => PWL_VALUES_FILE,
            SLOPES_FILE => PWL_SLOPES_FILE
        )
        port map (
            clk_i => clk_i,
            x_i => pwl_x,
            x_valid_i => pwl_x_valid,
            y_o => pwl_y,
            y_valid_o => pwl_y_valid
        );

    -- And back off it.
    u_clip_from : entity work.nn_scale_pipe
        generic map (
            A_W => PWL_TABLE_W,
            B_W => 1,
            M_W => FROM_W,
            C_W => 1,
            SHIFT => CLIP_FROM_SHIFT,
            OUT_BITS => BACK_W,
            OUT_W => BACK_W,
            TAG_W => 1,
            ROUNDING => ROUNDING
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            valid_i => pwl_y_valid,
            tag_i => "0",
            a_i => pwl_y,
            b_i => (others => '0'),
            m_i => to_signed(CLIP_FROM_MULT, FROM_W),
            c_i => (others => '0'),
            valid_o => back_valid,
            tag_o => open,
            busy_o => open,
            y_o => back
        );

    process(clk_i)
        variable hold : signed(SUM_W - 1 downto 0);
        variable lo, hi : signed(SUM_W - 1 downto 0);
        variable rax : natural range 0 to N_AXES - 1;
    begin
        if rising_edge(clk_i) then
            done_o <= '0';
            prod_valid <= '0';
            clip_valid <= '0';
            sum_valid <= '0';
            rounded_valid <= '0';

            if init_i = '1' then
                running <= '0';
                hold_issuing <= '0';
                clip_issuing <= '0';
            elsif running = '0' then
                if start_i = '1' then
                    for a in 0 to N_AXES - 1 loop
                        error(a) <= ref_i(a) - pos_i(a);
                        vel_o(a) <= pos_i(a) - pos_prev_i(a);
                        ref_vel_o(a) <= ref_i(a) - ref_prev_i(a);
                    end loop;
                    ref <= ref_i;
                    ax <= 0;
                    col <= 0;
                    clip_ax <= 0;
                    collect_ax <= 0;
                    hold_issuing <= '1';
                    clip_issuing <= '1';
                    hold_done <= '0';
                    clip_done <= '0';
                    running <= '1';
                end if;
            else
                -- The hold: issue one product of the feedforward per cycle.
                if hold_issuing = '1' then
                    prod_ref <= ref(col);
                    prod_gain <= to_signed(
                        HOLD_GAIN(HOLD_GAIN'low + ax * N_AXES + col), GAIN_W
                    );
                    prod_tag(AX_W - 1 downto 0) <=
                        std_logic_vector(to_unsigned(ax, AX_W));
                    prod_tag(AX_W) <= '0';
                    prod_tag(AX_W + 1) <= '0';
                    if col = 0 then
                        prod_tag(AX_W + 2) <= '1';
                    else
                        prod_tag(AX_W + 2) <= '0';
                    end if;
                    prod_valid <= '1';

                    if col = N_AXES - 1 then
                        prod_tag(AX_W) <= '1';
                        col <= 0;
                        if ax = N_AXES - 1 then
                            prod_tag(AX_W + 1) <= '1';
                            hold_issuing <= '0';
                        else
                            ax <= ax + 1;
                        end if;
                    else
                        col <= col + 1;
                    end if;
                end if;

                -- Each axis' products summed, from its first.
                if prod_res_valid = '1' then
                    if prod_res_tag(AX_W + 2) = '1' then
                        hold_sum <= prod_res;
                    else
                        hold_sum <= hold_sum + prod_res;
                    end if;
                    sum_valid <= prod_res_tag(AX_W);
                    sum_tag <= prod_res_tag(AX_W + 1)
                        & prod_res_tag(AX_W - 1 downto 0);
                end if;

                -- Rounded once.
                if sum_valid = '1' then
                    rounded <= rescale(hold_sum, HOLD_SHIFT, SUM_W, ROUNDING);
                    rounded_tag <= sum_tag;
                    rounded_valid <= '1';
                end if;

                -- Clamped into the safe range and written.
                if rounded_valid = '1' then
                    rax := to_integer(unsigned(rounded_tag(AX_W - 1 downto 0)));
                    lo := shift_left(
                        to_signed(SAFE_LO(SAFE_LO'low + rax), SUM_W), CMD_FRAC
                    );
                    hi := shift_left(
                        to_signed(SAFE_HI(SAFE_HI'low + rax), SUM_W), CMD_FRAC
                    );
                    hold := rounded;
                    if hold < lo then
                        hold := lo;
                    elsif hold > hi then
                        hold := hi;
                    end if;

                    hold_o(rax) <= resize(hold, CMD_W);
                    if rounded_tag(AX_W) = '1' then
                        hold_done <= '1';
                    end if;
                end if;

                -- The clip: issue one error per cycle.
                if clip_issuing = '1' then
                    clip_x <= error(clip_ax);
                    clip_valid <= '1';
                    if clip_ax = N_AXES - 1 then
                        clip_issuing <= '0';
                    else
                        clip_ax <= clip_ax + 1;
                    end if;
                end if;

                -- Each clipped error as it comes back, in order.
                if back_valid = '1' then
                    clipped_o(collect_ax) <= resize(back, POS_W);
                    if collect_ax = N_AXES - 1 then
                        clip_done <= '1';
                    else
                        collect_ax <= collect_ax + 1;
                    end if;
                end if;

                -- Done the cycle after both paths are.
                if hold_done = '1' and clip_done = '1' then
                    done_o <= '1';
                    running <= '0';
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
