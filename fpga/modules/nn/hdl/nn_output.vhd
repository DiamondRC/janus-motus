--------------------------------------------------------------------------------
--  File:   nn_output.vhd
--  Desc:   The command stage of the neural-network controller.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Output
--
-- Per axis, from the network's raw output and the integral tap.
-- The output is saturated and clamped into the safe DAC output range
-- the network was trained with.
--
-- One axis enters the shaping function per cycle, through a scale pipe
-- (nn_scale_pipe) adding the scaled integral to the network's output, and
-- a second scale pipe scales each result onto the command.
-- start_i samples the inputs. done_o pulses when every axis is out.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.num_utils.all;
use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_output is
    generic (
        N_AXES : positive := 3;
        NET_W : positive := 37;
        STATE_W : positive := 26;
        INTEGRAL_MULT : integer_vector := (0 => 0);
        INTEGRAL_SHIFT : integer_vector := (0 => 0);
        OUTPUT_FRAC : natural := 16;
        CMD_W : positive := 24;
        CMD_FRAC : natural := 8;
        SAFE_LO : integer_vector := (0 => 0);
        SAFE_HI : integer_vector := (0 => 0);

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
        net_i : in acc_array(0 to N_AXES - 1)(NET_W - 1 downto 0);
        integral_i : in acc_array(0 to N_AXES - 1)(STATE_W - 1 downto 0);
        hold_i : in acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);

        command_o : out acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);
        done_o : out std_logic := '0'
    );
end entity nn_output;

architecture rtl of nn_output is
    -- Constants
    -- Every axis' integral at one shift, so one rounding serves them all.
    constant INT_SHIFT : natural := common_shift(INTEGRAL_SHIFT);
    constant INT_MULT_W : positive :=
        common_mult_w(INTEGRAL_MULT, INTEGRAL_SHIFT);
    constant INT_MULTS : acc_array(0 to N_AXES - 1)(INT_MULT_W - 1 downto 0)
        := common_mults(INTEGRAL_MULT, INTEGRAL_SHIFT, INT_MULT_W);
    constant LIMIT_W : positive := output_limit_w(SAFE_LO, SAFE_HI);
    -- The command pipe's full width: it never saturates, the clamp after
    -- bounds the command.
    constant CMD_WIDE_W : positive :=
        maximum(PWL_TABLE_W + 1 + LIMIT_W, CMD_W) + 1;
    constant AX_W : positive := maximum(ceil_log2(N_AXES), 1);
    constant CYCLES : natural := output_cycles(N_AXES);

    -- Signals
    signal issuing : std_logic := '0';
    signal ax : natural range 0 to N_AXES - 1 := 0;
    signal collect_ax : natural range 0 to N_AXES - 1 := 0;
    signal net : acc_array(0 to N_AXES - 1)(NET_W - 1 downto 0);
    signal integral : acc_array(0 to N_AXES - 1)(STATE_W - 1 downto 0);
    signal hold : acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);

    -- One axis' raw output and integral, issued to the shaping function.
    signal issue_valid : std_logic := '0';
    signal issue_integral : signed(STATE_W - 1 downto 0) := (others => '0');
    signal issue_mult : signed(INT_MULT_W - 1 downto 0) := (others => '0');
    signal issue_net : signed(NET_W - 1 downto 0) := (others => '0');
    signal pwl_x : signed(PWL_IN_W - 1 downto 0);
    signal pwl_x_valid : std_logic;
    signal pwl_y : signed(PWL_TABLE_W - 1 downto 0);
    signal pwl_y_valid : std_logic;

    -- Its shaped value rounded, then with its limit and hold, tagged by
    -- axis then the last flag.
    signal shaped_valid : std_logic := '0';
    signal shaped : signed(PWL_TABLE_W - 1 downto 0) := (others => '0');
    signal shaped_tag : std_logic_vector(AX_W downto 0) := (others => '0');
    signal cmd_valid : std_logic := '0';
    signal cmd_shaped : signed(PWL_TABLE_W - 1 downto 0)
        := (others => '0');
    signal cmd_limit : signed(LIMIT_W - 1 downto 0) := (others => '0');
    signal cmd_hold : signed(CMD_W - 1 downto 0) := (others => '0');
    signal cmd_tag : std_logic_vector(AX_W downto 0) := (others => '0');
    signal res_valid : std_logic;
    signal res_tag : std_logic_vector(AX_W downto 0);
    signal res : signed(CMD_WIDE_W - 1 downto 0);

begin
    assert INTEGRAL_MULT'length = N_AXES and INTEGRAL_SHIFT'length = N_AXES
        and SAFE_LO'length = N_AXES and SAFE_HI'length = N_AXES
        report "nn_output: per-axis generics need N_AXES entries"
        severity failure;
    assert false
        report cost_line(
            "nn_output", CYCLES,
            output_dsp(
                STATE_W, INTEGRAL_MULT, INTEGRAL_SHIFT, PWL_TABLE_W, SAFE_LO,
                SAFE_HI
            ),
            0
        )
        severity note;

    -- The network's output plus the scaled integral, onto the shaping
    -- function's input.
    u_total : entity work.nn_scale_pipe
        generic map (
            A_W => STATE_W,
            B_W => 1,
            M_W => INT_MULT_W,
            C_W => NET_W,
            SHIFT => INT_SHIFT,
            OUT_BITS => PWL_IN_W,
            OUT_W => PWL_IN_W,
            TAG_W => 1,
            ROUNDING => ROUNDING
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            valid_i => issue_valid,
            tag_i => "0",
            a_i => issue_integral,
            b_i => (others => '0'),
            m_i => issue_mult,
            c_i => issue_net,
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

    -- The shaped value by its limit, plus the hold.
    u_command : entity work.nn_scale_pipe
        generic map (
            A_W => PWL_TABLE_W,
            B_W => 1,
            M_W => LIMIT_W,
            C_W => CMD_W,
            SHIFT => OUTPUT_FRAC - CMD_FRAC,
            OUT_BITS => CMD_WIDE_W,
            OUT_W => CMD_WIDE_W,
            TAG_W => AX_W + 1,
            ROUNDING => ROUNDING
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            valid_i => cmd_valid,
            tag_i => cmd_tag,
            a_i => cmd_shaped,
            b_i => (others => '0'),
            m_i => cmd_limit,
            c_i => cmd_hold,
            valid_o => res_valid,
            tag_o => res_tag,
            busy_o => open,
            y_o => res
        );

    process(clk_i)
        variable cax : natural range 0 to N_AXES - 1;
        variable limit : integer;
        variable cmd : signed(CMD_WIDE_W - 1 downto 0);
        variable lo, hi : signed(CMD_WIDE_W - 1 downto 0);
    begin
        if rising_edge(clk_i) then
            done_o <= '0';
            issue_valid <= '0';
            shaped_valid <= '0';
            cmd_valid <= '0';

            if init_i = '1' then
                issuing <= '0';
            else
                if start_i = '1' and issuing = '0' then
                    net <= net_i;
                    integral <= integral_i;
                    hold <= hold_i;
                    ax <= 0;
                    collect_ax <= 0;
                    issuing <= '1';
                end if;

                -- One axis' raw output into the shaping function per
                -- cycle.
                if issuing = '1' then
                    issue_integral <= integral(ax);
                    issue_mult <= INT_MULTS(ax);
                    issue_net <= net(ax);
                    issue_valid <= '1';
                    if ax = N_AXES - 1 then
                        issuing <= '0';
                    else
                        ax <= ax + 1;
                    end if;
                end if;

                -- Each shaped value, in order, rounded to the output grid.
                if pwl_y_valid = '1' then
                    shaped <= rescale(
                        pwl_y, PWL_IN_FRAC - OUTPUT_FRAC, PWL_TABLE_W,
                        ROUNDING
                    );
                    shaped_tag(AX_W - 1 downto 0) <=
                        std_logic_vector(to_unsigned(collect_ax, AX_W));
                    if collect_ax = N_AXES - 1 then
                        shaped_tag(AX_W) <= '1';
                        collect_ax <= 0;
                    else
                        shaped_tag(AX_W) <= '0';
                        collect_ax <= collect_ax + 1;
                    end if;
                    shaped_valid <= '1';
                end if;

                -- Its limit: the side of the safe range it points to.
                if shaped_valid = '1' then
                    cax := to_integer(unsigned(shaped_tag(AX_W - 1 downto 0)));
                    if shaped(shaped'high) = '0' then
                        limit := SAFE_HI(SAFE_HI'low + cax);
                    else
                        limit := -SAFE_LO(SAFE_LO'low + cax);
                    end if;
                    cmd_shaped <= shaped;
                    cmd_limit <= to_signed(limit, LIMIT_W);
                    cmd_hold <= hold(cax);
                    cmd_tag <= shaped_tag;
                    cmd_valid <= '1';
                end if;

                -- The command clamped into the safe range and written.
                if res_valid = '1' then
                    cax := to_integer(unsigned(res_tag(AX_W - 1 downto 0)));
                    lo := shift_left(
                        to_signed(SAFE_LO(SAFE_LO'low + cax), CMD_WIDE_W),
                        CMD_FRAC
                    );
                    hi := shift_left(
                        to_signed(SAFE_HI(SAFE_HI'low + cax), CMD_WIDE_W),
                        CMD_FRAC
                    );
                    cmd := res;
                    if cmd < lo then
                        cmd := lo;
                    elsif cmd > hi then
                        cmd := hi;
                    end if;

                    command_o(cax) <= resize(cmd, CMD_W);
                    done_o <= res_tag(AX_W);
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
