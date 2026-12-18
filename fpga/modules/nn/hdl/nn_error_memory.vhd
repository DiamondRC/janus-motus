--------------------------------------------------------------------------------
--  File:   nn_error_memory.vhd
--  Desc:   An error memory (filter bank) for the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Error memory
--
-- Per axis, N_TAPS - 1 leaky averages of the error and a clamped running
-- integral of it (the last tap), state in Q.STATE_FRAC:
--   average(k) <- DECAY(k) * average(k) + GAIN(k) * error
--   integral   <- clamp(integral + INTEGRAL_GAIN * error, +-INTEGRAL_LIMIT)
--
-- Each product is aligned to the finer binary point,
-- summed and rounded once by ROUNDING and the state saturated to STATE_W.
-- update_i samples the errors and issues one tap per cycle into a pipeline
-- on one pair of multipliers, each stage at most one carry chain: the
-- operands, the products and their registers (the DSP48's own), the sum,
-- the rounding, the integral's add, its clamp, the write.
-- done_o pulses with the last write, clear_i empties the state.
--
-- taps_o is axis-major: tap k of axis a at a * N_TAPS + k.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_error_memory is
    generic (
        N_AXES : positive := 3;
        N_TAPS : positive := 4; -- the averages, then the integral
        IN_W : positive := 42;
        IN_FRAC : natural := 10;
        STATE_W : positive := 26;
        STATE_FRAC : natural := 12;
        COEF_FRAC : natural := 20;
        DECAY : integer_vector := (0 => 0);
        GAIN : integer_vector := (0 => 0);
        INTEGRAL_GAIN : integer := 0;
        INTEGRAL_LIMIT : integer := 0;
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        clear_i : in std_logic;
        update_i : in std_logic;
        error_i : in acc_array(0 to N_AXES - 1)(IN_W - 1 downto 0);

        taps_o : out acc_array(0 to N_AXES * N_TAPS - 1)
            (STATE_W - 1 downto 0);
        done_o : out std_logic := '0'
    );
end entity nn_error_memory;

architecture rtl of nn_error_memory is
    -- Constants
    constant STATE_UP : natural := maximum(IN_FRAC - STATE_FRAC, 0);
    constant ERROR_UP : natural := maximum(STATE_FRAC - IN_FRAC, 0);
    constant COMMON : natural := maximum(IN_FRAC, STATE_FRAC) + COEF_FRAC;
    constant DROP : natural := COMMON - STATE_FRAC;
    constant COEF_W : positive := error_memory_coef_w(
        DECAY, GAIN, INTEGRAL_GAIN
    );
    constant SUM_W : natural := maximum(
        STATE_W + STATE_UP, IN_W + ERROR_UP
    ) + COEF_W + 2;
    constant N_STATE : positive := N_AXES * N_TAPS;
    constant CYCLES : natural := error_memory_cycles(N_AXES, N_TAPS);

    -- Signals
    signal taps : acc_array(0 to N_STATE - 1)(STATE_W - 1 downto 0)
        := (others => (others => '0'));
    signal errors : acc_array(0 to N_AXES - 1)(IN_W - 1 downto 0);
    signal busy : std_logic := '0';
    signal issuing : std_logic := '0';
    signal ax : natural range 0 to N_AXES - 1 := 0;
    signal tap : natural range 0 to N_TAPS - 1 := 0;

    -- Pipeline, by stage: whether it holds a tap, which, whether it is
    -- the integral and whether it is the last. Stage k is set on the k-th
    -- edge after the issue's; the write reads the last.
    constant STAGES : natural := MEMORY_LATENCY;
    type idx_pipe is array (1 to STAGES) of natural range 0 to N_STATE - 1;
    signal p_valid : std_logic_vector(1 to STAGES) := (others => '0');
    signal p_int : std_logic_vector(1 to STAGES) := (others => '0');
    signal p_last : std_logic_vector(1 to STAGES) := (others => '0');
    signal p_idx : idx_pipe := (others => 0);

    -- Stage 1: the operands.
    signal error_r : signed(IN_W - 1 downto 0) := (others => '0');
    signal coef_r : signed(COEF_W - 1 downto 0) := (others => '0');
    signal decay_r : signed(COEF_W - 1 downto 0) := (others => '0');
    -- The tap's state, carried to the integral's add (stage 6).
    type state_pipe is array (1 to 5) of signed(STATE_W - 1 downto 0);
    signal state_p : state_pipe := (others => (others => '0'));
    -- Stages 2-3: the products and their registers.
    signal from_error, from_error_r :
        signed(IN_W + COEF_W - 1 downto 0) := (others => '0');
    signal from_state, from_state_r :
        signed(STATE_W + COEF_W - 1 downto 0) := (others => '0');
    -- Stages 4-7: the sum, rounded, the integral's add, its clamp.
    signal sum : signed(SUM_W - 1 downto 0) := (others => '0');
    signal rounded : signed(SUM_W - 1 downto 0) := (others => '0');
    signal next_tap : signed(SUM_W - 1 downto 0) := (others => '0');
    signal clamped : signed(SUM_W - 1 downto 0) := (others => '0');

begin
    assert DECAY'length = N_TAPS - 1 and GAIN'length = N_TAPS - 1
        report "nn_error_memory: DECAY and GAIN need N_TAPS - 1 entries"
        severity failure;
    assert MEMORY_LATENCY = 7
        report "nn_error_memory: MEMORY_LATENCY must count its stages after "
            & "the issue"
        severity failure;
    assert false
        report cost_line(
            "nn_error_memory", CYCLES,
            error_memory_dsp(IN_W, STATE_W, DECAY, GAIN, INTEGRAL_GAIN), 0
        )
        severity note;

    taps_o <= taps;

    process(clk_i)
        variable aligned_error : signed(SUM_W - 1 downto 0);
        variable limit : signed(SUM_W - 1 downto 0);
    begin
        if rising_edge(clk_i) then
            done_o <= '0';
            p_valid(1) <= '0';

            if init_i = '1' or clear_i = '1' then
                taps <= (others => (others => '0'));
                busy <= '0';
                issuing <= '0';
                p_valid <= (others => '0');
            else
                if busy = '0' then
                    if update_i = '1' then
                        errors <= error_i;
                        ax <= 0;
                        tap <= 0;
                        busy <= '1';
                        issuing <= '1';
                    end if;
                elsif issuing = '1' then
                    -- Stage 1: issue one tap, its error, state and
                    -- coefficients (no decay on the integral).
                    error_r <= errors(ax);
                    state_p(1) <= taps(ax * N_TAPS + tap);
                    p_idx(1) <= ax * N_TAPS + tap;
                    p_valid(1) <= '1';
                    if tap < N_TAPS - 1 then
                        coef_r <= to_signed(GAIN(GAIN'low + tap), COEF_W);
                        decay_r <= to_signed(DECAY(DECAY'low + tap), COEF_W);
                        p_int(1) <= '0';
                    else
                        coef_r <= to_signed(INTEGRAL_GAIN, COEF_W);
                        decay_r <= (others => '0');
                        p_int(1) <= '1';
                    end if;

                    p_last(1) <= '0';
                    if tap < N_TAPS - 1 then
                        tap <= tap + 1;
                    elsif ax < N_AXES - 1 then
                        tap <= 0;
                        ax <= ax + 1;
                    else
                        p_last(1) <= '1';
                        issuing <= '0';
                    end if;
                end if;

                for k in 2 to STAGES loop
                    p_valid(k) <= p_valid(k - 1);
                    p_int(k) <= p_int(k - 1);
                    p_last(k) <= p_last(k - 1);
                    p_idx(k) <= p_idx(k - 1);
                end loop;
                for k in 2 to 5 loop
                    state_p(k) <= state_p(k - 1);
                end loop;

                -- Stages 2-3: the products, then their registers.
                from_error <= error_r * coef_r;
                from_state <= state_p(1) * decay_r;
                from_error_r <= from_error;
                from_state_r <= from_state;

                -- Stage 4: aligned to the finer binary point and summed
                -- (the integral takes the error alone).
                aligned_error := shift_left(
                    resize(from_error_r, SUM_W), ERROR_UP
                );
                if p_int(3) = '1' then
                    sum <= aligned_error;
                else
                    sum <= shift_left(resize(from_state_r, SUM_W), STATE_UP)
                        + aligned_error;
                end if;

                -- Stage 5: rounded once.
                rounded <= rescale(sum, DROP, SUM_W, ROUNDING);

                -- Stage 6: a leaky average is the rounded sum, the
                -- integral adds it to its state.
                if p_int(5) = '1' then
                    next_tap <= resize(state_p(5), SUM_W) + rounded;
                else
                    next_tap <= rounded;
                end if;

                -- Stage 7: the integral clamped against windup.
                limit := to_signed(INTEGRAL_LIMIT, SUM_W);
                clamped <= next_tap;
                if p_int(6) = '1' then
                    if next_tap > limit then
                        clamped <= limit;
                    elsif next_tap < -limit then
                        clamped <= -limit;
                    end if;
                end if;

                -- Stage 8: the state saturated and written.
                if p_valid(STAGES) = '1' then
                    taps(p_idx(STAGES)) <= saturate(clamped, STATE_W);
                    if p_last(STAGES) = '1' then
                        busy <= '0';
                        done_o <= '1';
                    end if;
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
