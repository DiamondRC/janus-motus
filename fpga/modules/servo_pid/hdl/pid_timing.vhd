--------------------------------------------------------------------------------
--  File:   pid_timing.vhd
--  Desc:   A tick's dt and dt_inv: its parameters or measured, cached.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- PID timing
--
-- start_i marks an accepted tick. With measure_i low, or before a second
-- tick has been seen since init_i, the tick's dt and dt_inv are dt_i and
-- dt_inv_i. Otherwise they are measured from N, the cycles since the last
-- tick, on their grids and rounded half up:
--   dt = N / CLK_HZ * 2^DT_FRAC, dt_inv = CLK_HZ / N * 2^DT_INV_FRAC,
-- both saturated to 31 bits. The last measured period and its results are
-- kept, so a tick whose period has not changed is not divided again: with a
-- steady tick, only the first measured tick waits for the divisions.
--
-- valid_o pulses when dt_o and dt_inv_o hold the tick's: the edge after
-- start_i, or after the divisions when the period is new. No DSPs: the
-- divisions are seq_dividers.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.pid_types.all;
use work.pid_formats.all;

entity pid_timing is
    generic (
        DT_FRAC : natural := 25;
        DT_INV_FRAC : natural := 9;
        CLK_HZ : positive := MASTER_CLK_HZ
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic; -- An accepted tick
        measure_i : in std_logic; -- Measure the timing, not the parameters
        dt_i : in pid_word;
        dt_inv_i : in pid_word;

        dt_o : out pid_word := (others => '0');
        dt_inv_o : out pid_word := (others => '0');
        valid_o : out std_logic := '0'
    );
end entity pid_timing;

architecture rtl of pid_timing is
    constant T : pid_timing_widths :=
        timing_widths_of(DT_FRAC, DT_INV_FRAC, CLK_HZ);
    -- The largest value a 32-bit parameter holds.
    constant TOP : pid_word := (pid_word'high => '0', others => '1');

    type timing_state is (T_IDLE, T_DECIDE, T_DIVIDE);
    signal state : timing_state := T_IDLE;

    -- Cycles since the last accepted tick, held at the top.
    signal count, period : unsigned(T.period - 1 downto 0) :=
        (others => '0');
    signal have_period, measured : std_logic := '0';
    signal dt_p, dt_inv_p : pid_word := (others => '0');

    -- The last measured period and its results
    signal cached : std_logic := '0';
    signal cached_period : unsigned(T.period - 1 downto 0) := (others => '0');
    signal cached_dt, cached_dt_inv : pid_word := (others => '0');

    -- The divisions
    signal div_start, dt_done, dti_done : std_logic := '0';
    signal dt_seen, dti_seen : std_logic := '0';
    signal dt_num, dt_quot : unsigned(T.dt_num - 1 downto 0) :=
        (others => '0');
    signal dt_den : unsigned(T.dt_den - 1 downto 0) := (others => '0');
    signal dti_num, dti_quot : unsigned(T.dti_num - 1 downto 0) :=
        (others => '0');
    signal dti_den : unsigned(T.dti_den - 1 downto 0) := (others => '0');

    -- A quotient as a 32-bit parameter, saturated.
    function as_word(q : unsigned) return pid_word is
    begin
        if q > unsigned(TOP) then
            return TOP;
        end if;

        return signed(resize(q, PANDA_PORT_SIZE));
    end function;

begin
    u_dt : entity work.seq_divider
        generic map (NUM_W => T.dt_num, DEN_W => T.dt_den)
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => div_start,
            num_i => dt_num,
            den_i => dt_den,
            quot_o => dt_quot,
            busy_o => open,
            done_o => dt_done
        );

    u_dt_inv : entity work.seq_divider
        generic map (NUM_W => T.dti_num, DEN_W => T.dti_den)
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => div_start,
            num_i => dti_num,
            den_i => dti_den,
            quot_o => dti_quot,
            busy_o => open,
            done_o => dti_done
        );

    process(clk_i)
    begin
        if rising_edge(clk_i) then
            valid_o <= '0';
            div_start <= '0';
            if count /= (count'range => '1') then
                count <= count + 1;
            end if;
            if dt_done = '1' then
                dt_seen <= '1';
            end if;
            if dti_done = '1' then
                dti_seen <= '1';
            end if;

            if init_i = '1' then
                state <= T_IDLE;
                count <= (others => '0');
                have_period <= '0';
                cached <= '0';
            else
                case state is
                    when T_IDLE =>
                        if start_i = '1' then
                            period <= count + 1;
                            count <= (others => '0');
                            measured <= measure_i and have_period;
                            have_period <= '1';
                            dt_p <= dt_i;
                            dt_inv_p <= dt_inv_i;
                            state <= T_DECIDE;
                        end if;

                    -- The parameters, the cached results, or the divisions.
                    when T_DECIDE =>
                        if measured = '0' then
                            dt_o <= dt_p;
                            dt_inv_o <= dt_inv_p;
                            valid_o <= '1';
                            state <= T_IDLE;
                        elsif cached = '1' and period = cached_period then
                            dt_o <= cached_dt;
                            dt_inv_o <= cached_dt_inv;
                            valid_o <= '1';
                            state <= T_IDLE;
                        else
                            dt_num <= shift_left(
                                resize(period, T.dt_num), DT_FRAC + 1
                            ) + to_unsigned(CLK_HZ, T.dt_num);
                            dt_den <= shift_left(
                                to_unsigned(CLK_HZ, T.dt_den), 1
                            );
                            dti_num <= shift_left(
                                to_unsigned(CLK_HZ, T.dti_num),
                                DT_INV_FRAC + 1
                            ) + resize(period, T.dti_num);
                            dti_den <= shift_left(resize(period, T.dti_den), 1);
                            div_start <= '1';
                            dt_seen <= '0';
                            dti_seen <= '0';
                            state <= T_DIVIDE;
                        end if;

                    when T_DIVIDE =>
                        if (dt_seen = '1' or dt_done = '1')
                            and (dti_seen = '1' or dti_done = '1') then
                            dt_o <= as_word(dt_quot);
                            dt_inv_o <= as_word(dti_quot);
                            cached <= '1';
                            cached_period <= period;
                            cached_dt <= as_word(dt_quot);
                            cached_dt_inv <= as_word(dti_quot);
                            valid_o <= '1';
                            state <= T_IDLE;
                        end if;
                end case;
            end if;
        end if;
    end process;

end architecture rtl;
