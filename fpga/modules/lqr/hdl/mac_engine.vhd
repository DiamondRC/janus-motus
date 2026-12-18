--------------------------------------------------------------------------------
--  File:   mac_engine.vhd
--  Desc:   The driving MAC engine for the PandA.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- The MAC Engine
--
-- The single-lane, fixed-shape interface for the LQR built on mac_core.
--
-- One wide lane w/ the M x N gains in one bank at address row * N + col,
-- the parallel state vector is read live by column and each row's sum
-- is latched into u_o as it is fed.
--
-- Timing handled by the core: done_o pulses once every row of u_o is in place.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
-- use ieee.fixed_pkg.all;

use work.panda_consts.all;
-- use work.fp_utils.all;
use work.num_utils.all;
use work.matrix_consts.all;
use work.mac_utils.all;

entity mac_engine is
    generic (
        G_LANES : positive := 1;
        M : positive := 3;
        N : positive := 3
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        -- BRAM Gains
        wr_addr_i : in unsigned(ceil_log2(M * N) - 1 downto 0);
        wr_data_i : in signed(LANE_B_W - 1 downto 0);
        wr_en_i : in std_logic;

        -- BRAM Buffer
        commit_i : in std_logic;
        gen_o : out unsigned(GEN_W - 1 downto 0);

        -- Incoming State
        x_i : in mac_data_vec(0 to N - 1);

        start_i : in std_logic;

        done_o : out std_logic := '0'; 
        u_o : out mac_acc_vec(0 to M - 1) :=
            (others => (others => '0'))
    );
end entity mac_engine;

architecture main of mac_engine is
    -- Core wiring
    signal x_addr : natural range 0 to N - 1;
    signal x_sel : signed(LANE_A_W - 1 downto 0);
    signal res_valid : std_logic;
    signal res_row : natural range 0 to M - 1;
    signal res : acc_array(0 to 0)(LANE_ACC_W - 1 downto 0);

begin
    -- The state is read live, column by column.
    x_sel <= x_i(x_addr);

    u_core : entity work.mac_core
        generic map (
            G_LANES => 1,
            A_W => LANE_A_W,
            B_W => LANE_B_W,
            ACC_W => LANE_ACC_W,
            DEPTH => M * N,
            MAX_ROWS => M,
            MAX_COLS => N,
            G_X_LAT => 0
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            wr_lane_i => 0,
            wr_addr_i => wr_addr_i,
            wr_data_i => wr_data_i,
            wr_en_i => wr_en_i,
            commit_i => commit_i,
            gen_o => gen_o,
            start_i => start_i,
            rows_i => M,
            cols_i => N,
            w_base_i => (others => '0'),
            x_addr_o => x_addr,
            x_i => x_sel,
            res_valid_o => res_valid,
            res_row_o => res_row,
            res_o => res,
            busy_o => open,
            done_o => done_o
        );

    -- Latch each row as the core presents it.
    process(clk_i)
    begin
        if rising_edge(clk_i) then
            if init_i = '1' then
                u_o <= (others => (others => '0'));
            elsif res_valid = '1' then
                u_o(res_row) <= res(0);
            end if;
        end if;
    end process;

end main;
