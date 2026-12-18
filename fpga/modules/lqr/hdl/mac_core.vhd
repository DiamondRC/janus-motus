--------------------------------------------------------------------------------
--  File:   mac_core.vhd
--  Desc:   The multi-lane matrix-vector core of the PandA MAC engine.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- The MAC Core
--
-- Computes y = W * x for a run-time job of ROWS x COLS, G_LANES rows at a
-- time. Each lane owns a double-buffered weight bank.
--
-- Rows are grouped in g G_LANES, lane l computes row: 
--                         g * G_LANES + l 
-- from its bank at:
--                     W_BASE + g * COLS + col
-- Thus, one read address serves every lane and a row's weights live in
-- its lane (row mod G_LANES).
--
-- The input vector is streamed: x_addr_o names the column wanted and x_i
-- returns it G_X_LAT cycles later (0 for a live parallel vector, 2 for a
-- BRAM).
-- Each group's sums are presented on res_o, with res_row_o its first row,
-- during the single cycle res_valid_o is high. done_o pulses for a
-- cycle once the last group has been presented.
--
-- Timing per group: COLS feed cycles, mac_drain_cycles drain cycles (4 plus
-- the lane's combining tree), 1 capture cycle. The
-- bank swap requested by commit_i lands on the edge after a start_i with
-- new_pass_i high, so a caller chaining several jobs into one pass (the
-- layers of a network) swaps only before the first.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.num_utils.all;
use work.matrix_consts.all;
use work.mac_utils.all;

entity mac_core is
    generic (
        G_LANES : positive := 16; -- Rows computed at once
        A_W : positive := DSP_COEFF_W; -- Input (x) width
        B_W : positive := DSP_DATA_W; -- Weight width
        ACC_W : positive := DSP_ACC_W; -- Accumulator width
        DEPTH : positive := 1024; -- Weight words per lane bank
        MAX_ROWS : positive := 128;
        MAX_COLS : positive := 128;
        G_X_LAT : natural := 0; -- Cycles from x_addr_o to x_i (0 or 2)
        INIT_PREFIX : string := "" -- Per-lane bank init files ("" is none)
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        -- Weight write, to the inactive bank of one lane
        wr_lane_i : in natural range 0 to G_LANES - 1;
        wr_addr_i : in unsigned(ceil_log2(DEPTH) - 1 downto 0);
        wr_data_i : in signed(B_W - 1 downto 0);
        wr_en_i : in std_logic;

        -- Bank swap, for every lane at once
        commit_i : in std_logic;
        gen_o : out unsigned(GEN_W - 1 downto 0);

        -- Job, sampled with start_i
        start_i : in std_logic;
        new_pass_i : in std_logic := '1'; -- This job may take the swap
        rows_i : in natural range 1 to MAX_ROWS;
        cols_i : in natural range 1 to MAX_COLS;
        w_base_i : in unsigned(ceil_log2(DEPTH) - 1 downto 0);

        -- Streamed input vector
        x_addr_o : out natural range 0 to MAX_COLS - 1;
        x_i : in signed(A_W - 1 downto 0);

        -- Results, one group per res_valid_o
        res_valid_o : out std_logic;
        res_row_o : out natural range 0 to MAX_ROWS - 1;
        res_o : out acc_array(0 to G_LANES - 1)(ACC_W - 1 downto 0);
        busy_o : out std_logic;
        done_o : out std_logic := '0'
    );
end entity mac_core;

architecture rtl of mac_core is
    -- Constants
    constant ADDR_W : natural := ceil_log2(DEPTH);
    constant G_NUM_BUFFERS : natural := 2;
    constant DRAIN_CYCLES : natural := mac_drain_cycles(A_W, B_W);

    -- Arrays
    type b_array is array (0 to G_LANES - 1) of signed(B_W - 1 downto 0);
    type gen_array is array (0 to G_LANES - 1) of unsigned(GEN_W - 1 downto 0);

    -- FSM
    signal state : engine_state := IDLE;

    -- Job
    signal rows : natural range 1 to MAX_ROWS := 1;
    signal cols : natural range 1 to MAX_COLS := 1;
    signal group_row : natural range 0 to MAX_ROWS - 1 := 0; -- g * G_LANES
    signal group_base : unsigned(ADDR_W - 1 downto 0) := (others => '0');
    signal col : natural range 0 to MAX_COLS - 1 := 0;
    signal drain_cnt : natural range 0 to DRAIN_CYCLES - 1 := 0;

    -- Weights
    signal rd_addr : unsigned(ADDR_W - 1 downto 0);
    signal lane_b : b_array;
    signal lane_we : std_logic_vector(0 to G_LANES - 1);
    signal gens : gen_array;
    signal pass_start : std_logic := '0';

    -- Lane wiring
    signal lane_a : signed(A_W - 1 downto 0);
    signal lane_en : std_logic := '0';
    signal lane_load : std_logic := '0';
    signal lane_acc : acc_array(0 to G_LANES - 1)(ACC_W - 1 downto 0);

    -- Pipeline registers
    signal xa_p1 : signed(A_W - 1 downto 0) := (others => '0');
    signal en_p1 : std_logic := '0';
    signal ld_p1 : std_logic := '0';

    function lane_file(l : natural) return string is
    begin
        if INIT_PREFIX = "" then
            return "";
        end if;

        return INIT_PREFIX & "_lane" & integer'image(l) & ".mem";
    end function;

begin
    assert G_X_LAT = 0 or G_X_LAT = 2
        report "mac_core: G_X_LAT must be 0 (live) or 2 (BRAM)"
        severity failure;

    -- ------------------------------------------------------------------------
    -- Lanes and their weight banks
    -- ------------------------------------------------------------------------
    gen_lanes : for l in 0 to G_LANES - 1 generate
        lane_we(l) <= wr_en_i when wr_lane_i = l else '0';

        u_store : entity work.bram_buffer
            generic map (
                G_NUM_BUFFERS => G_NUM_BUFFERS,
                DEPTH => DEPTH,
                DATA_W => B_W,
                INIT_FILE => lane_file(l)
            )
            port map (
                clk_i => clk_i,
                wr_addr_i => wr_addr_i,
                wr_data_i => wr_data_i,
                wr_en_i => lane_we(l),
                commit_i => commit_i,
                rd_addr_i => rd_addr,
                rd_data_o => lane_b(l),
                pass_start_i => pass_start,
                gen_o => gens(l)
            );

        u_lane : entity work.mac_lane
            generic map (
                A_W => A_W,
                B_W => B_W,
                ACC_W => ACC_W
            )
            port map (
                clk_i => clk_i,
                init_i => init_i,
                a_i => lane_a,
                b_i => lane_b(l),
                load_i => lane_load,
                en_i => lane_en,
                acc_o => lane_acc(l)
            );
    end generate;

    -- Every bank swaps on the same edge, so one count speaks for all.
    gen_o <= gens(0);

    -- Every cycle address the next weight and the next input.
    rd_addr <= group_base + to_unsigned(col, ADDR_W);
    x_addr_o <= col;

    -- A live input is registered twice to meet its weight two cycles
    -- later...
    gen_x_live : if G_X_LAT = 0 generate
        process(clk_i)
        begin
            if rising_edge(clk_i) then
                xa_p1 <= x_i;
                lane_a <= xa_p1;
            end if;
        end process;
    end generate;

    -- ...a BRAM input arrives with it.
    gen_x_bram : if G_X_LAT = 2 generate
        lane_a <= x_i;
    end generate;

    -- Results are presented combinationally for the capture cycle.
    res_valid_o <= '1' when state = CAPTURE else '0';
    res_row_o <= group_row;
    res_o <= lane_acc;
    busy_o <= '0' when state = IDLE else '1';

    process(clk_i)
    begin
        if rising_edge(clk_i) then
            if init_i = '1' then
                state <= IDLE;
                done_o <= '0';
                group_row <= 0;
                group_base <= (others => '0');
                col <= 0;
                drain_cnt <= 0;
                en_p1 <= '0';
                ld_p1 <= '0';
                lane_en <= '0';
                lane_load <= '0';
                pass_start <= '0';
            else
                -- Stage 1: mark a feed cycle, loading on a row's first term.
                if state = FEED then
                    en_p1 <= '1';
                    if col = 0 then
                        ld_p1 <= '1';
                    else
                        ld_p1 <= '0';
                    end if;
                else
                    en_p1 <= '0';
                    ld_p1 <= '0';
                end if;

                -- Stage 2: reach the lane with the operands.
                lane_en <= en_p1;
                lane_load <= ld_p1;

                pass_start <= '0';

                case state is
                    when IDLE =>
                        done_o <= '0';

                        if start_i = '1' then
                            rows <= rows_i;
                            cols <= cols_i;
                            group_row <= 0;
                            group_base <= w_base_i;
                            col <= 0;
                            state <= FEED;
                            -- Swap in committed weights before the pass.
                            pass_start <= new_pass_i;
                        end if;

                    when FEED =>
                        if col = cols - 1 then
                            col <= 0;
                            state <= DRAIN;
                        else
                            col <= col + 1;
                        end if;

                    when DRAIN =>
                        if drain_cnt = DRAIN_CYCLES - 1 then
                            drain_cnt <= 0;
                            state <= CAPTURE;
                        else
                            drain_cnt <= drain_cnt + 1;
                        end if;

                    when CAPTURE =>
                        if group_row + G_LANES < rows then
                            group_row <= group_row + G_LANES;
                            group_base <=
                                group_base + to_unsigned(cols, ADDR_W);
                            state <= FEED;
                        else
                            state <= DONE;
                        end if;

                    when DONE =>
                        done_o <= '1';
                        state <= IDLE;

                end case;
            end if;
        end if;
    end process;

end architecture rtl;
