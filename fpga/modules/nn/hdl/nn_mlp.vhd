--------------------------------------------------------------------------------
--  File:   nn_mlp.vhd
--  Desc:   A multilayer perceptron of any depth on one shared MAC core.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- MLP
--
-- Orchestrates N_LAYERS dense layers over one shared mac_core.
-- Layer k is a LAYER_ROWS(k) x LAYER_COLS(k) matrix at
-- LAYER_BASE(k) of the lane banks,
-- its output rescaled by LAYER_MULT(k) / 2^LAYER_SHIFT(k) and
-- passed through LAYER_ACT(k).
--
-- Hidden layers saturate to LAYER_OUT_W(k) bits and fill the
-- next layer's input buffer. The last layer's rows, saturated to OUT_W
-- bits, become out_o.
--
-- A pass is one atomic use of the weights: a committed bank swap lands
-- only as layer 0 starts.
--
-- The normalised inputs are written into the first buffer from outside.
-- Every buffer is a bram_store read at the core's BRAM input latency.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.num_utils.all;
use work.matrix_consts.all;
use work.mac_utils.all;
use work.nn_act_types.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_mlp is
    generic (
        N_INPUTS : positive := 24;
        N_LAYERS : positive := 3;
        LAYER_ROWS : integer_vector := (0 => 1);
        LAYER_COLS : integer_vector := (0 => 1);
        LAYER_BASE : integer_vector := (0 => 0);
        LAYER_MULT : integer_vector := (0 => 1);
        LAYER_SHIFT : integer_vector := (0 => 0);
        LAYER_OUT_W : integer_vector := (0 => 24); -- hidden layers' outputs
        LAYER_ACT : nn_act_vec := (0 => ACT_NONE);
        G_LANES : positive := 16;
        ACT_W : positive := 24; -- Inputs and hidden activations
        WEIGHT_W : positive := 16;
        ACC_W : positive := 48;
        WEIGHT_DEPTH : positive := 2048; -- Words per lane bank
        OUT_W : positive := 37; -- The last layer's rows
        ROUNDING : round_mode := HALF_AWAY;
        MEM_DIR : string := "" -- Prefix of the generated .mem files
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        -- Inputs, into the first buffer
        in_wr_addr_i : in natural range 0 to N_INPUTS - 1;
        in_wr_data_i : in signed(ACT_W - 1 downto 0);
        in_wr_en_i : in std_logic;

        -- Weight replacement (the DMA path)
        wr_lane_i : in natural range 0 to G_LANES - 1;
        wr_addr_i : in unsigned(ceil_log2(WEIGHT_DEPTH) - 1 downto 0);
        wr_data_i : in signed(WEIGHT_W - 1 downto 0);
        wr_en_i : in std_logic;
        commit_i : in std_logic;
        gen_o : out unsigned(GEN_W - 1 downto 0);

        start_i : in std_logic;
        out_o : out acc_array(0 to LAYER_ROWS(LAYER_ROWS'high) - 1)
            (OUT_W - 1 downto 0);
        busy_o : out std_logic;
        done_o : out std_logic := '0'
    );
end entity nn_mlp;

architecture rtl of nn_mlp is
    -- Constants
    constant LAST : natural := N_LAYERS - 1;
    constant W_ADDR_W : natural := ceil_log2(WEIGHT_DEPTH);

    function layer_at(v : integer_vector; k : natural) return integer is
    begin
        return v(v'low + k);
    end function;

    function largest_dim return positive is
        variable n : positive := N_INPUTS;
    begin
        for k in 0 to LAST loop
            n := maximum(
                n,
                maximum(layer_at(LAYER_ROWS, k), layer_at(LAYER_COLS, k))
            );
        end loop;

        return n;
    end function;

    constant MAX_DIM : positive := largest_dim;

    function largest_cols return positive is
        variable n : positive := 1;
    begin
        for k in 0 to LAST loop
            n := maximum(n, layer_at(LAYER_COLS, k));
        end loop;

        return n;
    end function;

    -- Bits a sum of the widest layer's products needs.
    constant SUM_BITS : positive := ACT_W + WEIGHT_W + ceil_log2(largest_cols);

    -- Words layer k reads from its input buffer.
    function in_depth(k : natural) return positive is
    begin
        if k = 0 then
            return N_INPUTS;
        end if;

        return layer_at(LAYER_ROWS, k - 1);
    end function;

    -- Width of layer k's output.
    function layer_width(k : natural) return positive is
    begin
        if k < LAST then
            return layer_at(LAYER_OUT_W, k);
        end if;

        return OUT_W;
    end function;

    -- FSM
    type state_t is (IDLE, RUN, SETTLE, FINISH);
    signal state : state_t := IDLE;
    signal layer : natural range 0 to LAST := 0;
    signal core_done_seen : std_logic := '0';

    -- Core
    signal core_start : std_logic := '0';
    signal core_new_pass : std_logic := '0';
    signal core_rows : natural range 1 to MAX_DIM := 1;
    signal core_cols : natural range 1 to MAX_DIM := 1;
    signal core_base : unsigned(W_ADDR_W - 1 downto 0) := (others => '0');
    signal x_addr : natural range 0 to MAX_DIM - 1;
    signal x_data : signed(ACT_W - 1 downto 0);
    signal res_valid : std_logic;
    signal res_row : natural range 0 to MAX_DIM - 1;
    signal res : acc_array(0 to G_LANES - 1)(ACC_W - 1 downto 0);
    signal core_busy : std_logic;
    signal core_done : std_logic;

    -- Buffers: layer k reads buffer k; hidden layer k writes buffer k + 1.
    signal buf_rd : acc_array(0 to LAST)(ACT_W - 1 downto 0);
    signal buf_wr_en : std_logic_vector(0 to LAST);
    signal buf_wr_row : integer_vector(0 to LAST);
    signal buf_wr_data : acc_array(0 to LAST)(ACT_W - 1 downto 0);

    -- Layers
    signal enable : std_logic_vector(0 to LAST);
    signal dense_busy : std_logic_vector(0 to LAST);
    signal out_valid : std_logic;
    signal out_row : natural;
    signal out_val : signed(OUT_W - 1 downto 0);

begin
    assert LAYER_ROWS'length = N_LAYERS and LAYER_COLS'length = N_LAYERS
        and LAYER_BASE'length = N_LAYERS and LAYER_MULT'length = N_LAYERS
        and LAYER_SHIFT'length = N_LAYERS and LAYER_OUT_W'length = N_LAYERS
        and LAYER_ACT'length = N_LAYERS
        report "nn_mlp: every LAYER_* generic needs N_LAYERS entries"
        severity failure;
    assert layer_at(LAYER_COLS, 0) = N_INPUTS
        report "nn_mlp: the first layer must take N_INPUTS columns"
        severity failure;

    -- Hidden outputs are stored in ACT_W-bit buffers.
    gen_widths : for k in 0 to LAST - 1 generate
        assert layer_at(LAYER_OUT_W, k) <= ACT_W
            report "nn_mlp: layer " & integer'image(k)
                & " saturates wider than ACT_W"
            severity failure;
    end generate;

    gen_chain : for k in 1 to LAST generate
        assert layer_at(LAYER_COLS, k) = layer_at(LAYER_ROWS, k - 1)
            report "nn_mlp: layer " & integer'image(k)
                & " columns must equal the previous layer's rows"
            severity failure;
    end generate;

    -- A row's sum must not wrap the lane accumulator.
    assert SUM_BITS <= ACC_W
        report "nn_mlp: ACC_W cannot hold the widest layer's sum"
        severity failure;

    -- Each layer's groups of rows, 'cols' words each, fit the lane banks.
    gen_layout : for k in 0 to LAST generate
        assert layer_at(LAYER_BASE, k)
            + (layer_at(LAYER_ROWS, k) + G_LANES - 1) / G_LANES
                * layer_at(LAYER_COLS, k) <= WEIGHT_DEPTH
            report "nn_mlp: layer " & integer'image(k)
                & " runs past WEIGHT_DEPTH"
            severity failure;
    end generate;

    -- nn_dense drains a group a row a cycle while the core computes the
    -- next, so a multi-group layer needs that many cycles per group.
    gen_drain : for k in 0 to LAST generate
        assert layer_at(LAYER_ROWS, k) <= G_LANES
            or layer_at(LAYER_COLS, k) + mac_drain_cycles(ACT_W, WEIGHT_W)
                + MAC_CAPTURE_CYCLES >= G_LANES
            report "nn_mlp: layer " & integer'image(k)
                & " has too few columns to drain a group of G_LANES rows"
            severity failure;
    end generate;

    assert false
        report cost_line(
            "nn_mlp",
            mlp_cycles(LAYER_ROWS, LAYER_COLS, G_LANES, ACT_W, WEIGHT_W),
            mlp_dsp(G_LANES, ACT_W, WEIGHT_W),
            mlp_bram18(
                G_LANES, WEIGHT_DEPTH, WEIGHT_W, ACT_W, N_INPUTS, LAYER_ROWS
            )
        )
        severity note;

    -- ------------------------------------------------------------------------
    -- The shared core
    -- ------------------------------------------------------------------------
    u_core : entity work.mac_core
        generic map (
            G_LANES => G_LANES,
            A_W => ACT_W,
            B_W => WEIGHT_W,
            ACC_W => ACC_W,
            DEPTH => WEIGHT_DEPTH,
            MAX_ROWS => MAX_DIM,
            MAX_COLS => MAX_DIM,
            G_X_LAT => 2,
            INIT_PREFIX => MEM_DIR & "weights"
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            wr_lane_i => wr_lane_i,
            wr_addr_i => wr_addr_i,
            wr_data_i => wr_data_i,
            wr_en_i => wr_en_i,
            commit_i => commit_i,
            gen_o => gen_o,
            start_i => core_start,
            new_pass_i => core_new_pass,
            rows_i => core_rows,
            cols_i => core_cols,
            w_base_i => core_base,
            x_addr_o => x_addr,
            x_i => x_data,
            res_valid_o => res_valid,
            res_row_o => res_row,
            res_o => res,
            busy_o => core_busy,
            done_o => core_done
        );

    -- The input the current layer reads.
    x_data <= buf_rd(layer);

    -- ------------------------------------------------------------------------
    -- Input buffers, one per layer
    -- ------------------------------------------------------------------------
    buf_wr_en(0) <= in_wr_en_i;
    buf_wr_row(0) <= in_wr_addr_i;
    buf_wr_data(0) <= in_wr_data_i;

    gen_buffers : for k in 0 to LAST generate
        constant DEPTH : positive := in_depth(k);
        constant AW : natural := ceil_log2(DEPTH);
    begin
        u_buf : entity work.bram_store
            generic map (DEPTH => DEPTH, DATA_W => ACT_W)
            port map (
                clk_i => clk_i,
                wr_addr_i => to_unsigned(buf_wr_row(k) mod 2 ** AW, AW),
                wr_data_i => buf_wr_data(k),
                wr_en_i => buf_wr_en(k),
                rd_addr_i => to_unsigned(x_addr mod 2 ** AW, AW),
                rd_data_o => buf_rd(k)
            );
    end generate;

    -- ------------------------------------------------------------------------
    -- Layers: dense output stage and activation
    -- ------------------------------------------------------------------------
    gen_layers : for k in 0 to LAST generate
        constant HIDDEN : boolean := k < LAST;
        constant DENSE_W : positive := layer_width(k);
        signal dense_valid : std_logic;
        signal dense_row : natural;
        signal dense_out : signed(DENSE_W - 1 downto 0);
        signal act_valid : std_logic;
        signal act_row : natural;
        signal act_out : signed(DENSE_W - 1 downto 0);
    begin
        enable(k) <= '1' when layer = k and state /= IDLE else '0';

        u_dense : entity work.nn_dense
            generic map (
                ROWS => layer_at(LAYER_ROWS, k),
                G_LANES => G_LANES,
                ACC_W => ACC_W,
                MULT => layer_at(LAYER_MULT, k),
                SHIFT => layer_at(LAYER_SHIFT, k),
                OUT_W => DENSE_W,
                ROUNDING => ROUNDING,
                BIAS_FILE => MEM_DIR & "layer" & integer'image(k) & "_bias.mem"
            )
            port map (
                clk_i => clk_i,
                init_i => init_i,
                enable_i => enable(k),
                res_valid_i => res_valid,
                res_row_i => res_row,
                res_i => res,
                out_valid_o => dense_valid,
                out_row_o => dense_row,
                out_o => dense_out,
                busy_o => dense_busy(k)
            );

        u_act : entity work.nn_activation
            generic map (G_ACT => LAYER_ACT(LAYER_ACT'low + k), W => DENSE_W)
            port map (
                valid_i => dense_valid,
                row_i => dense_row,
                x_i => dense_out,
                valid_o => act_valid,
                row_o => act_row,
                y_o => act_out
            );

        gen_hidden : if HIDDEN generate
            buf_wr_en(k + 1) <= act_valid;
            buf_wr_row(k + 1) <= act_row;
            buf_wr_data(k + 1) <= resize(act_out, ACT_W);
        end generate;

        gen_last : if not HIDDEN generate
            out_valid <= act_valid;
            out_row <= act_row;
            out_val <= resize(act_out, OUT_W);
        end generate;
    end generate;

    busy_o <= '0' when state = IDLE else '1';

    -- ------------------------------------------------------------------------
    -- Sequencing
    -- ------------------------------------------------------------------------
    process(clk_i)
        procedure start_layer(k : natural) is
        begin
            layer <= k;
            core_rows <= layer_at(LAYER_ROWS, k);
            core_cols <= layer_at(LAYER_COLS, k);
            core_base <= to_unsigned(layer_at(LAYER_BASE, k), W_ADDR_W);
            core_start <= '1';
            if k = 0 then
                core_new_pass <= '1';
            else
                core_new_pass <= '0';
            end if;
            core_done_seen <= '0';
            state <= RUN;
        end procedure;
    begin
        if rising_edge(clk_i) then
            core_start <= '0';
            done_o <= '0';

            if out_valid = '1' then
                out_o(out_row) <= out_val;
            end if;

            if init_i = '1' then
                state <= IDLE;
                layer <= 0;
            else
                case state is
                    when IDLE =>
                        if start_i = '1' then
                            start_layer(0);
                        end if;

                    -- The core computes the layer while its output stage
                    -- drains each group.
                    when RUN =>
                        if core_done = '1' then
                            core_done_seen <= '1';
                        end if;
                        if (core_done = '1' or core_done_seen = '1')
                            and dense_busy(layer) = '0' then
                            state <= SETTLE;
                        end if;

                    -- One cycle for the last activation write to land.
                    when SETTLE =>
                        if layer = LAST then
                            state <= FINISH;
                        else
                            start_layer(layer + 1);
                        end if;

                    when FINISH =>
                        done_o <= '1';
                        state <= IDLE;
                end case;
            end if;
        end if;
    end process;

end architecture rtl;
