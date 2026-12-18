--------------------------------------------------------------------------------
--  File:   nn_network.vhd
--  Desc:   A complete feed-forward network: normalise, MLP, de-normalise.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- A VHDL Neural Network
--
-- A reusable network which can stand on its own with no controller around it.
--
-- On start_i, input values are optionally normalised and then passed
-- through each of the layers and activation functions,
-- where they are then optionally denormalised.
--
-- Each stage starts on the previous stages's done,
-- so a pass takes network_cycles to complete.
--
-- done_o pulses when y_o holds the result.
-- A start_i while busy_o is high is ignored.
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

entity nn_network is
    generic (
        -- Inputs and their normalisation
        N_INPUTS : positive := 24;
        IN_W : positive := 48;
        IN_MEAN : integer_vector := (0 => 0);
        IN_MULT : integer_vector := (0 => 1);
        IN_SHIFT : integer_vector := (0 => 0);
        ACT_BITS : positive := 19; -- Normalised inputs, saturated
        G_NORMALISE : boolean := true; -- normalise inputs?

        -- Layers (nn_mlp)
        N_LAYERS : positive := 3;
        LAYER_ROWS : integer_vector := (0 => 1);
        LAYER_COLS : integer_vector := (0 => 1);
        LAYER_BASE : integer_vector := (0 => 0);
        LAYER_MULT : integer_vector := (0 => 1);
        LAYER_SHIFT : integer_vector := (0 => 0);
        LAYER_OUT_W : integer_vector := (0 => 24);
        LAYER_ACT : nn_act_vec := (0 => ACT_NONE);
        G_LANES : positive := 16;
        ACT_W : positive := 24;
        WEIGHT_W : positive := 16;
        ACC_W : positive := 48;
        WEIGHT_DEPTH : positive := 2048;
        RAW_W : positive := 37; -- The last layer's raw outputs

        -- Outputs and their de-normalisation
        G_DENORMALISE : boolean := true; -- de-normalise outputs?
        OUT_BITS : positive := 32;
        OUT_W : positive := 37;
        OUT_MULT : integer_vector := (0 => 1);
        OUT_SHIFT : integer_vector := (0 => 0);
        OUT_OFFSET : integer_vector := (0 => 0);
        ROUNDING : round_mode := HALF_AWAY;
        MEM_DIR : string := "" -- Prefix of the generated .mem files
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        x_i : in acc_array(0 to N_INPUTS - 1)(IN_W - 1 downto 0);

        -- Weight replacement (the DMA path)
        wr_lane_i : in natural range 0 to G_LANES - 1;
        wr_addr_i : in unsigned(ceil_log2(WEIGHT_DEPTH) - 1 downto 0);
        wr_data_i : in signed(WEIGHT_W - 1 downto 0);
        wr_en_i : in std_logic;
        commit_i : in std_logic;
        gen_o : out unsigned(GEN_W - 1 downto 0);

        y_o : out acc_array(0 to LAYER_ROWS(LAYER_ROWS'high) - 1)
            (OUT_W - 1 downto 0);
        busy_o : out std_logic;
        done_o : out std_logic
    );
end entity nn_network;

architecture rtl of nn_network is
    -- Constants
    constant N_OUTPUTS : positive := LAYER_ROWS(LAYER_ROWS'high);

    -- Signals
    signal in_addr : natural range 0 to N_INPUTS - 1;
    signal in_data : signed(ACT_W - 1 downto 0);
    signal in_en : std_logic;
    signal norm_done, mlp_done, mlp_busy : std_logic;
    signal mlp_start : std_logic := '0';
    signal raw : acc_array(0 to N_OUTPUTS - 1)(RAW_W - 1 downto 0);
    signal busy : std_logic := '0';
    signal done : std_logic;
    signal go : std_logic; -- start_i, accepted

begin
    assert G_DENORMALISE or OUT_W >= RAW_W
        report "nn_network: without G_DENORMALISE, OUT_W must hold RAW_W"
        severity failure;
    assert false
        report cost_line(
            "nn_network",
            network_cycles(
                N_INPUTS, LAYER_ROWS, LAYER_COLS, G_LANES, ACT_W, WEIGHT_W,
                G_DENORMALISE
            ),
            network_dsp(
                G_NORMALISE, IN_W, IN_MULT, IN_SHIFT, G_LANES, ACT_W,
                WEIGHT_W, ACC_W, LAYER_MULT, G_DENORMALISE, RAW_W, OUT_MULT,
                OUT_SHIFT
            ),
            network_bram18(
                G_LANES, WEIGHT_DEPTH, WEIGHT_W, ACT_W, ACC_W, N_INPUTS,
                LAYER_ROWS
            )
        )
        severity note;

    gen_normalise : if G_NORMALISE generate
        u_normalise : entity work.nn_normalise
            generic map (
                N_INPUTS => N_INPUTS,
                IN_W => IN_W,
                OUT_BITS => ACT_BITS,
                OUT_W => ACT_W,
                MEAN => IN_MEAN,
                MULT => IN_MULT,
                SHIFT => IN_SHIFT,
                ROUNDING => ROUNDING
            )
            port map (
                clk_i => clk_i,
                init_i => init_i,
                start_i => go,
                x_i => x_i,
                wr_addr_o => in_addr,
                wr_data_o => in_data,
                wr_en_o => in_en,
                done_o => norm_done
            );
    end generate;

    -- If the inputs are already on the grid write one a cycle,
    -- so a pass takes the same number of cycles as if it was normalised:
    -- each input is issued, saturated, then held as long as nn_normalise's
    -- scale pipe would take.
    gen_load : if not G_NORMALISE generate
        signal loading : std_logic := '0';
        signal slot : natural range 0 to N_INPUTS - 1 := 0;
        signal vals : acc_array(0 to N_INPUTS - 1)(IN_W - 1 downto 0);

        -- The issued input, then the saturated input waiting its turn.
        signal issue_valid : std_logic := '0';
        signal issue_last : std_logic := '0';
        signal issue_slot : natural range 0 to N_INPUTS - 1 := 0;
        signal issue_x : signed(IN_W - 1 downto 0) := (others => '0');

        type data_pipe is array (1 to SCALE_LATENCY) of
            signed(ACT_W - 1 downto 0);
        type slot_pipe is array (1 to SCALE_LATENCY) of
            natural range 0 to N_INPUTS - 1;
        signal p_valid : std_logic_vector(1 to SCALE_LATENCY)
            := (others => '0');
        signal p_last : std_logic_vector(1 to SCALE_LATENCY)
            := (others => '0');
        signal p_slot : slot_pipe := (others => 0);
        signal p_data : data_pipe := (others => (others => '0'));
    begin
        assert ACT_BITS <= ACT_W
            report "nn_network: ACT_BITS must fit ACT_W" severity failure;

        process(clk_i)
        begin
            if rising_edge(clk_i) then
                issue_valid <= '0';
                in_en <= '0';
                norm_done <= '0';

                if init_i = '1' then
                    loading <= '0';
                    p_valid <= (others => '0');
                else
                    if loading = '0' then
                        if go = '1' then
                            vals <= x_i;
                            slot <= 0;
                            loading <= '1';
                        end if;
                    else
                        -- Issue one input.
                        issue_x <= vals(slot);
                        issue_slot <= slot;
                        issue_valid <= '1';
                        if slot = N_INPUTS - 1 then
                            issue_last <= '1';
                            loading <= '0';
                        else
                            issue_last <= '0';
                            slot <= slot + 1;
                        end if;
                    end if;

                    -- Saturate it, then wait as the scale pipe would.
                    p_valid(1) <= issue_valid;
                    p_last(1) <= issue_last;
                    p_slot(1) <= issue_slot;
                    p_data(1) <= resize(saturate(issue_x, ACT_BITS), ACT_W);
                    for k in 2 to SCALE_LATENCY loop
                        p_valid(k) <= p_valid(k - 1);
                        p_last(k) <= p_last(k - 1);
                        p_slot(k) <= p_slot(k - 1);
                        p_data(k) <= p_data(k - 1);
                    end loop;

                    if p_valid(SCALE_LATENCY) = '1' then
                        in_addr <= p_slot(SCALE_LATENCY);
                        in_data <= p_data(SCALE_LATENCY);
                        in_en <= '1';
                        norm_done <= p_last(SCALE_LATENCY);
                    end if;
                end if;
            end if;
        end process;
    end generate;

    u_mlp : entity work.nn_mlp
        generic map (
            N_INPUTS => N_INPUTS,
            N_LAYERS => N_LAYERS,
            LAYER_ROWS => LAYER_ROWS,
            LAYER_COLS => LAYER_COLS,
            LAYER_BASE => LAYER_BASE,
            LAYER_MULT => LAYER_MULT,
            LAYER_SHIFT => LAYER_SHIFT,
            LAYER_OUT_W => LAYER_OUT_W,
            LAYER_ACT => LAYER_ACT,
            G_LANES => G_LANES,
            ACT_W => ACT_W,
            WEIGHT_W => WEIGHT_W,
            ACC_W => ACC_W,
            WEIGHT_DEPTH => WEIGHT_DEPTH,
            OUT_W => RAW_W,
            ROUNDING => ROUNDING,
            MEM_DIR => MEM_DIR
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            in_wr_addr_i => in_addr,
            in_wr_data_i => in_data,
            in_wr_en_i => in_en,
            wr_lane_i => wr_lane_i,
            wr_addr_i => wr_addr_i,
            wr_data_i => wr_data_i,
            wr_en_i => wr_en_i,
            commit_i => commit_i,
            gen_o => gen_o,
            start_i => mlp_start,
            out_o => raw,
            busy_o => mlp_busy,
            done_o => mlp_done
        );

    gen_denormalise : if G_DENORMALISE generate
        signal start : std_logic := '0';
    begin
        u_denormalise : entity work.nn_denormalise
            generic map (
                N_OUTPUTS => N_OUTPUTS,
                IN_W => RAW_W,
                OUT_BITS => OUT_BITS,
                OUT_W => OUT_W,
                MULT => OUT_MULT,
                SHIFT => OUT_SHIFT,
                OFFSET => OUT_OFFSET,
                ROUNDING => ROUNDING
            )
            port map (
                clk_i => clk_i,
                init_i => init_i,
                start_i => start,
                x_i => raw,
                y_o => y_o,
                done_o => done
            );

        process(clk_i)
        begin
            if rising_edge(clk_i) then
                start <= mlp_done and not init_i;
            end if;
        end process;
    end generate;

    gen_raw : if not G_DENORMALISE generate
        gen_out : for k in 0 to N_OUTPUTS - 1 generate
            y_o(k) <= resize(raw(k), OUT_W);
        end generate;
        done <= mlp_done;
    end generate;

    -- Each stage starts on the edge after the previous one's done,
    -- as a sequencer around the stages would.
    process(clk_i)
    begin
        if rising_edge(clk_i) then
            mlp_start <= norm_done and not init_i;
            if init_i = '1' then
                busy <= '0';
            elsif go = '1' then
                busy <= '1';
            elsif done = '1' then
                busy <= '0';
            end if;
        end if;
    end process;

    -- Idle from the edge that raises done.
    busy_o <= busy and not done;
    go <= start_i and not (busy and not done);
    done_o <= done;

end architecture rtl;
