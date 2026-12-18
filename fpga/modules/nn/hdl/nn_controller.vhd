--------------------------------------------------------------------------------
--  File:   nn_controller.vhd
--  Desc:   A demo PandA neural-network motion controller for the p99 Deltabot.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Neural-network PID-esk demo controller.
--
-- Wraps nn_network and adds the feedforwards and integrator items to
-- the neural network, creating the controller.
--
-- Positions and references arrive in Q.NN_POS_FRAC nm.
-- rest_i is subtracted from both which puts them in the frame the network
-- was trained in.
--
-- Each enabled tick runs
--   nn_features -> nn_error_memory -> nn_normalise -> nn_mlp -> nn_output,
-- and outputs the command (Q.NN_CMD_FRAC counts) and the DAC word with a
-- valid_o pulse. With NN_HIST_TAPS > 0, nn_history adds each axis's past
-- readings and commands to the network's inputs, after the error memory's
-- taps. Its lines fill on the first enabled tick after a disabled one and
-- advance after every enabled tick.
-- 
-- While enable_i is low each tick only tracks the inputs and
-- holds held_i as the command with the error memory empty,
-- so enabling takes over bumplessly from whatever drove the stage
-- (the previous samples give the first velocities).
-- 
-- A tick arriving while busy is dropped and latched in status_o
-- (bit 0 busy, bit 1 error, bit 2 overrun, sticky until init_i),
-- as export_status_reg reports the LQR's state export.
-- The error bit is a weight word or commit the loader refused.
--
-- init_i it zeroes the command at once and holds the controller output
-- at zero for as long as it is high, overruling held_i.
-- Weights loaded at run time survive init_i.
-- The DAC word is always the command rounded to whole counts
-- and saturated,
-- so it behaves as follows: zero on init, held_i while disabled,
-- the network's command while enabled.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.fp_utils.all;
use work.num_utils.all;
use work.matrix_consts.all;
use work.mac_utils.all;
use work.nn_consts.all;
use work.cost_utils.all;
use work.nn_report.all;
use work.nn_types.all;

entity nn_controller is
    generic (
        MEM_DIR : string := ""; -- Prefix of the generated .mem files

        -- Cycles in one servo period: a tick must finish within it.
        -- Can pass other vals in the webui, this value at compile
        -- is used for the model resource report.
        SERVO_CYCLES : positive := MASTER_CLK_HZ / NN_SERVO_HZ
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        tick_i : in std_logic; -- Servo tick
        enable_i : in std_logic;
        pos_i : in nn_pos_vec;
        ref_i : in nn_pos_vec;
        rest_i : in nn_pos_vec;
        held_i : in nn_cmd_vec; -- Command holding the stage while disabled

        -- Weight replacement stream
        w_start_i : in std_logic;
        w_word_i : in signed(NN_WEIGHT_BITS - 1 downto 0);
        w_valid_i : in std_logic;
        w_commit_i : in std_logic;
        gen_o : out unsigned(GEN_W - 1 downto 0);

        command_o : out nn_cmd_vec;
        dac_o : out nn_dac_vec;
        valid_o : out std_logic := '0';
        busy_o : out std_logic;
        status_o : out std_logic_vector(31 downto 0)
    );
end entity nn_controller;

architecture rtl of nn_controller is
    -- Constants
    constant N_INPUTS : positive := NN_AXES * NN_SLOTS;
    constant N_STATE : positive := NN_AXES * NN_TAPS;
    constant HOLD_SHIFT : natural :=
        NN_HOLD_GAIN_FRAC + NN_POS_FRAC - NN_CMD_FRAC;

    -- FSM
    type state_t is (IDLE, FEATURES, MEMORY, NETWORK, OUTPUT);
    signal state : state_t := IDLE;

    -- Tick samples and carried state
    signal pos : nn_pos_vec := (others => (others => '0'));
    signal ref : nn_pos_vec := (others => (others => '0'));
    signal pos_prev : nn_pos_vec := (others => (others => '0'));
    signal ref_prev : nn_pos_vec := (others => (others => '0'));
    signal command : nn_cmd_vec := (others => (others => '0'));

    -- Stage handshakes
    signal features_start, memory_update, memory_clear : std_logic := '0';
    signal network_start, output_start : std_logic := '0';
    signal features_done, memory_done, network_done : std_logic;
    signal output_done, network_busy : std_logic;
    signal overrun : std_logic := '0';

    -- Stage results
    signal clipped, vel, ref_vel : nn_pos_vec;
    signal hold : nn_cmd_vec;
    signal taps : acc_array(0 to N_STATE - 1)(NN_TAP_BITS - 1 downto 0);
    signal integral : acc_array(0 to NN_AXES - 1)(NN_TAP_BITS - 1 downto 0);
    signal net_in : acc_array(0 to N_INPUTS - 1)(NN_FEATURE_W - 1 downto 0);
    signal net : nn_net_vec;
    signal new_command : nn_cmd_vec;

    -- Input history (one slot when there is none, unused)
    constant N_HIST : positive := maximum(NN_AXES * NN_HIST_TAPS, 1);
    signal hist_reads, hist_cmds : acc_array(0 to N_HIST - 1)
        (NN_HIST_BITS - 1 downto 0);
    signal hist_fill, hist_push : std_logic := '0';
    -- The lines start over on the next enabled tick.
    signal hist_fresh : std_logic := '1';

    -- Weight writes
    signal wr_lane : natural range 0 to NN_LANES - 1;
    signal wr_addr : unsigned(ceil_log2(NN_WEIGHT_DEPTH) - 1 downto 0);
    signal wr_data : signed(NN_WEIGHT_BITS - 1 downto 0);
    signal wr_en, commit, load_error : std_logic;

    signal busy : std_logic;

begin
    assert NN_TICK_CYCLES <= SERVO_CYCLES
        report "nn_controller: a tick takes " & integer'image(NN_TICK_CYCLES)
            & " cycles, the servo period is " & integer'image(SERVO_CYCLES)
        severity failure;
    assert false
        report cost_line(
            "nn_controller total", NN_TICK_CYCLES, NN_DSP, NN_BRAM18
        ) & " (servo period " & integer'image(SERVO_CYCLES) & " cycles)"
        severity note;

    busy <= '0' when state = IDLE else '1';
    busy_o <= busy;

    -- ------------------------------------------------------------------------
    -- Stages
    -- ------------------------------------------------------------------------
    u_features : entity work.nn_features
        generic map (
            N_AXES => NN_AXES,
            POS_W => NN_POS_W,
            CMD_W => NN_CMD_W,
            CMD_FRAC => NN_CMD_FRAC,
            HOLD_GAIN => NN_HOLD_GAIN,
            HOLD_SHIFT => HOLD_SHIFT,
            SAFE_LO => NN_SAFE_LO,
            SAFE_HI => NN_SAFE_HI,
            CLIP_TO_MULT => NN_CLIP_TO_MULT,
            CLIP_TO_SHIFT => NN_CLIP_TO_SHIFT,
            CLIP_FROM_MULT => NN_CLIP_FROM_MULT,
            CLIP_FROM_SHIFT => NN_CLIP_FROM_SHIFT,
            PWL_IN_W => NN_RAW_BITS,
            PWL_IN_FRAC => NN_RAW_FRAC,
            PWL_SEGMENTS => NN_TANH_SEGMENTS,
            PWL_SEG_SHIFT => NN_TANH_SEG_SHIFT,
            PWL_TABLE_W => NN_TANH_BITS,
            PWL_END => NN_TANH_END,
            PWL_VALUES_FILE => MEM_DIR & "tanh_values.mem",
            PWL_SLOPES_FILE => MEM_DIR & "tanh_slopes.mem",
            ROUNDING => NN_ROUND
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => features_start,
            pos_i => pos,
            ref_i => ref,
            pos_prev_i => pos_prev,
            ref_prev_i => ref_prev,
            clipped_o => clipped,
            vel_o => vel,
            ref_vel_o => ref_vel,
            hold_o => hold,
            done_o => features_done
        );

    u_memory : entity work.nn_error_memory
        generic map (
            N_AXES => NN_AXES,
            N_TAPS => NN_TAPS,
            IN_W => NN_POS_W,
            IN_FRAC => NN_POS_FRAC,
            STATE_W => NN_TAP_BITS,
            STATE_FRAC => NN_TAP_FRAC,
            COEF_FRAC => NN_COEF_FRAC,
            DECAY => NN_DECAY,
            GAIN => NN_GAIN,
            INTEGRAL_GAIN => NN_INTEGRAL_GAIN,
            INTEGRAL_LIMIT => NN_INTEGRAL_LIMIT,
            ROUNDING => NN_ROUND
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            clear_i => memory_clear,
            update_i => memory_update,
            error_i => clipped,
            taps_o => taps,
            done_o => memory_done
        );

    -- The network's inputs, axis-major:
    -- velocity, reference velocity, clipped error,
    -- command residual (the last command less the hold),
    -- then the error memory's taps.
    gen_inputs : for a in 0 to NN_AXES - 1 generate
        constant BASE : natural := a * NN_SLOTS;
    begin
        -- vel
        net_in(BASE) <= resize(vel(a), NN_FEATURE_W);
        -- ref vel
        net_in(BASE + 1) <= resize(ref_vel(a), NN_FEATURE_W);
        -- clipped err
        net_in(BASE + 2) <= resize(clipped(a), NN_FEATURE_W);
        -- command residual
        net_in(BASE + 3) <=
            resize(command(a), NN_FEATURE_W) - resize(hold(a), NN_FEATURE_W);

        -- err mem
        gen_taps : for k in 0 to NN_TAPS - 1 generate
            net_in(BASE + NN_FEATURES + k) <=
                resize(taps(a * NN_TAPS + k), NN_FEATURE_W);
        end generate;

        integral(a) <= taps(a * NN_TAPS + NN_TAPS - 1);

        -- input history: past readings, then past commands
        gen_hist : for j in 0 to NN_HIST_TAPS - 1 generate
            net_in(BASE + NN_FEATURES + NN_TAPS + j) <=
                resize(hist_reads(a * NN_HIST_TAPS + j), NN_FEATURE_W);
            net_in(BASE + NN_FEATURES + NN_TAPS + NN_HIST_TAPS + j) <=
                resize(hist_cmds(a * NN_HIST_TAPS + j), NN_FEATURE_W);
        end generate;
    end generate;

    gen_history : if NN_HIST_TAPS > 0 generate
        u_history : entity work.nn_history
            generic map (
                N_AXES => NN_AXES,
                TAPS => NN_HIST_TAPS,
                STRIDE => NN_HIST_STRIDE,
                POS_W => NN_POS_W,
                CMD_W => NN_CMD_W,
                OUT_W => NN_HIST_BITS
            )
            port map (
                clk_i => clk_i,
                init_i => init_i,
                fill_i => hist_fill,
                push_i => hist_push,
                pos_i => pos,
                cmd_i => command,
                reads_o => hist_reads,
                cmds_o => hist_cmds
            );
    end generate;

    -- The neural network itself
    u_network : entity work.nn_network
        generic map (
            N_INPUTS => N_INPUTS,
            IN_W => NN_FEATURE_W,
            IN_MEAN => NN_INPUT_MEAN,
            IN_MULT => NN_INPUT_MULT,
            IN_SHIFT => NN_INPUT_SHIFT,
            ACT_BITS => NN_INPUT_BITS,
            G_NORMALISE => true,
            N_LAYERS => NN_LAYERS,
            LAYER_ROWS => NN_LAYER_ROWS,
            LAYER_COLS => NN_LAYER_COLS,
            LAYER_BASE => NN_LAYER_BASE,
            LAYER_MULT => NN_LAYER_MULT,
            LAYER_SHIFT => NN_LAYER_SHIFT,
            LAYER_OUT_W => NN_LAYER_OUT_BITS,
            LAYER_ACT => NN_LAYER_ACT,
            G_LANES => NN_LANES,
            ACT_W => NN_ACT_W,
            WEIGHT_W => NN_WEIGHT_BITS,
            ACC_W => NN_ACC_BITS,
            WEIGHT_DEPTH => NN_WEIGHT_DEPTH,
            RAW_W => NN_NET_W,
            -- The raw output feeds the controller's own output stage.
            G_DENORMALISE => false,
            OUT_W => NN_NET_W,
            ROUNDING => NN_ROUND,
            MEM_DIR => MEM_DIR
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => network_start,
            x_i => net_in,
            wr_lane_i => wr_lane,
            wr_addr_i => wr_addr,
            wr_data_i => wr_data,
            wr_en_i => wr_en,
            commit_i => commit,
            gen_o => gen_o,
            y_o => net,
            busy_o => network_busy,
            done_o => network_done
        );

    -- Translate the output of the nn to DACs
    u_output : entity work.nn_output
        generic map (
            N_AXES => NN_AXES,
            NET_W => NN_NET_W,
            STATE_W => NN_TAP_BITS,
            INTEGRAL_MULT => NN_INTEGRAL_MULT,
            INTEGRAL_SHIFT => NN_INTEGRAL_SHIFT,
            OUTPUT_FRAC => NN_OUTPUT_FRAC,
            CMD_W => NN_CMD_W,
            CMD_FRAC => NN_CMD_FRAC,
            SAFE_LO => NN_SAFE_LO,
            SAFE_HI => NN_SAFE_HI,
            PWL_IN_W => NN_RAW_BITS,
            PWL_IN_FRAC => NN_RAW_FRAC,
            PWL_SEGMENTS => NN_TANH_SEGMENTS,
            PWL_SEG_SHIFT => NN_TANH_SEG_SHIFT,
            PWL_TABLE_W => NN_TANH_BITS,
            PWL_END => NN_TANH_END,
            PWL_VALUES_FILE => MEM_DIR & "tanh_values.mem",
            PWL_SLOPES_FILE => MEM_DIR & "tanh_slopes.mem",
            ROUNDING => NN_ROUND
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => output_start,
            net_i => net,
            integral_i => integral,
            hold_i => hold,
            command_o => new_command,
            done_o => output_done
        );

    u_loader : entity work.nn_weight_loader
        generic map (
            G_LANES => NN_LANES,
            DEPTH => NN_WEIGHT_DEPTH,
            WEIGHT_W => NN_WEIGHT_BITS
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            start_i => w_start_i,
            word_i => w_word_i,
            word_valid_i => w_valid_i,
            commit_i => w_commit_i,
            wr_lane_o => wr_lane,
            wr_addr_o => wr_addr,
            wr_data_o => wr_data,
            wr_en_o => wr_en,
            commit_o => commit,
            error_o => load_error
        );

    u_status : entity work.export_status_reg
        port map (
            clk_i => clk_i,
            init_i => init_i,
            busy_i => busy,
            error_i => load_error,
            overrun_i => overrun,
            status_o => status_o
        );

    -- ------------------------------------------------------------------------
    -- Sequencing
    -- ------------------------------------------------------------------------
    process(clk_i)
    begin
        if rising_edge(clk_i) then
            features_start <= '0';
            memory_update <= '0';
            memory_clear <= '0';
            network_start <= '0';
            output_start <= '0';
            valid_o <= '0';
            overrun <= '0';
            -- One cycle after the tick is sampled (pos holds its reading,
            -- command the held one), or after the command is out.
            hist_fill <= '0';
            hist_push <= '0';

            if init_i = '1' then
                state <= IDLE;
                command <= (others => (others => '0'));
                hist_fresh <= '1';
            else
                case state is
                    when IDLE =>
                        if tick_i = '1' then
                            for a in 0 to NN_AXES - 1 loop
                                pos(a) <= pos_i(a) - rest_i(a);
                                ref(a) <= ref_i(a) - rest_i(a);
                            end loop;
                            if enable_i = '1' then
                                features_start <= '1';
                                hist_fill <= hist_fresh;
                                hist_fresh <= '0';
                                state <= FEATURES;
                            else
                                -- Track the inputs and hold, ready to take
                                -- over.
                                for a in 0 to NN_AXES - 1 loop
                                    pos_prev(a) <= pos_i(a) - rest_i(a);
                                    ref_prev(a) <= ref_i(a) - rest_i(a);
                                end loop;
                                command <= held_i;
                                memory_clear <= '1';
                                hist_fresh <= '1';
                            end if;
                        end if;

                    when FEATURES =>
                        if features_done = '1' then
                            memory_update <= '1';
                            state <= MEMORY;
                        end if;

                    when MEMORY =>
                        if memory_done = '1' then
                            network_start <= '1';
                            state <= NETWORK;
                        end if;

                    when NETWORK =>
                        if network_done = '1' then
                            output_start <= '1';
                            state <= OUTPUT;
                        end if;

                    when OUTPUT =>
                        if output_done = '1' then
                            command <= new_command;
                            pos_prev <= pos;
                            ref_prev <= ref;
                            hist_push <= '1';
                            valid_o <= '1';
                            state <= IDLE;
                        end if;
                end case;

                if tick_i = '1' and state /= IDLE then
                    overrun <= '1';
                end if;
            end if;
        end if;
    end process;

    command_o <= command;
    gen_dac : for a in 0 to NN_AXES - 1 generate
        dac_o(a) <= saturate(
            round_half_away(command(a), NN_CMD_FRAC, NN_CMD_W), NN_DAC_W
        );
    end generate;

end architecture rtl;
