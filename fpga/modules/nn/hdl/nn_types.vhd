--------------------------------------------------------------------------------
--  File:   nn_types.vhd
--  Desc:   Widths, per-axis types and the tick cost of the neural-network
--          controller.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.matrix_consts.all;
use work.nn_consts.all;
use work.nn_report.all;

package nn_types is
    -- Widths
    constant NN_POS_W : positive := 42; -- Q.NN_POS_FRAC nm, as cond_input
    constant NN_CMD_W : positive := 24; -- Q.NN_CMD_FRAC counts
    constant NN_DAC_W : positive := 16; -- Whole counts
    constant NN_ACT_W : positive := 24; -- Network activations and inputs
    -- The network's raw output before its saturation to NN_RAW_BITS,
    -- which follows the integral path's addition.
    constant NN_NET_W : positive := NN_RAW_BITS + 8;
    -- A normalisation input before scaling: the widest feature.
    constant NN_FEATURE_W : positive := 48;

    -- Per-axis vectors, as the generic blocks' acc_array ports take them
    subtype nn_pos_vec is acc_array(0 to NN_AXES - 1)(NN_POS_W - 1 downto 0);
    subtype nn_cmd_vec is acc_array(0 to NN_AXES - 1)(NN_CMD_W - 1 downto 0);
    subtype nn_dac_vec is acc_array(0 to NN_AXES - 1)(NN_DAC_W - 1 downto 0);
    subtype nn_net_vec is acc_array(0 to NN_AXES - 1)(NN_NET_W - 1 downto 0);

    -- The servo rate the network was trained at.
    constant NN_SERVO_HZ : positive := 10_000;

    -- The controller's stages:
    -- features, error memory, normalisation, the network, output.
    constant NN_STAGES : positive := 4;

    -- Cycles from a tick to valid_o: each stage, plus its handshake.
    constant NN_TICK_CYCLES : natural := features_cycles(NN_AXES)
        + error_memory_cycles(NN_AXES, NN_TAPS)
        + network_cycles(
            NN_AXES * NN_SLOTS, NN_LAYER_ROWS, NN_LAYER_COLS, NN_LANES,
            NN_ACT_W, NN_WEIGHT_BITS, false
        )
        + output_cycles(NN_AXES)
        + NN_STAGES * STAGE_HANDSHAKE;

    -- Shaping functions (nn_pwl): one in nn_features, one in nn_output.
    constant NN_SHAPERS : positive := 2;

    -- DSP48E1 cells and RAMB18 blocks: every stage, the network's core,
    -- buffers and dense stages and the two shaping functions.
    constant NN_DSP : natural :=
        features_dsp(
            NN_POS_W, NN_HOLD_GAIN, NN_CLIP_TO_MULT, NN_CLIP_FROM_MULT,
            NN_TANH_BITS
        )
        + error_memory_dsp(
            NN_POS_W, NN_TAP_BITS, NN_DECAY, NN_GAIN, NN_INTEGRAL_GAIN
        )
        + network_dsp(
            true, NN_FEATURE_W, NN_INPUT_MULT, NN_INPUT_SHIFT, NN_LANES,
            NN_ACT_W, NN_WEIGHT_BITS, NN_ACC_BITS, NN_LAYER_MULT, false,
            NN_NET_W, (0 => 1), (0 => 0)
        )
        + output_dsp(
            NN_TAP_BITS, NN_INTEGRAL_MULT, NN_INTEGRAL_SHIFT, NN_TANH_BITS,
            NN_SAFE_LO, NN_SAFE_HI
        )
        + NN_SHAPERS * pwl_dsp(NN_TANH_BITS, NN_TANH_SEG_SHIFT);
    constant NN_BRAM18 : natural :=
        network_bram18(
            NN_LANES, NN_WEIGHT_DEPTH, NN_WEIGHT_BITS, NN_ACT_W, NN_ACC_BITS,
            NN_AXES * NN_SLOTS, NN_LAYER_ROWS
        )
        + NN_SHAPERS * pwl_bram18(NN_TANH_SEGMENTS, NN_TANH_BITS);
end package nn_types;
