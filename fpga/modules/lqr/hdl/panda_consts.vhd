--------------------------------------------------------------------------------
--  File:   panda_consts.vhd
--  Desc:   PandA: Zynq-7000 XC7Z030, DSP48E1.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Board constants
--
-- One package per board, all named panda_consts: a build selects its board
-- by compiling src/boards/<board>/ and no other board's directory.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package panda_consts is
    constant BOARD_NAME : string := "panda1";

    -- The PandA bus and master clock
    constant PANDA_PORT_SIZE : natural := 32;
    constant MASTER_CLK_HZ : positive := 125_000_000;
    constant MASTER_CLK_PERIOD : time := 8 ns; -- 1 / MASTER_CLK_HZ

    -- DSP48E1 operands and accumulator (signed)
    constant DSP_COEFF_W : natural := 25; -- A port, into the multiplier
    constant DSP_DATA_W : natural := 18; -- B port
    constant DSP_ACC_W : natural := 48; -- P accumulator
    constant DSP_ACCUM_GUARD : natural :=
        DSP_ACC_W - DSP_COEFF_W - DSP_DATA_W; -- Products P holds unwrapped
end package panda_consts;
