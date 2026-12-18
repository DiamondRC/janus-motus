--------------------------------------------------------------------------------
--  File:   nn_history.vhd
--  Desc:   Decimated input history (delay lines) for the neural-network
--          controller.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Input history
--
-- Per axis two delay lines of SPAN = TAPS * STRIDE ticks, newest first:
-- the reading and the command (before the DAC's rounding). Slot i holds
-- tick k-1-i, so the sample STRIDE*j ticks back sits at slot STRIDE*j-1.
--
-- The outputs are combinational on the lines and the present inputs:
--   reads_o(a, j) = read_line(a, STRIDE*j-1) - pos_i(a)
--   cmds_o(a, j)  = cmd_line(a, STRIDE*j-1)  - cmd_i(a)
-- for j = 1..TAPS, each saturated to OUT_W. While a tick runs, pos_i is
-- its reading and cmd_i the previous tick's command.
--
-- fill_i loads every slot with pos_i and cmd_i, so each output is zero:
-- the controller does it on its first enabled tick, so taking over is
-- bumpless. push_i shifts pos_i and cmd_i in once the tick's command is
-- out, the controller then holding the new command on cmd_i.
--
-- Outputs are axis-major: tap j (from 1) of axis a at a * TAPS + j - 1.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.matrix_consts.all;

entity nn_history is
    generic (
        N_AXES : positive := 3;
        TAPS : positive := 8;
        STRIDE : positive := 5;
        POS_W : positive := 42;
        CMD_W : positive := 24;
        OUT_W : positive := 32
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        fill_i : in std_logic;
        push_i : in std_logic;
        pos_i : in acc_array(0 to N_AXES - 1)(POS_W - 1 downto 0);
        cmd_i : in acc_array(0 to N_AXES - 1)(CMD_W - 1 downto 0);

        reads_o : out acc_array(0 to N_AXES * TAPS - 1)(OUT_W - 1 downto 0);
        cmds_o : out acc_array(0 to N_AXES * TAPS - 1)(OUT_W - 1 downto 0)
    );
end entity nn_history;

architecture rtl of nn_history is
    -- Constants
    constant SPAN : positive := TAPS * STRIDE;
    constant N_SLOTS : positive := N_AXES * SPAN;

    -- Lines, axis-major: slot i of axis a at a * SPAN + i.
    signal read_line : acc_array(0 to N_SLOTS - 1)(POS_W - 1 downto 0)
        := (others => (others => '0'));
    signal cmd_line : acc_array(0 to N_SLOTS - 1)(CMD_W - 1 downto 0)
        := (others => (others => '0'));

begin
    gen_axes : for a in 0 to N_AXES - 1 generate
        gen_taps : for j in 1 to TAPS generate
            constant SLOT : natural := a * SPAN + STRIDE * j - 1;
        begin
            reads_o(a * TAPS + j - 1) <= saturate(
                resize(read_line(SLOT), POS_W + 1)
                    - resize(pos_i(a), POS_W + 1),
                OUT_W
            );
            cmds_o(a * TAPS + j - 1) <= saturate(
                resize(cmd_line(SLOT), CMD_W + 1)
                    - resize(cmd_i(a), CMD_W + 1),
                OUT_W
            );
        end generate;
    end generate;

    process(clk_i)
    begin
        if rising_edge(clk_i) then
            if init_i = '1' then
                read_line <= (others => (others => '0'));
                cmd_line <= (others => (others => '0'));
            elsif fill_i = '1' then
                for a in 0 to N_AXES - 1 loop
                    for i in 0 to SPAN - 1 loop
                        read_line(a * SPAN + i) <= pos_i(a);
                        cmd_line(a * SPAN + i) <= cmd_i(a);
                    end loop;
                end loop;
            elsif push_i = '1' then
                for a in 0 to N_AXES - 1 loop
                    read_line(a * SPAN) <= pos_i(a);
                    cmd_line(a * SPAN) <= cmd_i(a);

                    for i in 1 to SPAN - 1 loop
                        read_line(a * SPAN + i) <= read_line(a * SPAN + i - 1);
                        cmd_line(a * SPAN + i) <= cmd_line(a * SPAN + i - 1);
                    end loop;
                end loop;
            end if;
        end if;
    end process;

end architecture rtl;
