--------------------------------------------------------------------------------
--  File:   nn_relu.vhd
--  Desc:   The ReLU activation of the neural-network controller.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- ReLU
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity nn_relu is
    generic (
        W : positive := 24
    );
    port (
        valid_i : in std_logic;
        row_i : in natural;
        x_i : in signed(W - 1 downto 0);

        valid_o : out std_logic;
        row_o : out natural;
        y_o : out signed(W - 1 downto 0)
    );
end entity nn_relu;

architecture rtl of nn_relu is
begin
    valid_o <= valid_i;
    row_o <= row_i;
    y_o <= (others => '0') when x_i(x_i'high) = '1' else x_i;
end architecture rtl;
