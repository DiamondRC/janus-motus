--------------------------------------------------------------------------------
--  File:   nn_activation.vhd
--  Desc:   A layer's activation, chosen by generic.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Activation
--
-- Applies the activation G_ACT to a dense layer's output stream,
-- row and valid passed through.
-- 
-- Each activation is its own entity.
-- Adding one is a new nn_act_t value, its entity and a generate branch here.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.nn_act_types.all;

entity nn_activation is
    generic (
        G_ACT : nn_act_t := ACT_RELU; -- Pass activations here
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
end entity nn_activation;

architecture rtl of nn_activation is
begin
    gen_none : if G_ACT = ACT_NONE generate
        valid_o <= valid_i;
        row_o <= row_i;
        y_o <= x_i;
    end generate;

    gen_relu : if G_ACT = ACT_RELU generate
        u_relu : entity work.nn_relu
            generic map (W => W)
            port map (
                valid_i => valid_i,
                row_i => row_i,
                x_i => x_i,
                valid_o => valid_o,
                row_o => row_o,
                y_o => y_o
            );
    end generate;

end architecture rtl;
