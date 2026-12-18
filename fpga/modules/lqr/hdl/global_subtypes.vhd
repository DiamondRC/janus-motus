--------------------------------------------------------------------------------
--  File:   global_subtypes.vhd
--  Desc:   Subtypes shared by the PandA blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;

package global_subtypes is
    subtype panda_port is std_logic_vector(PANDA_PORT_SIZE - 1 downto 0);
end package global_subtypes;
