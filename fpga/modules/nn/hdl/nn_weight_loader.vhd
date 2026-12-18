--------------------------------------------------------------------------------
--  File:   nn_weight_loader.vhd
--  Desc:   Streams replacement weights into the neural-network engine.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Weight loader
--
-- The hook for loading weights at run time (the DMA or table path).
-- Only the weights are replaced: biases and scales are built in.
--
-- start_i begins an image, then each word_valid_i writes word_i to the
-- next address of the current lane's idle bank, moving to the next lane
-- after DEPTH words, so the stream is each lane's DEPTH-word bank
-- (the generated weights_lane<l>.mem files, padded) in lane order.
--
-- commit_i requests the swap, taken as the engine's next pass starts,
-- and the engine's gen_o count confirms it. Only a complete image
-- commits, once: a commit before the image is complete, or a word past
-- its end, is refused with an error_o pulse, and the idle bank stays
-- unused until a fresh image completes.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.num_utils.all;

entity nn_weight_loader is
    generic (
        G_LANES : positive := 16;
        DEPTH : positive := 2048; -- Words per lane bank
        WEIGHT_W : positive := 16
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        word_i : in signed(WEIGHT_W - 1 downto 0);
        word_valid_i : in std_logic;
        commit_i : in std_logic;

        wr_lane_o : out natural range 0 to G_LANES - 1 := 0;
        wr_addr_o : out unsigned(ceil_log2(DEPTH) - 1 downto 0);
        wr_data_o : out signed(WEIGHT_W - 1 downto 0);
        wr_en_o : out std_logic := '0';
        commit_o : out std_logic := '0';
        error_o : out std_logic := '0' -- A refused word or commit
    );
end entity nn_weight_loader;

architecture rtl of nn_weight_loader is
    signal lane : natural range 0 to G_LANES - 1 := 0;
    signal addr : natural range 0 to DEPTH - 1 := 0;
    signal complete : std_logic := '0'; -- every word of the image written
    signal ended : std_logic := '0'; -- no room for another word
begin
    process(clk_i)
    begin
        if rising_edge(clk_i) then
            wr_en_o <= '0';
            commit_o <= '0';
            error_o <= '0';

            if init_i = '1' or start_i = '1' then
                lane <= 0;
                addr <= 0;
                complete <= '0';
                ended <= '0';
            else
                if word_valid_i = '1' then
                    if ended = '1' then
                        error_o <= '1';
                    else
                        wr_lane_o <= lane;
                        wr_addr_o <= to_unsigned(addr, wr_addr_o'length);
                        wr_data_o <= word_i;
                        wr_en_o <= '1';
                        if addr /= DEPTH - 1 then
                            addr <= addr + 1;
                        elsif lane /= G_LANES - 1 then
                            addr <= 0;
                            lane <= lane + 1;
                        else
                            complete <= '1';
                            ended <= '1';
                        end if;
                    end if;
                end if;

                if commit_i = '1' then
                    if complete = '1' then
                        commit_o <= '1';
                        complete <= '0';
                    else
                        error_o <= '1';
                    end if;
                end if;
            end if;
        end if;
    end process;

end architecture rtl;
