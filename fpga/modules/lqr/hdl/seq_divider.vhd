--------------------------------------------------------------------------------
--  File:   seq_divider.vhd
--  Desc:   An unsigned restoring divider, one quotient bit per cycle.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Sequential divider
--
-- start_i takes num_i and den_i; NUM_W edges later done_o pulses with
-- quot_o = floor(num_i / den_i), held until the next start. No DSPs: one
-- DEN_W + 1 bit subtractor. Dividing by zero gives all ones.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity seq_divider is
    generic (
        NUM_W : positive := 32;
        DEN_W : positive := 32
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        num_i : in unsigned(NUM_W - 1 downto 0);
        den_i : in unsigned(DEN_W - 1 downto 0);

        quot_o : out unsigned(NUM_W - 1 downto 0);
        busy_o : out std_logic;
        done_o : out std_logic := '0'
    );
end entity seq_divider;

architecture rtl of seq_divider is
    signal busy : std_logic := '0';
    signal bits_left : natural range 0 to NUM_W := 0;
    signal num, quot : unsigned(NUM_W - 1 downto 0) := (others => '0');
    signal den : unsigned(DEN_W - 1 downto 0) := (others => '0');
    signal remainder : unsigned(DEN_W downto 0) := (others => '0');
begin
    assert NUM_W >= 2
        report "seq_divider: NUM_W must be at least 2" severity failure;

    quot_o <= quot;
    busy_o <= busy;

    process(clk_i)
        variable trial : unsigned(DEN_W + 1 downto 0);
    begin
        if rising_edge(clk_i) then
            done_o <= '0';

            if init_i = '1' then
                busy <= '0';
            elsif busy = '0' then
                if start_i = '1' then
                    num <= num_i;
                    den <= den_i;
                    remainder <= (others => '0');
                    bits_left <= NUM_W;
                    busy <= '1';
                end if;
            else
                -- Bring down the next numerator bit, subtract if it fits.
                trial := remainder & num(NUM_W - 1);
                num <= shift_left(num, 1);
                if trial >= resize(den, trial'length) then
                    remainder <= resize(
                        trial - resize(den, trial'length), DEN_W + 1
                    );
                    quot <= quot(NUM_W - 2 downto 0) & '1';
                else
                    remainder <= resize(trial, DEN_W + 1);
                    quot <= quot(NUM_W - 2 downto 0) & '0';
                end if;
                if bits_left = 1 then
                    busy <= '0';
                    done_o <= '1';
                end if;
                bits_left <= bits_left - 1;
            end if;
        end if;
    end process;

end architecture rtl;
