--------------------------------------------------------------------------------
--  File:   nn_scale_pipe.vhd
--  Desc:   The pipelined scaling stage of the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Scale pipe
--
-- One result per cycle, SCALE_LATENCY cycles after its operands:
--              y = saturate(rescale((a + b) * m, SHIFT) + c, OUT_BITS),
-- rounded by ROUNDING and stored in OUT_W.
--
-- Each stage holds at most one carry chain, so the whole runs at the PandA
-- clock: the sum, the multiplier's input, product and output registers (the
-- DSP48's own), the rounding, the offset, the saturation.
-- A per-entry shift is brought to one SHIFT by common_mults (nn_report).
--
-- tag_i travels with its operands, for the caller to tell results apart.
-- busy_o is high while any result is on its way.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.fp_utils.all;
use work.nn_report.all;

entity nn_scale_pipe is
    generic (
        A_W : positive := 48;
        B_W : positive := 48;
        M_W : positive := 18;
        C_W : positive := 24;
        SHIFT : natural := 0;
        OUT_BITS : positive := 24;
        OUT_W : positive := 24;
        TAG_W : positive := 1;
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        valid_i : in std_logic;
        tag_i : in std_logic_vector(TAG_W - 1 downto 0);
        a_i : in signed(A_W - 1 downto 0);
        b_i : in signed(B_W - 1 downto 0);
        m_i : in signed(M_W - 1 downto 0);
        c_i : in signed(C_W - 1 downto 0);

        valid_o : out std_logic;
        tag_o : out std_logic_vector(TAG_W - 1 downto 0);
        busy_o : out std_logic;
        y_o : out signed(OUT_W - 1 downto 0) := (others => '0')
    );
end entity nn_scale_pipe;

architecture rtl of nn_scale_pipe is
    -- Constants
    constant SUM_W : positive := maximum(A_W, B_W) + 1;
    constant PROD_W : positive := SUM_W + M_W;
    constant WIDE_W : positive := maximum(PROD_W, C_W) + 1;
    constant LATENCY : natural := SCALE_LATENCY;

    -- Data, stage by stage
    signal sum, sum_r : signed(SUM_W - 1 downto 0) := (others => '0');
    signal m_r, m_rr : signed(M_W - 1 downto 0) := (others => '0');
    signal prod, prod_r : signed(PROD_W - 1 downto 0) := (others => '0');
    signal rounded, total : signed(WIDE_W - 1 downto 0) := (others => '0');

    -- The offset, waiting for the rounded product.
    type c_pipe is array (1 to 5) of signed(C_W - 1 downto 0);
    signal c : c_pipe := (others => (others => '0'));

    -- Valid and tag, stage k holding the sample k cycles old.
    type tag_pipe is array (1 to LATENCY) of
        std_logic_vector(TAG_W - 1 downto 0);
    signal valid : std_logic_vector(1 to LATENCY) := (others => '0');
    signal tag : tag_pipe := (others => (others => '0'));

begin
    assert LATENCY = 7
        report "nn_scale_pipe: SCALE_LATENCY must count its seven stages"
        severity failure;
    assert SHIFT < PROD_W
        report "nn_scale_pipe: SHIFT must be below the product's width"
        severity failure;
    assert OUT_BITS <= OUT_W
        report "nn_scale_pipe: OUT_BITS must fit OUT_W" severity failure;

    process(clk_i)
    begin
        if rising_edge(clk_i) then
            -- Stage 1: the sum.
            sum <= resize(a_i, SUM_W) + resize(b_i, SUM_W);
            m_r <= m_i;
            c(1) <= c_i;

            -- Stages 2-4: the multiplier's input, product and output
            -- registers, for the DSP48 to absorb.
            sum_r <= sum;
            m_rr <= m_r;
            prod <= sum_r * m_rr;
            prod_r <= prod;

            -- Stage 5: round.
            rounded <= rescale(prod_r, SHIFT, WIDE_W, ROUNDING);

            -- Stage 6: the offset.
            total <= rounded + resize(c(5), WIDE_W);

            -- Stage 7: saturate.
            y_o <= resize(saturate(total, OUT_BITS), OUT_W);

            for k in 2 to 5 loop
                c(k) <= c(k - 1);
            end loop;

            if init_i = '1' then
                valid <= (others => '0');
            else
                valid(1) <= valid_i;
                for k in 2 to LATENCY loop
                    valid(k) <= valid(k - 1);
                end loop;
            end if;

            tag(1) <= tag_i;
            for k in 2 to LATENCY loop
                tag(k) <= tag(k - 1);
            end loop;
        end if;
    end process;

    valid_o <= valid(LATENCY);
    tag_o <= tag(LATENCY);
    busy_o <= '1' when valid /= (valid'range => '0') else '0';

end architecture rtl;
