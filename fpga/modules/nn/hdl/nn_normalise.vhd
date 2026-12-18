--------------------------------------------------------------------------------
--  File:   nn_normalise.vhd
--  Desc:   Input normalisation for the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- Normalisation
--
-- Writes N_INPUTS network inputs, one per cycle. Input k is:
--              (x(k) - MEAN(k)) * MULT(k) / 2^SHIFT(k),
-- rounded by ROUNDING and saturated to OUT_BITS (stored in OUT_W).
--
-- One scale pipe (nn_scale_pipe) serves every input, its shifts brought to
-- one by common_mults (nn_report): each cycle issues one input's operands,
-- and the pipe writes them back SCALE_LATENCY cycles later.
-- done_o pulses with the last write.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.num_utils.all;
use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_normalise is
    generic (
        N_INPUTS : positive := 24;
        IN_W : positive := 48;
        OUT_BITS : positive := 19;
        OUT_W : positive := 24;
        MEAN : integer_vector := (0 => 0);
        MULT : integer_vector := (0 => 1);
        SHIFT : integer_vector := (0 => 0);
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        x_i : in acc_array(0 to N_INPUTS - 1)(IN_W - 1 downto 0);

        wr_addr_o : out natural range 0 to N_INPUTS - 1 := 0;
        wr_data_o : out signed(OUT_W - 1 downto 0);
        wr_en_o : out std_logic := '0';
        done_o : out std_logic := '0'
    );
end entity nn_normalise;

architecture rtl of nn_normalise is
    -- Constants
    -- Every input at one shift, so one rounding serves them all.
    constant TOP_SHIFT : natural := common_shift(SHIFT);
    constant MULT_W : positive := common_mult_w(MULT, SHIFT);
    constant MULTS : acc_array(0 to N_INPUTS - 1)(MULT_W - 1 downto 0)
        := common_mults(MULT, SHIFT, MULT_W);
    constant SLOT_W : positive := maximum(ceil_log2(N_INPUTS), 1);
    constant CYCLES : natural := normalise_cycles(N_INPUTS);

    -- Signals
    signal busy : std_logic := '0';
    signal slot : natural range 0 to N_INPUTS - 1 := 0;
    signal vals : acc_array(0 to N_INPUTS - 1)(IN_W - 1 downto 0);

    -- One input's operands, issued to the pipe, its tag the last flag
    -- above the slot.
    signal issue_valid : std_logic := '0';
    signal issue_tag : std_logic_vector(SLOT_W downto 0) := (others => '0');
    signal issue_x : signed(IN_W - 1 downto 0) := (others => '0');
    signal issue_mean : signed(IN_W downto 0) := (others => '0');
    signal issue_mult : signed(MULT_W - 1 downto 0) := (others => '0');

    -- Its result.
    signal res_valid : std_logic;
    signal res_tag : std_logic_vector(SLOT_W downto 0);
    signal res : signed(OUT_W - 1 downto 0);

begin
    assert MEAN'length = N_INPUTS and MULT'length = N_INPUTS
        and SHIFT'length = N_INPUTS
        report "nn_normalise: MEAN, MULT and SHIFT need N_INPUTS entries"
        severity failure;
    assert OUT_BITS <= OUT_W
        report "nn_normalise: OUT_BITS must fit OUT_W" severity failure;
    assert max_bits(MEAN) <= IN_W
        report "nn_normalise: every MEAN must fit IN_W" severity failure;
    assert false
        report cost_line(
            "nn_normalise", CYCLES, normalise_dsp(IN_W, MULT, SHIFT), 0
        )
        severity note;

    u_scale : entity work.nn_scale_pipe
        generic map (
            A_W => IN_W,
            B_W => IN_W + 1,
            M_W => MULT_W,
            C_W => 1,
            SHIFT => TOP_SHIFT,
            OUT_BITS => OUT_BITS,
            OUT_W => OUT_W,
            TAG_W => SLOT_W + 1,
            ROUNDING => ROUNDING
        )
        port map (
            clk_i => clk_i,
            init_i => init_i,
            valid_i => issue_valid,
            tag_i => issue_tag,
            a_i => issue_x,
            b_i => issue_mean,
            m_i => issue_mult,
            c_i => (others => '0'),
            valid_o => res_valid,
            tag_o => res_tag,
            busy_o => open,
            y_o => res
        );

    process(clk_i)
    begin
        if rising_edge(clk_i) then
            issue_valid <= '0';
            wr_en_o <= '0';
            done_o <= '0';

            if init_i = '1' then
                busy <= '0';
            elsif busy = '0' then
                if start_i = '1' then
                    vals <= x_i;
                    slot <= 0;
                    busy <= '1';
                end if;
            else
                -- Issue one input: its value, negated mean and multiplier.
                issue_x <= vals(slot);
                issue_mean <= to_signed(-MEAN(MEAN'low + slot), IN_W + 1);
                issue_mult <= MULTS(slot);
                issue_tag(SLOT_W - 1 downto 0) <=
                    std_logic_vector(to_unsigned(slot, SLOT_W));
                issue_valid <= '1';

                if slot = N_INPUTS - 1 then
                    issue_tag(SLOT_W) <= '1';
                    busy <= '0';
                else
                    issue_tag(SLOT_W) <= '0';
                    slot <= slot + 1;
                end if;
            end if;

            -- Write each result back as it leaves the pipe.
            if init_i = '0' and res_valid = '1' then
                wr_addr_o <= to_integer(
                    unsigned(res_tag(SLOT_W - 1 downto 0))
                );
                wr_data_o <= res;
                wr_en_o <= '1';
                done_o <= res_tag(SLOT_W);
            end if;
        end if;
    end process;

end architecture rtl;
