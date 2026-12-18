--------------------------------------------------------------------------------
--  File:   nn_denormalise.vhd
--  Desc:   Output de-normalisation for the neural-network blocks.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- De-normalisation
--
-- Maps N_OUTPUTS, sampled on start_i, back to their original values,
-- one per cycle:
--               output k is x(k) * MULT(k) / 2^SHIFT(k),
-- rounded by ROUNDING, plus OFFSET(k) (in output units), saturated to OUT_BITS.
-- One scale pipe (nn_scale_pipe) serves every output, its shifts brought to
-- one by common_mults (nn_report): each cycle issues one output's operands,
-- and the pipe returns it SCALE_LATENCY cycles later.
--
-- done_o pulses with the last, when y_o holds them all.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.num_utils.all;
use work.fp_utils.all;
use work.matrix_consts.all;
use work.cost_utils.all;
use work.nn_report.all;

entity nn_denormalise is
    generic (
        N_OUTPUTS : positive := 3;
        IN_W : positive := 37;
        OUT_BITS : positive := 32;
        OUT_W : positive := 32;
        MULT : integer_vector := (0 => 1);
        SHIFT : integer_vector := (0 => 0);
        OFFSET : integer_vector := (0 => 0);
        ROUNDING : round_mode := HALF_AWAY
    );
    port (
        clk_i : in std_logic; -- PandA master clock
        init_i : in std_logic; -- PandA reset

        start_i : in std_logic;
        x_i : in acc_array(0 to N_OUTPUTS - 1)(IN_W - 1 downto 0);

        y_o : out acc_array(0 to N_OUTPUTS - 1)(OUT_W - 1 downto 0);
        done_o : out std_logic := '0'
    );
end entity nn_denormalise;

architecture rtl of nn_denormalise is
    -- Constants
    -- Every output at one shift, so one rounding serves them all.
    constant TOP_SHIFT : natural := common_shift(SHIFT);
    constant MULT_W : positive := common_mult_w(MULT, SHIFT);
    constant MULTS : acc_array(0 to N_OUTPUTS - 1)(MULT_W - 1 downto 0)
        := common_mults(MULT, SHIFT, MULT_W);
    constant OFFSET_W : positive := max_bits(OFFSET);
    constant WIDE_W : positive := IN_W + MULT_W + 1;
    constant SLOT_W : positive := maximum(ceil_log2(N_OUTPUTS), 1);
    constant CYCLES : natural := denormalise_cycles(N_OUTPUTS);

    -- Signals
    signal busy : std_logic := '0';
    signal slot : natural range 0 to N_OUTPUTS - 1 := 0;
    signal vals : acc_array(0 to N_OUTPUTS - 1)(IN_W - 1 downto 0);

    -- One output's operands, issued to the pipe, its tag the last flag
    -- above the slot.
    signal issue_valid : std_logic := '0';
    signal issue_tag : std_logic_vector(SLOT_W downto 0) := (others => '0');
    signal issue_x : signed(IN_W - 1 downto 0) := (others => '0');
    signal issue_mult : signed(MULT_W - 1 downto 0) := (others => '0');
    signal issue_offset : signed(OFFSET_W - 1 downto 0) := (others => '0');

    -- Its result.
    signal res_valid : std_logic;
    signal res_tag : std_logic_vector(SLOT_W downto 0);
    signal res : signed(OUT_W - 1 downto 0);

begin
    assert MULT'length = N_OUTPUTS and SHIFT'length = N_OUTPUTS
        and OFFSET'length = N_OUTPUTS
        report "nn_denormalise: MULT, SHIFT and OFFSET need N_OUTPUTS entries"
        severity failure;
    assert OUT_BITS <= OUT_W
        report "nn_denormalise: OUT_BITS must fit OUT_W" severity failure;
    assert max_bits(OFFSET) <= OUT_BITS
        report "nn_denormalise: every OFFSET must fit OUT_BITS"
        severity failure;
    assert OUT_BITS < WIDE_W
        report "nn_denormalise: OUT_BITS must be below the product's width"
        severity failure;
    assert false
        report cost_line(
            "nn_denormalise", CYCLES, denormalise_dsp(IN_W, MULT, SHIFT), 0
        )
        severity note;

    u_scale : entity work.nn_scale_pipe
        generic map (
            A_W => IN_W,
            B_W => 1,
            M_W => MULT_W,
            C_W => OFFSET_W,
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
            b_i => (others => '0'),
            m_i => issue_mult,
            c_i => issue_offset,
            valid_o => res_valid,
            tag_o => res_tag,
            busy_o => open,
            y_o => res
        );

    process(clk_i)
    begin
        if rising_edge(clk_i) then
            issue_valid <= '0';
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
                -- Issue one output: its value, multiplier and offset.
                issue_x <= vals(slot);
                issue_mult <= MULTS(slot);
                issue_offset <= to_signed(OFFSET(OFFSET'low + slot), OFFSET_W);
                issue_tag(SLOT_W - 1 downto 0) <=
                    std_logic_vector(to_unsigned(slot, SLOT_W));
                issue_valid <= '1';

                if slot = N_OUTPUTS - 1 then
                    issue_tag(SLOT_W) <= '1';
                    busy <= '0';
                else
                    issue_tag(SLOT_W) <= '0';
                    slot <= slot + 1;
                end if;
            end if;

            -- Store each result as it leaves the pipe.
            if init_i = '0' and res_valid = '1' then
                y_o(to_integer(unsigned(res_tag(SLOT_W - 1 downto 0)))) <= res;
                done_o <= res_tag(SLOT_W);
            end if;
        end if;
    end process;

end architecture rtl;
