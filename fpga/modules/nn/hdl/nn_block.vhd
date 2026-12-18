--------------------------------------------------------------------------------
--  File:   nn_block.vhd
--  Desc:   The PandA block around the neural-network controller.
--------------------------------------------------------------------------------


--------------------------------------------------------------------------------
-- PandA NN block: nn_controller on the PandA buses (configs/nn.block.ini).
--
-- Positions (POS0-2) and references (REF0-2) arrive as encoder counts on the
-- position bus, the rest positions (REST0-2) as params in counts. Each is
-- converted to Q.NN_POS_FRAC nm exactly as the LQR's inputs are
-- (nm_conversion: counts x round(0.256 * 2^15), rounded half away to
-- Q.10), and the tick is delayed by the conversion's latency so the sample
-- the controller takes is the one the tick asked for.
--
-- HELD0-2 is the command (DAC counts) the controller outputs while ENABLE is
-- low, saturated to the DAC word and moved to Q.NN_CMD_FRAC.
--
-- OUT0-2 carry the controller's DAC word (whole counts, saturated) on the
-- position bus: zero while INIT is high, HELD while disabled, the network's
-- command while enabled. VALID pulses each enabled tick's result; GEN and
-- STATUS read the weight generation and the status word (bit 0 busy,
-- bit 1 loader error, bit 2 overrun; sticky until INIT).
--
-- The weights are built in (generated .mem files at MEM_DIR); the run-time
-- loader is tied off, so a retrained network means a rebuilt image.
-- There is no trip logic here: the watchdog that hands the stage back lives
-- outside the controller and is the same for every controller.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.nn_paths.all;
use work.matrix_consts.all;
use work.mac_utils.all;
use work.cond_consts.all;
use work.nn_consts.all;
use work.nn_types.all;

entity nn_block is
    generic (
        MEM_DIR : string := NN_MEM_DIR -- Prefix of the generated .mem files
    );
    port (
        clk_i : in std_logic; -- PandA master clock

        init_i : in std_logic; -- [INIT] bit_mux
        tick_i : in std_logic; -- [TICK] bit_mux
        enable_i : in std_logic; -- [ENABLE] bit_mux

        pos0_i : in std_logic_vector(31 downto 0); -- [POS0] pos_mux, counts
        pos1_i : in std_logic_vector(31 downto 0); -- [POS1] pos_mux
        pos2_i : in std_logic_vector(31 downto 0); -- [POS2] pos_mux
        ref0_i : in std_logic_vector(31 downto 0); -- [REF0] pos_mux, counts
        ref1_i : in std_logic_vector(31 downto 0); -- [REF1] pos_mux
        ref2_i : in std_logic_vector(31 downto 0); -- [REF2] pos_mux
        held0_i : in std_logic_vector(31 downto 0); -- [HELD0] pos_mux, DAC counts
        held1_i : in std_logic_vector(31 downto 0); -- [HELD1] pos_mux
        held2_i : in std_logic_vector(31 downto 0); -- [HELD2] pos_mux

        rest0 : in std_logic_vector(31 downto 0); -- [REST0] param int, counts
        rest1 : in std_logic_vector(31 downto 0); -- [REST1] param int
        rest2 : in std_logic_vector(31 downto 0); -- [REST2] param int

        gen : out std_logic_vector(31 downto 0); -- [GEN] read
        status : out std_logic_vector(31 downto 0); -- [STATUS] read

        out0_o : out std_logic_vector(31 downto 0); -- [OUT0] pos_out, DAC counts
        out1_o : out std_logic_vector(31 downto 0); -- [OUT1] pos_out
        out2_o : out std_logic_vector(31 downto 0); -- [OUT2] pos_out
        valid_o : out std_logic -- [VALID] bit_out
    );
end entity nn_block;

architecture rtl of nn_block is
    -- nm_conversion's register stages: the tick waits for them.
    constant CONV_LATENCY : positive := 3;
    constant COUNT_W : positive := 32;

    type bus_vec is array (0 to NN_AXES - 1) of std_logic_vector(31 downto 0);

    signal pos_bus, ref_bus, held_bus, rest_bus : bus_vec;
    signal pos, ref, rest : nn_pos_vec := (others => (others => '0'));
    signal held : nn_cmd_vec := (others => (others => '0'));
    signal dac : nn_dac_vec;
    signal command : nn_cmd_vec;
    signal gen_u : unsigned(GEN_W - 1 downto 0);
    signal busy : std_logic;
    signal tick_dly : std_logic_vector(CONV_LATENCY - 1 downto 0) := (others => '0');

    -- A DAC-count bus word, saturated to the DAC word, as Q.NN_CMD_FRAC.
    function to_cmd(word : std_logic_vector(31 downto 0)) return signed is
        constant HI : integer := 2 ** (NN_DAC_W - 1) - 1;
        variable v : integer;
    begin
        v := to_integer(signed(word));
        if v > HI then
            v := HI;
        elsif v < -HI then
            v := -HI;
        end if;

        return shift_left(to_signed(v, NN_CMD_W), NN_CMD_FRAC);
    end function;

begin
    pos_bus <= (pos0_i, pos1_i, pos2_i);
    ref_bus <= (ref0_i, ref1_i, ref2_i);
    held_bus <= (held0_i, held1_i, held2_i);
    rest_bus <= (rest0, rest1, rest2);

    gen_axes : for a in 0 to NN_AXES - 1 generate
        u_pos : entity work.nm_conversion
            generic map (C_W => COUNT_W, SCALE => 0.256)
            port map (
                clk_i => clk_i,
                c_i => signed(pos_bus(a)),
                nm_o => pos(a)
            );

        u_ref : entity work.nm_conversion
            generic map (C_W => COUNT_W, SCALE => 0.256)
            port map (
                clk_i => clk_i,
                c_i => signed(ref_bus(a)),
                nm_o => ref(a)
            );

        -- Rest is a param, written rarely, but its conversion must still
        -- meet the clock: the same registered multiply as the positions.
        u_rest : entity work.nm_conversion
            generic map (C_W => COUNT_W, SCALE => 0.256)
            port map (
                clk_i => clk_i,
                c_i => signed(rest_bus(a)),
                nm_o => rest(a)
            );

        process(clk_i) begin
            if rising_edge(clk_i) then
                held(a) <= to_cmd(held_bus(a));
            end if;
        end process;
    end generate;

    -- The tick reaches the controller when the conversions have caught up.
    process(clk_i) begin
        if rising_edge(clk_i) then
            tick_dly <= tick_dly(CONV_LATENCY - 2 downto 0) & tick_i;
        end if;
    end process;

    u_nn : entity work.nn_controller
        generic map (MEM_DIR => MEM_DIR)
        port map (
            clk_i => clk_i,
            init_i => init_i,
            tick_i => tick_dly(CONV_LATENCY - 1),
            enable_i => enable_i,
            pos_i => pos,
            ref_i => ref,
            rest_i => rest,
            held_i => held,
            w_start_i => '0',
            w_word_i => (others => '0'),
            w_valid_i => '0',
            w_commit_i => '0',
            gen_o => gen_u,
            command_o => command,
            dac_o => dac,
            valid_o => valid_o,
            busy_o => busy,
            status_o => status
        );

    out0_o <= std_logic_vector(resize(dac(0), 32));
    out1_o <= std_logic_vector(resize(dac(1), 32));
    out2_o <= std_logic_vector(resize(dac(2), 32));
    gen <= std_logic_vector(resize(gen_u, 32));

end architecture rtl;
