--------------------------------------------------------------------------------
--  File:   dsp48e2.vhd
--  Desc:   Simulation-only behavioural DSP48E2 for simulators without the
--          Vivado unisim library (GHDL): only what panda_dsp uses.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity DSP48E2 is
    generic (
        AMULTSEL : string := "A";
        A_INPUT : string := "DIRECT";
        BMULTSEL : string := "B";
        B_INPUT : string := "DIRECT";
        PREADDINSEL : string := "A";
        USE_MULT : string := "MULTIPLY";
        USE_SIMD : string := "ONE48";
        USE_WIDEXOR : string := "FALSE";
        AUTORESET_PATDET : string := "NO_RESET";
        USE_PATTERN_DETECT : string := "NO_PATDET";
        ACASCREG : integer := 1;
        ADREG : integer := 1;
        ALUMODEREG : integer := 1;
        AREG : integer := 1;
        BCASCREG : integer := 1;
        BREG : integer := 1;
        CARRYINREG : integer := 1;
        CARRYINSELREG : integer := 1;
        CREG : integer := 1;
        DREG : integer := 1;
        INMODEREG : integer := 1;
        MREG : integer := 1;
        OPMODEREG : integer := 1;
        PREG : integer := 1
    );
    port (
        ACOUT : out std_logic_vector(29 downto 0);
        BCOUT : out std_logic_vector(17 downto 0);
        CARRYCASCOUT : out std_ulogic;
        MULTSIGNOUT : out std_ulogic;
        PCOUT : out std_logic_vector(47 downto 0);
        OVERFLOW : out std_ulogic;
        PATTERNBDETECT : out std_ulogic;
        PATTERNDETECT : out std_ulogic;
        UNDERFLOW : out std_ulogic;
        CARRYOUT : out std_logic_vector(3 downto 0);
        P : out std_logic_vector(47 downto 0);
        XOROUT : out std_logic_vector(7 downto 0);
        ACIN : in std_logic_vector(29 downto 0);
        BCIN : in std_logic_vector(17 downto 0);
        CARRYCASCIN : in std_ulogic;
        MULTSIGNIN : in std_ulogic;
        PCIN : in std_logic_vector(47 downto 0);
        ALUMODE : in std_logic_vector(3 downto 0);
        CARRYINSEL : in std_logic_vector(2 downto 0);
        CLK : in std_ulogic;
        INMODE : in std_logic_vector(4 downto 0);
        OPMODE : in std_logic_vector(8 downto 0);
        A : in std_logic_vector(29 downto 0);
        B : in std_logic_vector(17 downto 0);
        C : in std_logic_vector(47 downto 0);
        CARRYIN : in std_ulogic;
        D : in std_logic_vector(26 downto 0);
        CEA1, CEA2, CEAD, CEALUMODE, CEB1, CEB2, CEC, CECARRYIN,
        CECTRL, CED, CEINMODE, CEM, CEP : in std_ulogic;
        RSTA, RSTALLCARRYIN, RSTALUMODE, RSTB, RSTC, RSTCTRL, RSTD,
        RSTINMODE, RSTM, RSTP : in std_ulogic
    );
end entity DSP48E2;

architecture behavioural of DSP48E2 is
    signal a_r : signed(26 downto 0) := (others => '0');
    signal b_r : signed(17 downto 0) := (others => '0');
    signal m_r : signed(47 downto 0) := (others => '0');
    signal op_r : std_logic_vector(8 downto 0) := (others => '0');
    signal p_r : signed(47 downto 0) := (others => '0');
begin
    assert AREG = 1 and BREG = 1 and MREG = 1 and OPMODEREG = 1 and PREG = 1
        and USE_MULT = "MULTIPLY" and USE_SIMD = "ONE48"
        and A_INPUT = "DIRECT" and B_INPUT = "DIRECT"
        and AMULTSEL = "A" and BMULTSEL = "B"
        report "DSP48E2 model: unsupported register or datapath configuration"
        severity failure;

    process (CLK)
        variable z : signed(47 downto 0);
    begin
        if rising_edge(CLK) then
            assert INMODE = "00000" and ALUMODE = "0000"
                and OPMODE(3 downto 0) = "0101"
                report "DSP48E2 model: unsupported INMODE, ALUMODE or OPMODE"
                severity failure;
            if RSTA = '1' then
                a_r <= (others => '0');
            elsif CEA2 = '1' then
                a_r <= signed(A(26 downto 0));
            end if;
            if RSTB = '1' then
                b_r <= (others => '0');
            elsif CEB2 = '1' then
                b_r <= signed(B);
            end if;
            if RSTM = '1' then
                m_r <= (others => '0');
            elsif CEM = '1' then
                m_r <= resize(a_r * b_r, 48);
            end if;
            if RSTCTRL = '1' then
                op_r <= (others => '0');
            elsif CECTRL = '1' then
                op_r <= OPMODE;
            end if;
            if RSTP = '1' then
                p_r <= (others => '0');
            elsif CEP = '1' then
                assert op_r(8 downto 7) = "00"
                    report "DSP48E2 model: unsupported W multiplexer"
                    severity failure;
                case op_r(6 downto 4) is
                    when "000" => z := (others => '0');
                    when "010" => z := p_r;
                    when "001" => z := signed(PCIN);
                    when others =>
                        z := (others => 'X');
                        report "DSP48E2 model: unsupported Z multiplexer"
                            severity failure;
                end case;
                p_r <= z + m_r;
            end if;
        end if;
    end process;

    P <= std_logic_vector(p_r);
    PCOUT <= std_logic_vector(p_r);
    XOROUT <= (others => '0');
    ACOUT <= (others => '0');
    BCOUT <= (others => '0');
    CARRYCASCOUT <= '0';
    MULTSIGNOUT <= '0';
    OVERFLOW <= '0';
    PATTERNBDETECT <= '0';
    PATTERNDETECT <= '0';
    UNDERFLOW <= '0';
    CARRYOUT <= (others => '0');
end architecture behavioural;
