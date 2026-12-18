--------------------------------------------------------------------------------
--  File:   vcomponents.vhd
--  Desc:   Simulation-only stand-in for the Xilinx unisim component package.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;

package vcomponents is
    component DSP48E1 is
        generic (
            A_INPUT : string := "DIRECT";
            B_INPUT : string := "DIRECT";
            USE_DPORT : boolean := FALSE;
            USE_MULT : string := "MULTIPLY";
            USE_SIMD : string := "ONE48";
            AUTORESET_PATDET : string := "NO_RESET";
            MASK : bit_vector(47 downto 0) := X"3fffffffffff";
            PATTERN : bit_vector(47 downto 0) := X"000000000000";
            SEL_MASK : string := "MASK";
            SEL_PATTERN : string := "PATTERN";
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
            ACIN : in std_logic_vector(29 downto 0);
            BCIN : in std_logic_vector(17 downto 0);
            CARRYCASCIN : in std_ulogic;
            MULTSIGNIN : in std_ulogic;
            PCIN : in std_logic_vector(47 downto 0);
            ALUMODE : in std_logic_vector(3 downto 0);
            CARRYINSEL : in std_logic_vector(2 downto 0);
            CLK : in std_ulogic;
            INMODE : in std_logic_vector(4 downto 0);
            OPMODE : in std_logic_vector(6 downto 0);
            A : in std_logic_vector(29 downto 0);
            B : in std_logic_vector(17 downto 0);
            C : in std_logic_vector(47 downto 0);
            CARRYIN : in std_ulogic;
            D : in std_logic_vector(24 downto 0);
            CEA1, CEA2, CEAD, CEALUMODE, CEB1, CEB2, CEC, CECARRYIN,
            CECTRL, CED, CEINMODE, CEM, CEP : in std_ulogic;
            RSTA, RSTALLCARRYIN, RSTALUMODE, RSTB, RSTC, RSTCTRL, RSTD,
            RSTINMODE, RSTM, RSTP : in std_ulogic
        );
    end component;
    component DSP48E2 is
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
    end component;
end package vcomponents;
