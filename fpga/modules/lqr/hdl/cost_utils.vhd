--------------------------------------------------------------------------------
--  File:   cost_utils.vhd
--  Desc:   Elaboration-time resource cost helpers: DSP48E1 cells, RAMB18
--          blocks and the report line blocks print.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;

use work.panda_consts.all;
use work.num_utils.all;

package cost_utils is
    -- DSP48E1 cells one multiply of these signed widths needs.
    function dsp_count(a_w, b_w : positive) return natural;

    -- RAMB18 blocks a depth x width memory needs, at the cheapest of the
    -- 7-series aspect ratios (16K x 1 ... 1K x 18, 512 x 36).
    function bram18_count(depth, width : positive) return natural;

    -- "<name>: <cycles> cycles, <dsp> DSP48E1, <bram18> RAMB18"
    function cost_line(
        name : string; cycles, dsp, bram18 : natural
    ) return string;
end package cost_utils;


package body cost_utils is

    function dsp_count(a_w, b_w : positive) return natural is
    begin
        return num_chunks(a_w, DSP_COEFF_W) * num_chunks(b_w, DSP_DATA_W);
    end function;

    function bram18_count(depth, width : positive) return natural is
        type ratio_t is array (0 to 5) of positive;
        constant DEPTHS : ratio_t := (16384, 8192, 4096, 2048, 1024, 512);
        constant WIDTHS : ratio_t := (1, 2, 4, 9, 18, 36);
        variable best : natural := natural'high;
        variable n : natural;
    begin
        for k in DEPTHS'range loop
            n := ((width + WIDTHS(k) - 1) / WIDTHS(k))
                * ((depth + DEPTHS(k) - 1) / DEPTHS(k));
            if n < best then
                best := n;
            end if;
        end loop;

        return best;
    end function;

    function cost_line(
        name : string; cycles, dsp, bram18 : natural
    ) return string is
    begin
        return name & ": " & integer'image(cycles) & " cycles, "
            & integer'image(dsp) & " DSP48E1, " & integer'image(bram18)
            & " RAMB18";
    end function;

end package body cost_utils;
