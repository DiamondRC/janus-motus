--------------------------------------------------------------------------------
-- mac_utils : FSM and stream versioning utils.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;
use work.num_utils.all;

package mac_utils is

    -- Constants
    constant GEN_W : positive := 16; -- Stream version tag (A->B->A)

    -- FSM
    type engine_state is (
        IDLE,
        FEED,
        DRAIN,
        CAPTURE,
        DONE
    );

    -- Init file of lane l's weight bank: <prefix>_lane<l>.mem ("" for none).
    function lane_file(prefix : string; l : natural) return string;

    -- Timing of a mac_lane of 'a_w' x 'b_w' operands.
    -- Cycles from the last feed to the sum leaving the DSP cells:
    -- 2 to read the weight, 2 more through a cell.
    constant MAC_PIPE_CYCLES : natural := 4;
    -- The cycle mac_core presents each group's sums.
    constant MAC_CAPTURE_CYCLES : natural := 1;
    function lane_cells(a_w, b_w : positive) return positive;
    -- Registered levels of the tree combining the cells (0 for one cell).
    function lane_latency(a_w, b_w : positive) return natural;
    -- Cycles from a group's last feed to its sums at mac_core's capture.
    function mac_drain_cycles(a_w, b_w : positive) return natural;
    -- Edges from the edge a lane takes its operands to its cells' sums, and
    -- to its output with the combining tree.
    constant LANE_CELL_CYCLES : natural := 2;
    function lane_result_cycles(a_w, b_w : positive) return natural;

end package mac_utils;


package body mac_utils is

    function lane_file(prefix : string; l : natural) return string is
    begin
        if prefix = "" then
            return "";
        end if;

        return prefix & "_lane" & integer'image(l) & ".mem";
    end function;

    function lane_cells(a_w, b_w : positive) return positive is
    begin
        return num_chunks(a_w, DSP_COEFF_W) * num_chunks(b_w, DSP_DATA_W);
    end function;

    function lane_latency(a_w, b_w : positive) return natural is
    begin
        return ceil_log2(lane_cells(a_w, b_w));
    end function;

    function mac_drain_cycles(a_w, b_w : positive) return natural is
    begin
        return MAC_PIPE_CYCLES + lane_latency(a_w, b_w);
    end function;

    function lane_result_cycles(a_w, b_w : positive) return natural is
    begin
        return LANE_CELL_CYCLES + lane_latency(a_w, b_w);
    end function;

end package body mac_utils;
