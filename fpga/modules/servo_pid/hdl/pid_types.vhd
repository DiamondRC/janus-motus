--------------------------------------------------------------------------------
--  File:   pid_types.vhd
--  Desc:   Types, product tables and step counts of the PID core.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.panda_consts.all;

package pid_types is
    -- A PandA field's value, and one per axis.
    subtype pid_word is signed(PANDA_PORT_SIZE - 1 downto 0);
    type pid_words is array (natural range <>) of pid_word;

    -- When the integral may move, besides anti-windup:
    -- always (the CK3M C without SwZvInt), only while the setpoint moves (the
    -- original PandA PID), or only while it is still.
    type pid_gate is (GATE_ALWAYS, GATE_MOVING, GATE_STILL);

    -- pid_core's states: the tick's start (waiting for its timing), issuing
    -- and waiting for products, the steps between them, then each axis'
    -- output or, held, its preload.
    type pid_state is (
        S_IDLE, S_START, S_ISSUE, S_WAIT, S_POSITION, S_DIFFERENCES,
        S_ROUND, S_INTEGRAL, S_SUM_PAIRS, S_SUM_HALVES, S_SUM, S_SUM_INT,
        S_OUTPUT, S_PRELOAD, S_HOLD, S_DONE
    );

    -- The products pid_core issues to its multiplier. Each group's results
    -- are what the next steps need, so a group waits for all of them.
    type pid_op is (
        OP_NONE,
        OP_PM, -- position counts times POS_MULT
        -- The first group: the velocity and the gains on the error and dt
        OP_VEL, OP_PMUL, OP_IMDT, OP_DMDT,
        -- The second: the gains on those
        OP_VMUL, OP_IMER, OP_DMER
    );
    type pid_op_list is array (natural range <>) of pid_op;
    type pid_group is (GRP_POSITION, GRP_FIRST, GRP_SECOND);
    constant FIRST_OPS : pid_op_list := (OP_VEL, OP_PMUL, OP_IMDT, OP_DMDT);
    constant SECOND_OPS : pid_op_list := (OP_VMUL, OP_IMER, OP_DMER);
    constant LONGEST_GROUP : positive := FIRST_OPS'length;

    -- Product 'k' of group 'g', and how many the group has.
    function group_op(g : pid_group; k : natural) return pid_op;
    function group_len(g : pid_group) return positive;

    -- Per axis: products, the groups that wait for them, and the
    -- single-cycle steps between them, the same running or held.
    constant PID_PRODUCTS : natural :=
        1 + FIRST_OPS'length + SECOND_OPS'length;
    constant PID_GROUPS : natural := 3;
    constant PID_STEPS : natural := 9;
    -- Per tick: the start and its timing, then the valid edge.
    constant PID_TICK_STEPS : natural := 3;
    -- The steps from an axis' start to its sum, where it takes its
    -- feedforward term.
    constant PID_TO_SUM_STEPS : natural := 4;
end package pid_types;


package body pid_types is

    function group_op(g : pid_group; k : natural) return pid_op is
    begin
        case g is
            when GRP_POSITION => return OP_PM;
            when GRP_FIRST => return FIRST_OPS(k);
            when GRP_SECOND => return SECOND_OPS(k);
        end case;
    end function;

    function group_len(g : pid_group) return positive is
    begin
        case g is
            when GRP_POSITION => return 1;
            when GRP_FIRST => return FIRST_OPS'length;
            when GRP_SECOND => return SECOND_OPS'length;
        end case;
    end function;

end package body pid_types;
