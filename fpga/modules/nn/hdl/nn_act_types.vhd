--------------------------------------------------------------------------------
--  File:   nn_act_types.vhd
--  Desc:   Activation functions a neural-network layer may select.
--  Author: richard.cunningham@diamond.ac.uk
--------------------------------------------------------------------------------

package nn_act_types is
    -- Each value names an implementation nn_activation can generate.
    type nn_act_t is (
        ACT_NONE, -- identity, for a layer whose output is used as it is
        ACT_RELU -- max(0, x), nn_relu
        -- TODO
    );

    -- One per layer of a network.
    type nn_act_vec is array (natural range <>) of nn_act_t;
end package nn_act_types;
