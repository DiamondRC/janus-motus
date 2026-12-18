--------------------------------------------------------------------------------
--  File:   nn_paths.vhd
--  Desc:   Where the PandA NN block reads its generated weight files.
--------------------------------------------------------------------------------

-- The PandA wrapper instantiates nn_block with no generics, so the .mem files
-- (src/nn/generated, from nn_motion_control export-fpga) are found through
-- this constant. Vivado resolves textio paths from its run directory, so an
-- image build sets it to the absolute path of the module's copy of the files
-- (janus-motus image stage writes it). Simulation passes MEM_DIR directly.

package nn_paths is
    constant NN_MEM_DIR : string := "";
end package nn_paths;
