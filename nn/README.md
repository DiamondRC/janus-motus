# The janus network library

Networks janus can build into a PandA image or simulate with, each in its own
directory with an `entry.toml` saying what it is and where it came from.

- `controllers/<name>/`: a deployable controller. `hdl/` is what the FPGA
  build takes (`nn_consts.vhd` and the `.mem` weights, from
  `nn-motion-control export-fpga`); `vectors/` are its bit-exact test vectors;
  the checkpoint and export records sit alongside. Select one for an image
  with `janus-motus image stage --nn <name>`: the NN block's code
  (fpga/modules/nn) is the same for every network of the same shape, so
  switching networks is a different `--nn`, then a rebuild.
- `plants/<name>/`: a learned plant model (checkpoint, config, the system it
  was trained for). `nn` compares a run on the stage with its prediction.
  `janus-motus tune` does not use it: it simulates PID gains on the modal
  plant below. A modal plant
  (`modal-<date>/`, from `janus-motus sim export-plant`) is the stage fitted
  to its measured FRFs plus the NN loop's timing (`timing.toml`); point a
  controller training config's `modal_plant` at it (nn-motion-control
  `plant/modal.py`) to train on the loop as deployed.

To add a network: export it with nn-motion-control, copy the HDL set and the
checkpoint into a new directory here, and write its `entry.toml`.
