# Test fixtures

Frozen copies of the deltabot setup, so tests never depend on what is live:

- `rigs/deltabot.toml`: the rig on FPGA 0.2.0 (SERVO_PID1); `rigs/deltabot-0.1.1.toml`: on 0.1.1 (Brett's PID as PID1).
- `boards/`: those images' config_d, as `board import` wrote them.
- `plant/deltabot-frf/`: the measured response the rigs' `[plant]` uses (the three `<axis>_stitched.npz` of profile run 20261015-141040; the run itself is gitignored).
- `configs/`: the example configs the tests load, pointing at the frozen rig; `ck3m.toml` with a fake host and key.

`examples/` is the live setup and may change at any time. The only tests that read it are in `test_examples.py`, which checks the shipped examples are valid.
