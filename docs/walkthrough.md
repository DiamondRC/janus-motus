# Walkthrough: from a new stage to a tuned controller

This page follows one path through janus, from an unmeasured stage to a tuned PID compared against a neural-network controller. Each step names the command and links to the page that explains it in full. Commands marked **moves the stage** drive the hardware. Read [safety](safety.md) before running them, and keep the CK3M's motors killed whenever you are not running.

The example configs in `examples/` are those of the rig this project was developed on. Copy and adapt them for yours.

## 1. Set up

Install janus, describe the rig and check both controllers' state, as in [installation and setup](installation.md):

```
uv sync --extra tune
uv run janus-motus board check examples/rig.toml
uv run janus-motus ck3m verify examples/ck3m.toml
uv run janus-motus image verify --rig examples/rig.toml
```

## 2. Measure the stage

These steps build up what janus knows about the stage: how noisy it is at rest, how far it can travel, and how it responds to commands at each frequency. See [capture](capture.md) and [plant models](plant-models.md).

1. **Noise floor** (encoders only, nothing driven):

   ```
   uv run janus-motus noise examples/noise.json
   ```

2. **Travel** (**moves the stage**). This finds the end stops and the static gain of each axis, which then go into the rig file as `stops_um` and `um_per_count`. Every later motion is checked against them.

   ```
   uv run janus-motus travel examples/travel.json --dry-run
   uv run janus-motus travel examples/travel.json --arm
   ```

3. **Frequency response** (**moves the stage**). Preview the excitation, then profile every axis across the full frequency range:

   ```
   uv run janus-motus preview examples/recon.json
   uv run janus-motus profile examples/profile.json --axes x,y,z --dry-run
   uv run janus-motus profile examples/profile.json --axes x,y,z --arm
   ```

   The run record holds each axis's measured response into every axis (the FRFs), with Bode plots and a report.

4. **Nonlinearity check** (**moves the stage**, optional). Profile again with several phase sets to see whether a linear model is adequate:

   ```
   uv run janus-motus profile examples/profile_bla.json --axes x,y,z --arm
   ```

## 3. Build a model

Fit a modal model (a sum of resonant modes) to the profile's stitched responses. No hardware is involved:

```
uv run janus-motus sim fit examples/runs/profile/<run> --out examples/runs/stage_sim/model.npz
```

This model is what the tuner simulates on, and what `sim export-plant` hands to nn-motion-control for training NN controllers. See [plant models](plant-models.md).

## 4. Run a controller

1. **Preview a trajectory**, then drive it under the rig's PID (**moves the stage**):

   ```
   uv run janus-motus trajectory examples/drive.json
   uv run janus-motus drive examples/drive.json --dry-run
   uv run janus-motus drive examples/drive.json --arm
   ```

   The report gives the following error over the scored window. See [closed-loop runs](closed-loop.md).

2. **Run a session** (**moves the stage**). Sessions are the standard way to measure and compare controllers: the same references under each controller, interleaved and repeated, each run guarded by the watchdog, with noise floors at the start and end.

   ```
   uv run janus-motus session examples/session_lines.json --dry-run
   uv run janus-motus session examples/session_lines.json
   ```

   The session writes `summary.md`, `runs.csv` and a report with figures and animations for each run. See [analysis](analysis.md).

## 5. Tune the PID

Bayesian optimisation searches for PID gains, first in simulation on the fitted model, then (optionally) in a small, guarded search on the stage. See [tuning](tuning.md).

1. **Write a tune plan.** It names a session of references to score on, and says which are tracking references (scored on accuracy) and which are tripping references (scored on staying within limits). The y-axis example is `examples/tune_servo_y.json`, which tunes from a flat prior (`"agnostic": true`) without assuming any existing gains.
2. **Check the simulator against the stage.** Run the plan's session under a known PID, then replay those runs through the simulation and compare:

   ```
   uv run janus-motus tune check-sim examples/runs/session_tune_y/<run> --plan examples/tune_servo_y.json
   ```

3. **Search in simulation** (no hardware, uses every CPU):

   ```
   uv run janus-motus tune sim examples/tune_servo_y.json
   ```

   The result directory holds the best gains as a `gains.toml` snippet and a summary.

4. **Compare on the stage** (**moves the stage**). Add the tuned gains to a session as a named `pid_gains` controller, as in `examples/session_y_screened.json`, and run it. To refine further on the hardware, use `tune hw`.

## 6. Bring in an NN controller

Neural-network controllers are trained outside janus, in nn-motion-control, on the plant exported in step 3. See [NN controllers](nn-controllers.md).

1. **Import** the exported network into `nn/controllers/<name>/`, write its `entry.toml`, and check that its test vectors replay bit-exactly through janus's fixed-point model.
2. **Build an image** that carries it, and flash it (flashing needs the operator's approval). See [PandA images](images.md).

   ```
   uv run janus-motus image stage --nn <name>
   uv run janus-motus image check
   uv run janus-motus image steps
   ```

3. **Shadow run.** The network runs on the board on live inputs, with its outputs recorded and compared bit for bit with the model, while the amplifiers stay under their idle commands:

   ```
   uv run janus-motus nn shadow examples/nn_shadow.json
   ```

4. **Closed loop** (**moves the stage**). Hold, then small moves, then a full session against the PID:

   ```
   uv run janus-motus nn run examples/nn_hold.json --arm
   uv run janus-motus nn run examples/nn_moves_small.json --arm
   uv run janus-motus session examples/session_compare.json
   ```

## 7. Report

Regenerate a session's report after changing analysis settings, build presentation figures, or move data to another machine:

```
uv run janus-motus report examples/runs/session_compare/<run>
uv run janus-motus figures examples/runs/session_compare/<run>
uv run janus-motus export examples/runs/session_compare/<run> --to <destination>
```

See [analysis](analysis.md) and [capture](capture.md).
