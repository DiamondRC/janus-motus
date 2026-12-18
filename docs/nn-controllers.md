# Neural-network controllers

janus can run a small neural network as the stage's
[controller](glossary.md#controller). The network is an
[MLP](glossary.md#mlp) (a multi-layer perceptron: layers of weighted sums
followed by a simple nonlinearity) computed in
[fixed point](glossary.md#fixed-point) inside the PandA's
[FPGA](glossary.md#fpga), in a [block](glossary.md#block) named `NN1`, once
per tick at 10 kHz. It reads the three axes' positions and references and
writes three [DAC](glossary.md#dac) commands, one per axis, which go to the
amplifiers through the CK3M's [pass-through](glossary.md#pass-through).

janus does not train networks. Training happens in the sibling repository
**nn-motion-control**, using plant models that janus exports. janus keeps a
library of trained networks, builds a chosen one into an FPGA
[image](glossary.md#image), checks that the hardware computes exactly what
the network should, runs it on the stage under a
[watchdog](glossary.md#watchdog), and analyses the result.

The life of a network in janus:

1. [Train and export](#where-training-happens) it in nn-motion-control.
2. [Import](#importing-a-new-network) it into `nn/controllers/<name>/` and
   check its test vectors replay [bit-exactly](glossary.md#bit-exact).
3. [Build it into an image](#building-a-network-into-an-image) and flash it.
4. Run a [shadow run](#the-shadow-run-first-hardware-check): the block
   computes on known inputs while driving nothing, checked tick by tick.
5. [Close the loop](#closed-loop-runs) on the stage: holds, moves, a drive
   trajectory.
6. Play the [evaluation suite](#the-evaluation-suite) and
   [sessions](#sessions-and-promoting-a-network) against the PID.
7. [Promote it](#sessions-and-promoting-a-network) by naming it in the
   session configs.

Background for beginners: [control-primer.md](control-primer.md). Safety
rules for anything that moves the stage: [safety.md](safety.md).

## What the network computes each tick

Everything below happens per axis (x, y, z) unless stated, in integer
arithmetic. Positions are in nanometres from the [rest](glossary.md#rest).

### Inputs to the block

The PandA's NN block takes, per axis i:

| Field | Meaning |
|---|---|
| `POS<i>` | the axis's position, from its encoder (`INENC<n>.VAL`), in counts |
| `REF<i>` | the [reference](glossary.md#reference), from a PGEN table, in counts |
| `REST<i>` | the rest position in counts, subtracted from both |
| `HELD<i>` | the command to output while disabled (janus sets it to `ZERO`) |
| `TICK` | a one-cycle pulse at the loop rate (from the rig's CLOCK block) |
| `ENABLE` | high: the network controls. Low: it tracks its inputs and outputs `HELD` |
| `INIT` | high: the block is held in reset, its command and memory zeroed |
| `OUT<i>` | the DAC command, whole counts |
| `STATUS` | bit 0 busy (either value is normal), bit 1 loader error, bit 2 tick overrun (sticky). janus's watchdog accepts only `0` or `1` |

Counts become nanometres in a fixed format: `counts × 8389`, rounded and
shifted right by 5, which is counts × 0.256 nm in Q.10 (see
[fixed point](#fixed-point-and-bit-exactness)). The rest, converted the same
way, is subtracted from position and reference.

### The features

From the current position p and reference r, and what it kept from the last
tick, the network forms per axis:

| Feature | Definition |
|---|---|
| velocity | p − (last tick's p), nm per tick |
| reference velocity | r − (last tick's r) |
| error | a soft-clipped [following error](glossary.md#following-error): `c · tanh((r − p) / c)`, with c = 50,000 nm (50 µm) in the library's networks (the export's `error_clip`). Small errors pass unchanged, large ones saturate smoothly |
| command residual | the last command minus the *hold* command (below) at the current reference |
| three leaky averages | exponential moving averages of the clipped error, `a ← d·a + (1 − d)·e`, with time constants of about 2, 6 and 15 ms in the library's networks (set by the export's `decay` and `gain`) |
| integral | the running sum `I ← I + g·e` of the clipped error ([integral](glossary.md#integral) action), clamped to ± the export's `integral_limit` |

That is 8 values per axis, 24 in all, ordered axis by axis. Each is
normalised (`(x − mean) × mult`, shifted, saturated to 19 bits) with
constants from the export.

The *hold* command is a [feedforward](glossary.md#feedforward) term: a
fixed 3×3 matrix (`HOLD_GAIN`) times the reference, clamped to the safe
range. On a stage held by springs (a [flexure](glossary.md#flexure)), it is
the command that holds the stage at the reference when nothing is moving.

### The MLP

The 24 inputs go through three layers: 24 → 128 → 128 → 3. Each layer is a
weighted sum plus a bias (16-bit weights, 48-bit accumulators), rescaled by
an integer multiply and shift. The two hidden layers apply ReLU (negative
values become zero) and saturate their outputs to 24 bits. The last layer is
linear and gives one raw value per axis.

### The output

1. The integral, scaled by its own constant, is added to the raw value
   (a direct integral path that bypasses the MLP), saturated to 29 bits.
2. A tanh (computed from a 1024-segment piecewise-linear table) maps it into
   −1 to +1.
3. That is scaled per sign to the [safe range](#safe-output-ranges): by
   `safe_hi` when positive, by `|safe_lo|` when negative.
4. The hold command is added and the sum is clamped to `[safe_lo, safe_hi]`.
   This is the command, kept with 8 fractional bits.
5. The DAC word is the command rounded to whole counts (and saturated to
   16 bits by the block).

The command is also remembered for the next tick's command residual.

### Enable, disable and reset

While `ENABLE` is low, the block outputs `HELD` and keeps re-initialising
its memory from the current inputs, with `HELD` as the last command and the
averages and integral at zero. On the first enabled tick it therefore takes
over from `HELD` without a jump (a *bumpless* hand-over). `INIT` high zeroes
everything and outputs 0. janus's closed-loop runs set `INIT` low with
`ENABLE` low (tracking, outputting 0), switch the amplifier outputs to the
block, then raise `ENABLE`.

## Fixed point and bit-exactness

The FPGA has no floating point. Every number is an integer with an implied
number of fractional bits: *Q.n* means the integer divided by 2^n. Positions
are Q.10 nm (1/1024 nm steps), the averages Q.12, network inputs Q.12, the
raw output and tanh Q.24, the command Q.8 DAC counts. Every division by a
power of two rounds half away from zero, and every narrowing saturates
(clamps) rather than wrapping. The formats and widths of a network are in
its `hdl/nn_consts.vhd` and `export_manifest.json`.

`src/janus_motus/nn_model.py` is a numpy port of nn-motion-control's
fixed-point reference model. It loads a network from the very files the
image is built from: `hdl/nn_consts.vhd` for every constant and scale, the
weights from `hdl/weights_lane<L>.mem` (16 lanes, the layout the FPGA uses),
the biases from `hdl/layer<k>_bias.mem`, the tanh table from
`hdl/tanh_values.mem` and `hdl/tanh_slopes.mem`, and `export.json` for the
number of layers and rows. Its `step` function is one enabled tick, and
`NnBlock` adds what the PandA block does around it (counts to Q.10 nm, the
rest, `HELD`, `INIT`).

Being [bit-exact](glossary.md#bit-exact) means this model gives the same
integers as the FPGA on every tick, with no tolerance. That makes three
things possible:

- a network's test vectors can be checked offline before any build
- a [shadow run](glossary.md#shadow-run) can prove the board computes
  exactly the network intended, tick by tick
- offline analyses (`nn linearize`, `nn injection`, `sim replay`) simulate
  the controller as deployed, not an approximation of it

The model is written for exactness, not speed.

## The network library

```
nn/
  README.md
  controllers/<name>/        deployable networks
  plants/<name>/             plant models of the stage
  tools/draw_suite.py        draws the evaluation suite's references
```

### A controller directory

| Path | What it is | Used by |
|---|---|---|
| `entry.toml` | what the network is and where it came from (below) | people (and `draw_suite.py` for the safe range) |
| `hdl/nn_consts.vhd` | every constant: shape, fixed-point formats and widths, scales, decays, normalisation, safe range, hold gain | the FPGA build, `nn_model` |
| `hdl/weights_lane0.mem` … `weights_lane15.mem` | the weights, one file per hardware lane, hex | the FPGA build, `nn_model` |
| `hdl/layer<k>_bias.mem` | each layer's biases, in accumulator units | the FPGA build, `nn_model` |
| `hdl/tanh_values.mem`, `hdl/tanh_slopes.mem` | the tanh table | the FPGA build, `nn_model` |
| `hdl/nn_manifest.json` | the export's summary of the HDL set | reference |
| `export.json` | the exporter's full description: architecture, features, quantisation, error scale and clip, input normalisation, resource report, the layers' weight codes, output mapping, safe range, hold feedforward | `nn_model` (layer count and rows) |
| `export_manifest.json` | fixed-point formats, widths, rounding, error memory, inputs, layers, tanh, hold gain, safe range in counts, and the list of vectors | reference |
| `checkpoint.pth` | the trained model in nn-motion-control's format | nn-motion-control |
| `provenance.json` | optional: how the network was made (method, base network, training config, plant, safe limits, checkpoint) | reference |
| `vectors/*.txt` | bit-exact closed-loop test vectors | the replay check, the HDL test benches |
| `references/suite_rest.npz` | optional: the evaluation suite's references, anchored at rest | `nn suite`, session suite items |

### entry.toml

janus's commands do not parse a controller's `entry.toml`. It is the record
a reader uses to know what the network is. Write every field:

| Field | Meaning |
|---|---|
| `kind` | `"controller"` |
| `name` | the directory name: what `image stage --nn`, `controller` and `nn_controller` refer to |
| `description` | one line: architecture (for example `3-axis MLP (24-128-128-3)`) and how it was trained |
| `servo_rate_hz` | the tick rate it was trained and exported for (10000). Configs' `rate_hz` must match |
| `axes` | `["x", "y", "z"]` |
| `safe_lo`, `safe_hi` | the per-axis command limits in DAC counts. A copy of `SAFE_LO` and `SAFE_HI` in `hdl/nn_consts.vhd`, which are what the hardware enforces. Check that they agree |
| `trained_on` | the data or plant it was trained on, and the network it was fine-tuned from, if any |
| `plant` | the plant model's name (under `nn/plants/` where janus has it) |
| `[source] repo` | `"nn-motion-control"` |
| `[source] checkpoint` | the checkpoint's path in that repository |
| `[source] config` | the training config in that repository |
| `[source] exported_with` | the export command (`nn-motion-control export-fpga`, 16 lanes) |
| `[source] imported` | the date it was copied in |
| `[source] tarball_sha256` | optional: the SHA-256 of the export archive received |

Comments record the result of the vector replay (for example "The 20
vectors replay bit-exactly through janus nn_model (80000 ticks, 0
mismatches)").

### Plant directories

`nn/plants/<name>/` holds models of the stage ("what the stage does with a
command"), each with an `entry.toml` (`kind = "plant"`, `name`,
`description`, `rate_hz`, `axes`, `units`, and a `[source]` table). There are
two kinds:

- a **modal plant** (`modal-<date>/`), written by `janus-motus sim
  export-plant`: `model.npz` (the stage's modes fitted to its measured
  [FRFs](glossary.md#frf)), `timing.toml` (the loop's timing: tick rate,
  command delay, encoder update rate and phase, count size), `vector.npz`
  (random commands and the model's answer, a check any reimplementation must
  pass) and `entry.toml`. See [plant-models.md](plant-models.md)
- a **learned plant** trained in nn-motion-control from janus's captures
  (`checkpoint.pth`, `config.json`, `system.toml`, `champions.json`), with
  its `entry.toml` naming its inputs and source. janus's commands do not
  load it: it is kept as the record of the plant an earlier network was
  trained on

## Where training happens

Networks are trained and exported in **nn-motion-control**, not here. janus
supplies the plant:

- `janus-motus sim export-plant --out nn/plants/modal-<date>` writes the
  modal plant described above, with the loop's real timing (13 µs command
  delay, 10 kHz hold, 15.15 kHz encoder updates in whole counts). A
  controller training config in nn-motion-control points its `modal_plant`
  at that directory (its `plant/modal.py` loads it), so the network is
  trained on the loop as deployed.
- Recorded captures (campaign, profile, travel) are the data a learned plant
  is trained on in nn-motion-control. See [capture.md](capture.md).

The exporter (`nn-motion-control export-fpga`) produces the HDL set, the
export records and the vectors that janus imports.

## Importing a new network

1. **Export** the trained network with nn-motion-control's `export-fpga`
   (16 lanes). Its output includes `hdl/`, `export.json`,
   `export_manifest.json`, `vectors/` and the checkpoint.
2. **Copy** it into a new directory `nn/controllers/<name>/`: `hdl/`,
   `vectors/`, `export.json`, `export_manifest.json`, `checkpoint.pth`, and a
   `provenance.json` if there is one. Use a new name for every network,
   never overwrite one already built into an image or used by a session.
3. **Replay the vectors** through `nn_model` and require zero mismatches.
   Each vector file starts with comment lines, then one take-over line
   (previous position ×3, previous reference ×3, held command ×3), then one
   line per tick: position ×3 and reference ×3 in (Q.10 nm, rest frame),
   command ×3 (Q.8 counts) and DAC ×3 (whole counts) out. This script checks
   every tick of every vector (the test suite does the same for one network
   in `tests/test_nn_model.py`):

   ```python
   # check_vectors.py: uv run python check_vectors.py <name>
   import sys
   from pathlib import Path

   import numpy as np

   from janus_motus.nn_model import NnConstants, initial_state, read_vectors, step

   root = Path("nn/controllers") / sys.argv[1]
   k = NnConstants.from_export(root)
   ticks = mismatches = 0
   for path in sorted((root / "vectors").glob("*.txt")):
       head, rows = read_vectors(path)
       state = initial_state(
           k, np.array(head[0:3]), np.array(head[3:6]), np.array(head[6:9])
       )
       for n, row in enumerate(rows):
           dac, state = step(k, state, np.array(row[0:3]), np.array(row[3:6]))
           ticks += 1
           if state.command.tolist() != row[6:9] or dac.tolist() != row[9:12]:
               mismatches += 1
               print(f"{path.name} tick {n}: model {state.command.tolist()} "
                     f"{dac.tolist()}, vector {row[6:12]}")
   print(f"{ticks} ticks, {mismatches} mismatches")
   ```

   A mismatch means the export and the model disagree: do not build it.
4. **Check the safe range** in `hdl/nn_consts.vhd` (`NN_SAFE_LO`,
   `NN_SAFE_HI`) is the one intended (see [below](#safe-output-ranges)).
5. **Suite references** (only for `nn suite` and session suite items): the
   suite is read from `references/suite_rest.npz` under the controller
   named. Copy one from another controller, or draw it with
   [`draw_suite.py`](#the-evaluation-suite).
6. **Write `entry.toml`** with every field above, and record the replay
   result in a comment.

Before building, the offline tools can already be pointed at the new
network: `nn linearize --controller <name>` predicts where its closed loop
would ring with the measured stage, and `sim replay` (which also accepts any
directory holding an `export.json`, such as a candidate straight from the
exporter) runs a session's inject items through a simulated loop. See
[analysis.md](analysis.md#nn-linearize-predicted-closed-loop-sensitivity) and
[plant-models.md](plant-models.md).

## Safe output ranges

Each network carries a per-axis command range in DAC counts, `safe_lo` and
`safe_hi` (for example `[-1286, -2062, -1336]` and `[1271, 1054, 1520]`).
It is chosen in nn-motion-control at training and export time, and janus
does not change it. It is enforced inside the network, by construction:

- the hold feedforward is clamped to it
- the network's own contribution is a tanh scaled to `safe_hi` (positive)
  or `|safe_lo|` (negative)
- their sum is clamped to `[safe_lo, safe_hi]` again before it leaves the
  block

So whatever its inputs, the block cannot command outside the range. The
watchdog's `max_output` is a separate, outer limit that janus checks while a
run is live, and trips on (see [safety.md](safety.md)). For the NN, a session
defaults to 2100 counts (just above the largest safe limit), a suite to 2100
and a single `nn run` to 200. Set `max_output` lower to trip earlier on a
first run.

## Building a network into an image

The network's weights are fixed when the FPGA is built:

```
uv run janus-motus image stage --nn v13t-band200
uv run janus-motus image steps
```

`image stage --nn <name>` copies the network's `hdl/nn_consts.vhd` beside
the NN block's code and its `.mem` files into the block's `hdl/mem/`, and
records the network in `build/stage.toml`. A finished image records it in
`build/images/<version>/fpga.toml` (`nn = "<name>"`). The block's VHDL is the
same for every network of the same shape, so switching networks is a
different `--nn` and a rebuild. The whole build, flash and verify sequence is
in [images.md](images.md).

At run time janus does not read which network the board carries. The
`controller` or `nn_controller` named in a config tells janus which model to
use for checks, labels and analysis. Only a shadow run against that name
proves the board computes that network.

## The shadow run: first hardware check

```
uv run janus-motus nn shadow examples/nn_shadow.json --dry-run
uv run janus-motus nn shadow examples/nn_shadow.json
uv run janus-motus nn shadow examples/nn_shadow_live.json
```

A [shadow run](glossary.md#shadow-run) runs the NN block on the board with
every amplifier output left exactly where it is, records what it outputs,
and replays the same inputs through `nn_model`
([cli.md#nn-shadow](cli.md#nn-shadow)). The stage is not driven. Before
starting, janus refuses if any axis's DAC output is wired to the NN block.
Every field it touches is put back afterwards, and the block is left in
reset and disabled.

`--dry-run` prints the plan and checks the rig's [board file](glossary.md#board-file)
for every NN field the run needs (`INIT`, `TICK`, `ENABLE`, and `POS`,
`REF`, `HELD`, `REST`, `OUT` per axis), without contacting the board. The
command exits with status 1 if a field is missing or the check fails.

### Mode exact

The block's position inputs come from PGEN1 to PGEN3, playing tables of
counts: the rest plus a sine per axis plus a step halfway, ending at rest.
`REF` is held at zero, `REST` is set to test values, `TICK` runs at the
configured rate, and `ENABLE` follows the first PGEN's `ACTIVE`, so the
block tracks the zeroed PGENs, then enables on the edge the tables start.
PCAP records the outputs and the PGEN values once per tick. The replay tries
the few possible fixed offsets (whether a tick sees this step's PGEN value or
the last, and which capture sample follows which tick) and passes only if,
at one of them, every tick's DAC word matches. The result reads
"Bit-exact: all N ticks' DAC words match nn_model".

### Mode live

The position inputs are the real encoders, `REST` is their measured mean
(20 reads), and the references come from the PGENs as that rest plus the
tables' motion (primed so the reference does not jump). The stage is still
not driven. The replay is fed the captured positions and references.
Occasionally an encoder updates between PCAP's read and the NN's (a few
clock cycles apart), so the NN saw a reading PCAP never recorded. The check
explains each difference as such a *read slip*: one reading on one axis,
changed by at most 25 counts, after which the replay matches the board for
the next 12 ticks. It passes when every difference after the first 4 ticks
is explained and the slips are no more frequent than
`max_slips_per_1000`. The result reports the exact ticks, the largest and
RMS difference, the slips and their period.

### Shadow config fields

| Field | Default | Meaning |
|---|---|---|
| `name` | required | run name: records go to `<out_dir>/<name>/<timestamp>/` |
| `rig` | required | the rig file, relative to the config |
| `controller` | required | the network in `nn/controllers` to check against |
| `out_dir` | `runs` | where records go, relative to the config |
| `block` | `NN1` | the NN block |
| `rate_hz` | 10000 | tick rate |
| `duration_s` | 2.0 | length of the tables |
| `rest_counts` | `[1500, -2500, 800]` | exact mode: the rest, in counts |
| `amplitude` | `[400, 300, 200]` | per-axis sine amplitude, counts |
| `frequency_hz` | `[3.0, 5.0, 7.0]` | per-axis sine frequency |
| `step` | `[150, -120, 90]` | per-axis step added halfway, counts |
| `mode` | `exact` | `exact` or `live` |
| `max_slips_per_1000` | 5.0 | live mode: the most read slips per 1000 ticks that still passes |

Unknown fields are refused. Files: `nn_shadow.h5` (the capture) and
`check.json` (the controller, mode, rest, and the check's result).

Run the exact mode after every new image, before anything drives the stage.
The live mode then checks the network on real encoder inputs.

## Closed-loop runs

```
uv run janus-motus nn run examples/nn_hold.json --dry-run
uv run janus-motus nn run examples/nn_hold.json --arm
uv run janus-motus nn run examples/nn_moves_50.json --arm
uv run janus-motus nn run examples/nn_drive_x.json --arm --against examples/runs/drive_x/<run>
```

`nn run` closes the NN on the stage ([cli.md#nn-run](cli.md#nn-run)). The
sequence, shared with every guarded run, is described in
[closed-loop.md](closed-loop.md): the rest measured, the reference tables
built around it and checked against the stage's allowed travel, the block
wired and tracking, the amplifier outputs handed to it, the watchdog started
(following error, output, a window around the moves, encoder health and the
block's `STATUS`), the block enabled, a 0.3 s hold, the reference, a short
hold, and the hand-back. A trip kills the CK3M's motors and hands the outputs
back. The config must name a `ck3m` for that reason.

`--arm` closes the driven axes' CK3M loops first (every `ck3m arm` check
must pass). `--dry-run` prints the plan, each axis's reference span and the
watchdog limits, then stops. The command exits with status 1 on a trip.

### The reference: three ways

Give exactly one of:

- `waypoints_um`: per axis, positions in µm from rest visited in order,
  starting and ending at 0, joined by moves at `velocity_um_s` and
  `acceleration_um_s2` with `dwell_s` at each point, with `hold_s` at rest
  before and after. An axis not named holds at rest.
- `drive`: a drive config whose own setpoint table each of its axes plays,
  with no hold added, so its `window` covers the same seconds as in a PID
  drive run. The drive table's rate must equal `rate_hz`. Other axes hold.
  At the end of an untripped run, the run is scored against the `--against`
  drive runs (see [analysis.md](analysis.md#nn-compare-an-nn-drive-run-against-pid-drive-runs)).
- neither: the stage holds at rest for `hold_s` either side (a hold run).

(`reference_um`, a full reference array, is set by `nn suite` and sessions,
not in a JSON config.)

### Run config fields

| Field | Default | Meaning |
|---|---|---|
| `name` | required | records go to `<out_dir>/<name>/<timestamp>/` |
| `rig` | required | the rig file |
| `controller` | required | the network in `nn/controllers` the board carries |
| `out_dir` | `runs` | where records go |
| `ck3m` | none, but required by `nn run` | the CK3M config, so a trip can kill the motors |
| `block` | `NN1` | the NN block |
| `rate_hz` | 10000 | tick rate |
| `waypoints_um` | none | see above |
| `velocity_um_s` | 50.0 | move speed |
| `acceleration_um_s2` | 500.0 | move acceleration |
| `dwell_s` | 0.5 | pause at each waypoint |
| `hold_s` | 1.0 | at rest before the first move and after the last |
| `drive` | none | a drive config, see above |
| `max_error_um` | 5.0 | watchdog: trip above this following error |
| `max_output` | 200.0 | watchdog: trip above this \|command\|, DAC counts |
| `window_margin_um` | 20.0 | watchdog: the allowed position window is the moves ± this |
| `armed` | true | false: the watchdog only watches and records, it does not trip |

Unknown fields are refused. A run writes `nn_run.h5` (encoders, PGEN
references, the NN outputs and timestamps, one sample per tick) and
`result.json` (the loop, the axes, the rest, the watchdog's record, whether
it tripped and why, the per-axis statistics, the controller and the
config), plus `comparison.md` and a following plot for a drive run.

A sensible order on a new network: a short hold with tight limits
(`examples/nn_hold.json`), small moves on one axis, then larger moves, then
a drive trajectory.

## The evaluation suite

```
uv run janus-motus nn suite examples/nn_suite_gentle.json --dry-run
uv run janus-motus nn suite examples/nn_suite_gentle.json --arm
```

The suite plays the workspace references of nn-motion-control's controller
evaluation suite, one guarded `nn run` per case, and stops at the first trip
([cli.md#nn-suite](cli.md#nn-suite)). The families are move, line, arc,
spiral, helix, raster and smooth.

**References.** `nn/tools/draw_suite.py` runs nn-motion-control's own
reference generator with the training reference spec and the suite's seeds,
anchored at rest (every row starts at rest with command 0, as the live stage
does), and writes `references/suite_rest.npz`: per family, an array of rows
× steps × 3 in nm from rest at 10 kHz, plus a `meta` record (seed, rows,
rate, case length, tail length, families, stage limits). Each row is drawn
1 s for the case plus a 0.5 s tail. It needs torch and a checkout of
nn-motion-control, so it runs outside janus's environment. The command is in
the script's docstring, and the paths it reads (including the controller
whose safe range it uses) are constants at its top. The output path is its
first argument.

**Each case** is played as: 0.2 s at rest, the 1 s case as drawn, the tail
multiplied by a smooth (minimum-jerk) window from 1 to 0 so the path fades
into rest, 0.2 s at rest. It is scored over the case alone, on the 3D error
norm `sqrt(e_x² + e_y² + e_z²)`: RMS, p50, p95, p99, worst, and the largest
\|output\|.

### Suite config fields

| Field | Default | Meaning |
|---|---|---|
| `name`, `rig`, `controller`, `out_dir`, `ck3m`, `block`, `rate_hz` | as for `nn run` | the suite needs `ck3m` |
| `references` | `suite_rest.npz` | file under `nn/controllers/<controller>/references/` |
| `families` | all | which families to play |
| `rows` | `[0, 1, 2, 3]` | which rows of each family |
| `max_peak_um` | none | skip cases whose peak displacement exceeds this |
| `max_speed_um_s` | none | skip cases whose peak speed exceeds this |
| `max_error_um` | 20.0 | watchdog, per case |
| `max_output` | 2100.0 | watchdog, per case |
| `window_margin_um` | 50.0 | watchdog window: the case's span ± this |
| `stop_on_trip` | true | stop at the first trip |

`--dry-run` lists each case's peak and speed, and the skipped ones and why.
The suite record (`<out_dir>/<name>/<timestamp>/`) holds one run record per
case (`<case>/<timestamp>/`), `summary.md` (a table per case: peak, peak
speed, RMS, p50, p95, p99, worst, largest output, trip) and `summary.json`
(the same, with the config and the references' meta). The command exits
with status 1 if any case tripped.

## Sessions and promoting a network

A [session](glossary.md#session) runs the NN and the PID on the same
references, interleaved and repeated, and is how networks are compared (see
[closed-loop.md](closed-loop.md) and [analysis.md](analysis.md)). Two session
config fields concern the NN:

| Field | Default | Meaning |
|---|---|---|
| `nn_controller` | `v13t-stage46` | the network the session's NN runs are attributed to |
| `nn_block` | `NN1` | the NN block |

`nn_controller` does not load anything onto the board. It names the network
janus assumes the image carries. It is recorded in `session.json`, labels
the NN in reports and figures, selects the suite references for suite items
(`nn/controllers/<nn_controller>/references/`), is the controller used for
moves items, and is the default network for `nn injection` and `sim replay`.
Sessions recorded before the field existed are read as `v13t-stage46`.

**Promoting a network** means making it the one the rig runs and every
config names:

1. Import it and replay its vectors ([above](#importing-a-new-network)).
2. Optionally predict its behaviour offline with `nn linearize` and
   `sim replay`.
3. Build and flash an image with `image stage --nn <name>` and verify it
   ([images.md](images.md)).
4. Run `nn shadow` (exact, then live) with `"controller": "<name>"`. Both
   must pass.
5. Run `nn run` holds and moves with tight limits, then `nn suite`.
6. Run a comparison session with `"nn_controller": "<name>"`, and read its
   report.
7. Set `controller` in the NN run, shadow and suite configs and
   `nn_controller` in the session configs to the new name, so every label,
   reference set and analysis matches what the board now runs.

The board carries one network at a time, so going back to an earlier network
is the same sequence with its name (the image build is the step that
changes the hardware).

## Related pages

- [analysis.md](analysis.md): reports, `nn compare`, `nn linearize`,
  `nn injection`
- [closed-loop.md](closed-loop.md): the guarded run, sessions and their
  configs
- [images.md](images.md): building and flashing an image
- [plant-models.md](plant-models.md): the stage model, `sim fit`,
  `sim export-plant`, `sim replay`
- [safety.md](safety.md): the watchdog, trips and the kill path
