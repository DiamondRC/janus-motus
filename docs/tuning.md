# Tuning SERVO_PID with Bayesian optimisation

The `tune` command group searches for better gains for the SERVO_PID block (the rewritten [PID](glossary.md#pid) [block](glossary.md#block) in the [PandA](glossary.md#panda) image) on one [axis](glossary.md#axis) of the [stage](glossary.md#stage). It works in two phases:

1. **Simulation** (`tune sim`): thousands of candidate gain sets are scored on a fitted model of the stage, with no hardware involved.
2. **Hardware** (`tune hw`): a small, guarded search on the real stage, confined to a narrow envelope around the best simulated result.

Neither phase edits the [rig file](glossary.md#rig-file). Each writes a `gains.toml` snippet that you apply yourself, either in a [session](glossary.md#session) (to compare it against the current gains) or in the rig file (to adopt it).

The optimiser is a port of the TuRBO-1 implementation in the bayesian_pid project (also known as panda_bo, Apache-2.0), which this tool replaces. The trust-region rules, the acquisition function, the score transform, the Gaussian-process model, the warm start and the restart policies are kept from it. The changes are listed in [The optimiser](#the-optimiser-turbo-and-the-gaussian-process).

The tuner needs the optional `tune` dependencies (CPU torch, botorch, gpytorch):

```bash
uv sync --extra tune
```

Every option of every command is listed in [cli.md](cli.md#tune). This page explains what the commands do and how they fit together.

## Contents

- [Workflow](#workflow)
- [What the SERVO_PID gains do](#what-the-servo_pid-gains-do)
- [The tune plan](#the-tune-plan)
- [The objective: what a gain set scores](#the-objective-what-a-gain-set-scores)
- [Stability screening](#stability-screening)
- [The search space](#the-search-space)
- [The optimiser: TuRBO and the Gaussian process](#the-optimiser-turbo-and-the-gaussian-process)
- [Lightly damped modes: plant_modes and mode-id](#lightly-damped-modes-plant_modes-and-mode-id)
- [check-sim: the gate before trusting the simulation](#check-sim-the-gate-before-trusting-the-simulation)
- [The simulation phase: tune sim](#the-simulation-phase-tune-sim)
- [The hardware phase: tune hw](#the-hardware-phase-tune-hw)
- [rescore](#rescore)
- [Using the result](#using-the-result)

## Workflow

1. **Install the extra.** `uv sync --extra tune`.
2. **Have a stage model.** The simulation needs a modal [plant](glossary.md#plant) model (`model.npz`) fitted to measured [frequency responses](glossary.md#frequency-response). See [plant-models.md](plant-models.md) for `sim fit`.
3. **Write a session with the reference motions** the tune is scored on (for example `examples/session_tune.json`), and **a tune plan** that names that session and tags each item as a tracking or a tripping reference (for example `examples/tune_servo.json`). See [The tune plan](#the-tune-plan) and [configs.md](configs.md).
4. **Record SERVO_PID runs at the rig gains and run the gate.** Run the session with the `servo` controller on the stage (see [closed-loop.md](closed-loop.md)), then:
   ```bash
   uv run janus-motus tune check-sim examples/runs/session_tune/<stamp> --plan examples/tune_servo.json
   ```
   Only continue if the simulation reproduces the stage (RMS ratio near 1, trips in the same runs, the same dominant error frequency). See [check-sim](#check-sim-the-gate-before-trusting-the-simulation).
5. **If the stage shows a lightly damped mode the model misses**, measure it with `tune mode-id` and add the printed entry to the plan's `plant_modes`. See [Lightly damped modes](#lightly-damped-modes-plant_modes-and-mode-id).
6. **Run the simulation phase.**
   ```bash
   uv run janus-motus tune sim examples/tune_servo.json
   ```
   Read `summary.md` in the run directory it prints.
7. **Optionally compare the simulated best on the stage** before searching there: add the sim run's `gains.toml` to a session as a named `pid_gains` controller beside `servo` and run it. See [Using the result](#using-the-result).
8. **Optionally measure the baseline on its own first.**
   ```bash
   uv run janus-motus tune hw examples/tune_servo.json --from examples/runs/tune_servo/<stamp> --baseline-only
   ```
9. **Run the hardware phase** (this moves the stage):
   ```bash
   uv run janus-motus tune hw examples/tune_servo.json --from examples/runs/tune_servo/<stamp>
   ```
   If it stops early, continue it with `--resume examples/runs/tune_servo_hw/<stamp>`.
10. **If needed, rescore** the hardware trials against another baseline with `tune rescore`.
11. **Use the result.** Compare the hardware run's `gains.toml` against the rig gains in a session, then copy its values into the rig file's `[pid.gains]` if you adopt it.

## What the SERVO_PID gains do

A [controller](glossary.md#controller) in [closed loop](glossary.md#closed-loop) reads the measured position, compares it with the [setpoint](glossary.md#setpoint) (where the stage should be), and computes a [command](glossary.md#command) for the [amplifier](glossary.md#amplifier). The difference between setpoint and position is the [following error](glossary.md#following-error). A [gain](glossary.md#gain) is a number that sets how strongly one ingredient of the command responds to its input.

SERVO_PID runs once per tick of the [loop rate](glossary.md#loop-rate) (10 kHz). The description below is taken from the [bit-exact](glossary.md#bit-exact) model of the block, `src/janus_motus/pid_model.py` (`ServoPid`), which is vendored from vhdl-panda-motion-controllers where it is the reference the VHDL is tested against.

### Units and timing

- The position input is the [encoder](glossary.md#encoder) in [counts](glossary.md#count). The block multiplies it by 0.256, so internally the position `y` is in nanometres.
- The setpoint `r` is in nanometres (the [PGEN](glossary.md#pgen) table).
- The error is `e = r - y`, in nanometres.
- The output `u` is in [DAC](glossary.md#dac) counts.
- `DT_I` and `DT_INV_I` are both 1 on this image. The time step is folded into the gains, so every "rate" below is a change per tick, not per second. Do not set `DT_I` to `1/rate`: that would rescale the whole loop.

For a tick `k`, write `Δx[k] = x[k] - x[k-1]` for the change since the previous tick.

### The command

```text
u[k] = KP · e[k]                      proportional feedback
     - KV · Δy[k]                     velocity feedback (measured position)
     + I[k]                           integral
     + 1024 · KD · Δe[k]              derivative (or -Δy[k] with DO_VEL_DIFF_I = 1)
     + KVFF · Δr[k]                   velocity feedforward
     + KAFF · (Δr[k] - Δr[k-1])       acceleration feedforward
     + KPFF1 · r[k]                   position feedforward
     + 1024 · KPFF0 · |r[k]| · r[k]   signed-square position feedforward

I[k] = clamp(I[k-1] + KI · e[k], -MAX_INTEGRAL_I, +MAX_INTEGRAL_I)

output = clamp(u[k], -MAX_OUTPUT_I, +MAX_OUTPUT_I), negated if DIR_TOGGLE_I = 1
```

The factor 1024 on KD and KPFF0 is how the bit-exact model applies those two gains (a consequence of the block's fixed-point layout): with the same numeric value they act about a thousand times more strongly than the others. The tuner does not rely on this formula. It identifies the feedback law directly from the bit-exact model (see [Stability screening](#stability-screening)), so every gain enters exactly as the FPGA computes it.

| Gain (rig name) | Multiplies | Kind | Tuned |
|---|---|---|---|
| `KP_I` | the error `e` (nm) | [proportional](glossary.md#proportional) [feedback](glossary.md#feedback) | yes |
| `KV_I` | the measured position's change per tick `Δy` (nm/tick), subtracted | velocity feedback (damping) | yes |
| `KI_I` | the error, added to the running integral every tick | [integral](glossary.md#integral) feedback | yes |
| `KD_I` | 1024 × the error's change per tick `Δe`, or 1024 × `-Δy` when `DO_VEL_DIFF_I` = 1 | [derivative](glossary.md#derivative) feedback | yes |
| `KVFF_I` | the setpoint's change per tick `Δr` (setpoint velocity) | [feedforward](glossary.md#feedforward) | yes |
| `KAFF_I` | the change of `Δr` per tick (setpoint acceleration) | feedforward | yes |
| `KPFF1_I` | the absolute setpoint `r` (nm) | feedforward | yes |
| `KPFF0_I` | 1024 × `|r| · r` | feedforward | yes |
| `MAX_OUTPUT_I` | none: the output clamp, ± DAC counts | limit | no (taken from the rig) |
| `MAX_INTEGRAL_I` | none: the integral clamp, ± DAC counts | limit | no (taken from the rig) |
| `DT_I`, `DT_INV_I` | the time step and its inverse (both 1 here) | timing | no |
| `DIR_TOGGLE_I` | flips the output's sign after the clamp | wiring | no |
| `DO_VEL_DIFF_I` | selects what the D term differentiates | option | no |

Some points a beginner should note:

- **Feedback and feedforward.** KP, KV, KI and KD react to the measured position. They decide whether the loop is stable and how it rejects disturbances. KVFF, KAFF, KPFF1 and KPFF0 react only to the setpoint. They anticipate the command a motion needs, which reduces the following error, but they cannot make a stable loop unstable. The screening step relies on this split.
- **KV is velocity feedback, not the D term.** It damps motion of the stage itself, regardless of the setpoint.
- **The integral never winds up.** It accumulates only while the previous output was inside the clamp (anti-windup), and it is clamped to `±MAX_INTEGRAL_I` every tick.
- **KPFF1 acts on the absolute setpoint**, not on the motion from rest. Because the block's position and setpoint are absolute, the stage's rest position matters to the simulation. This is why a tune plan has `rest_counts`.
- **KPFF0 is dangerous.** With the 1024 factor and a setpoint of order a millimetre (10⁶ nm), even the smallest representable value saturates the output. The screening step usually fixes it off.

The default value of every register, and where it is defined in the rig file, is in [rig.md](rig.md).

## The tune plan

A tune plan is a JSON file (examples: `examples/tune_servo.json`, `examples/tune_servo_wide.json`, `examples/tune_servo_y.json`, `examples/tune_servo_z.json`). Unknown top-level fields are rejected. Relative paths are resolved from the plan's own directory. The full field reference is also in [configs.md](configs.md).

| Field | Type | Default | Meaning |
|---|---|---|---|
| `name` | string | required | Names the output directories: `<out_dir>/<name>/` and `<out_dir>/<name>_hw/`. |
| `session` | path | required | A session config. It supplies the rig (and so the rig gains), the CK3M config, `out_dir`, `rate_hz`, the axis (its `pid_axis`) and the reference items. |
| `references` | object | required | `{"tracking": [item names], "tripping": [item names]}`. Every name must be an item of the session. Either list may be absent. |
| `objective` | string or object | `"blend"` | A preset name, or `{"preset", "weights", "ceiling_db", "floor_nm"}`. See [The objective](#the-objective-what-a-gain-set-scores). |
| `plant` | path | `../nn/plants/modal-20261210/model.npz` | The stage model (a `sim fit` output). |
| `rest_counts` | integer | 0 | The encoder reading at rest on the tuned axis, in counts. The simulated setpoint table is `rest_counts × 0.256` nm plus the motion. |
| `space` | object | `{}` | The search space. See [The search space](#the-search-space). |
| `sim` | object | `{}` | `seeds` (4), `budget` (100), `n_init` (12), `screen` (on for agnostic plans). See [tune sim](#the-simulation-phase-tune-sim). |
| `hardware` | object | `{}` | Hardware-phase settings. See [tune hw](#the-hardware-phase-tune-hw). Unknown keys are rejected when the hardware phase reads them. |
| `perturbations` | list | see below | Extra plants the gains must also survive: `[{"gain": 0.8}, {"delay_us": 20}, ...]`. Giving the list replaces the defaults. |
| `agnostic` | boolean | false | Ignore the rig's gains: search every gain's whole device range and score tracking against a fixed reference. |
| `reference_nm` | number | 100.0 | Agnostic plans only: the fixed reference every tracking metric is divided by. |
| `plant_modes` | list | `[]` | Measured lightly damped modes that replace the model's. See [plant_modes](#lightly-damped-modes-plant_modes-and-mode-id). |

The axis tuned is the session's `pid_axis` (or the rig's own PID axis if the session has none). The stage model is reordered so that axis comes first. Only that axis is commanded in the simulation, and the other axes sit at command 0, as they do in a real SERVO_PID run.

A reference item is any session item kind (`drive`, `hold`, `shape`, `moves`, `suite`). Each case it plays is simulated exactly as the session would play it. For the item kinds and their fields see [configs.md](configs.md).

Minimal plan:

```json
{
  "name": "tune_servo",
  "session": "session_tune.json",
  "references": {
    "tracking": ["drive", "hold"],
    "tripping": ["line_+x_1.5mm_s", "line_-x_3mm_s"]
  },
  "objective": "blend",
  "plant": "../nn/plants/modal-20261210/model.npz",
  "rest_counts": -10565,
  "space": {"decades": 1.0},
  "sim": {"seeds": 4, "budget": 100, "n_init": 12},
  "hardware": {"budget": 100, "envelope": 1.5, "max_trips": 10, "incumbent_repeats": 2}
}
```

## The objective: what a gain set scores

The optimiser minimises a single number, the [objective](glossary.md#objective) or score. Lower is better. A gain set that matches the rig's current gains on tracking scores about 1.0.

### Tracking and tripping references

Each reference item named in the plan has a role:

- **Tracking references** measure how closely the stage follows ordinary motions. Their metrics are compared with the **baseline**: the same metrics at the rig's current gains.
- **Tripping references** are motions hard enough that the rig gains [trip](glossary.md#trip) the [watchdog](glossary.md#watchdog) on them (in `session_tune.json`, fast 600 µm lines with a 20 µm error limit). Their metrics are compared with the item's watchdog limit, so the score measures the margin to a trip.

The metrics per case:

| Role | Item kind | Metrics (weight) | Divided by |
|---|---|---|---|
| tracking | `drive` | `window_std` (1): the standard deviation of the following error inside the drive config's window. `run_rms` (1): the [RMS](glossary.md#rms) following error over the whole run. `lead` (0.5): the mean error while cruising (setpoint speed at least 90% of its peak), averaged in magnitude over the two directions. | the baseline's value |
| tracking | any other kind | `rms` (1) and `p99` (1): the RMS and the 99th [percentile](glossary.md#percentile) of the absolute error over the case's scored rows | the baseline's value |
| tripping | any kind | `max` (1): the largest absolute error. `rms` (1). | the item's `max_error_um` watchdog limit (default 20 µm), in nm |

### How the ratios combine

Each metric `m` with reference value `ref` becomes a ratio:

```text
ratio = (m + floor_nm) / (ref + floor_nm)
```

`floor_nm` (default 5 nm) stops a metric close to zero from dominating. Ratios are combined geometrically (averaged in log space), first within a case by the weights above, then across the cases of each role. A 10% improvement therefore counts the same wherever it is made.

```text
tracking = exp(mean over tracking cases of the weighted mean log ratio)
tripping = exp(mean over tripping cases of the weighted mean log ratio)
score    = exp((w_tracking · ln tracking + w_tripping · ln tripping) / (w_tracking + w_tripping))
           × 2 ^ (w_sensitivity · excess_db / 3)
```

The last factor is a robustness penalty. `excess_db` is how far the peak of the [sensitivity function](#the-sensitivity-function) rises above `ceiling_db` (default 6 dB), taking the worst over the nominal plant and every perturbed plant. Every 3 dB of excess multiplied by `w_sensitivity` doubles the score.

### Presets and weights

| Preset | `tracking` | `tripping` | `sensitivity` |
|---|---|---|---|
| `tracking` | 1.0 | 0.0 | 0.1 |
| `tripping` | 0.0 | 1.0 | 1.0 |
| `blend` (default) | 0.5 | 0.5 | 0.5 |
| `custom` | 0 | 0 | 0 (set them in `weights`) |

As an object, the objective is:

```json
"objective": {"preset": "blend", "weights": {"sensitivity": 1.0}, "ceiling_db": 6.0, "floor_nm": 5.0}
```

`weights` overrides individual weights of the preset. Only references whose role has a weight above zero are simulated, and the plan must name at least one. `tune sim --objective tracking|tripping|blend` overrides the plan's preset (and its weights, ceiling and floor revert to their defaults). `tune hw` always uses the preset the sim run used.

### The sensitivity function

The sensitivity function `S(f) = 1 / (1 + L(f))` describes how a disturbance at frequency `f` appears in the following error once the loop is closed. `L(f)` is the loop gain: the controller's feedback law times the plant's [frequency response](glossary.md#frequency-response), including the 10 kHz command hold, the 13 µs compute delay and the encoder's average age (half of its 15.15 kHz update period). Where `|S|` is below 1 (0 dB) the loop suppresses disturbances. Where it rises above 1 it amplifies them, and a high, narrow peak means a lightly damped closed loop that rings at that frequency. The peak is computed over 1 Hz to 4 kHz.

### Perturbed plants

The model is never exact, so each gain set is also checked on perturbed copies of it. The defaults are:

| Perturbation | Purpose |
|---|---|
| stage gain × 0.8 | the stage is weaker than modelled |
| stage gain × 1.25 | the stage is stronger than modelled |
| +20 µs extra delay | more [latency](glossary.md#latency) than modelled |
| measured-mode residues × 1.3, rotated +25° | uncertainty of a measured mode (only when `plant_modes` is set) |
| measured-mode residues × 1.3, rotated −25° | as above |

A plan's `perturbations` list (`gain`, default 1.0, and `delay_us`, default 0) replaces all of these, including the measured-mode ones.

### Stability checks and trips

Whatever the weights, every gain set is checked for stability on the nominal plant and on every perturbed plant:

1. **Closed-loop poles.** The linear loop is assembled exactly at the 10 kHz tick and its slowest-decaying pole is found. A pole that grows (rate ≥ 0) is reported as `growing <f> Hz mode`. This catches a mode that grows too slowly for any short simulation to show.
2. **A 50 µm step.** A smooth 50 µm move is simulated for 0.6 s. It fails as `runaway` if the error exceeds 20 µm, `output saturated` if more than 1% of ticks sit on `MAX_OUTPUT_I`, or `output chatter` if the tick-to-tick change of the output over the last 1000 ticks has a standard deviation above 100 DAC counts (a limit cycle that would never reach the error limit).

A reference case also trips if its simulated error passes the item's watchdog limit. Any trip adds `1000 × (2 - survived)` to the score, where `survived` is the mean fraction of each case's table completed before its trip. A tripping gain set therefore always scores above any gain set without a trip, and among tripping sets the one that got further ranks better.

### How a case is simulated

The simulation (`src/janus_motus/pid_sim.py`) closes the bit-exact `ServoPid` on the modal stage model (`src/janus_motus/stage_sim.py`). The stage model is a sum of resonant [modes](glossary.md#mode), stepped exactly between events: encoder updates at 15.15 kHz (in whole 0.256 nm counts), the PID's 10 kHz tick, and the command arriving 13 µs after the tick and held until the next one. As on the hardware, the PID starts from [rest](glossary.md#rest) with the setpoint held at the table's first value for 0.3 s (3000 ticks), then the table plays. No disturbance or sensor noise is added in tuning. This is why the simulated tracking metrics of a quiet case (a hold, or a drive's window standard deviation) sit far below what the stage shows, and why the hardware phase measures its own baseline.

### Agnostic plans

With `"agnostic": true` the plan knows no gains:

- tracking metrics are divided by `reference_nm` (default 100 nm) instead of the baseline. In log space a constant reference shifts every score alike, so the ranking is unchanged.
- the search space is each gain's whole device range (see [The search space](#the-search-space)).
- the rig gains are not evaluated or used as a starting point.
- screening runs before the search by default.
- the hardware phase measures no baseline.

Agnostic plans are meant for an axis whose rig gains are not a useful starting point, for example when the session moves SERVO_PID to another axis with `pid_axis` (`examples/tune_servo_y.json`, `examples/tune_servo_z.json`).

## Stability screening

For an agnostic plan the device range spans nine or more decades per gain, and almost every random point there is unstable. Every such point scores as a trip, the scores carry no gradient, and the optimiser has nothing to follow. The screening step (`src/janus_motus/tune/screen.py`) finds the region where the objective is informative before the search starts. It needs no gain values, only the loop's structure.

1. **Loop terms.** A gain is a loop term if changing it changes the PID's linear feedback. The feedback is identified from the bit-exact model: a random position is fed in with the setpoint still, and a least-squares fit gives 12 taps plus an integrator. A gain whose taps are unchanged at four random points is a feedforward term. In practice KP, KV, KI and KD are loop terms and the feedforward gains are not.
2. **Linear map.** `points` (16384) Sobol points over the loop terms only, with the other terms off. For each point: the slowest closed-loop pole and the peak `|S|` on every plant, and a stiffness figure (the largest `|S|` at `stiff_hz`, default 1, 5 and 20 Hz: how much of a slow disturbance gets through). A point is *allowed* if every pole decays and every peak is within `ceiling_db`. This takes about 1 ms per point.
3. **Screening each other term.** The stiffest allowed points are evaluated in full (all references), in order, until `bases` (16) have no trip or `tries` (96) have been evaluated. Each feedforward term is then set to `levels` (8) values spread over its range on every clean base. A term that trips at every level on every base is fixed off. Otherwise its range shrinks to the levels that ran clean, widened by one level on each side.
4. **Pool.** The `pool` (512) stiffest allowed points become starting points for the search (their loop terms from the map, the other terms drawn from their screened ranges). Every seed's initial design draws from this pool before using any Sobol point.

Screening is on by default for agnostic plans and off otherwise. Control it with `sim.screen`: `false` turns it off, `true` turns it on with the defaults, and an object sets any of `points`, `stiff_hz`, `bases`, `tries`, `levels`, `pool`, `seed` (default 7). Unknown keys are rejected.

The run writes the result to `screen.json` and appends a "Screening" section to `summary.md` (loop terms, how many map points were stable and allowed, how many bases ran clean, and per term the clean levels, the verdict and the range searched).

## The search space

The optimiser works in a unit cube: each searched gain is a coordinate between 0 and 1. The space (`src/janus_motus/tune/space.py`) maps those coordinates to gain values.

The eight tunable gains are `KP_I`, `KV_I`, `KI_I`, `KD_I`, `KVFF_I`, `KAFF_I`, `KPFF1_I` and `KPFF0_I`. Every other rig gain (the clamps, timing and option registers) is fixed at the rig's value.

### Log scaling

Gains matter in proportion, not in absolute steps: doubling a gain is a similar change whether it is 0.001 or 1. A log-scaled dimension spreads the unit range evenly over the decades, so the optimiser explores 0.001 to 0.01 as thoroughly as 0.1 to 1. Linear scaling is available for a gain whose range includes zero.

### Centred on the rig gains (default)

With `"range": "rig"` (the default):

- a gain that is positive in the rig is searched on a log scale from `rig / 10^decades` to `rig × 10^decades` (`decades` default 1.0, so a factor of 10 either way), clipped to what the register can hold.
- a gain that is zero (or negative) in the rig stays fixed unless the plan gives it a range.

The rig gains are evaluated first in every seed, so the optimiser knows where the current setting is.

### Agnostic, or flat over the device range

With `"range": "device"` (the default for an agnostic plan), every tunable gain spans its register's whole positive range on a log scale, from one least-significant bit to the largest writable value. Because a log scale cannot reach zero, the bottom 5% of each dimension is an *off zone* that sets the gain to exactly 0. This is a flat prior: no value is favoured.

### Per-gain overrides

```json
"space": {
  "decades": 1.0,
  "range": "rig",
  "gains": {
    "KP_I": {"lo": 0.004, "hi": 0.4, "log": true},
    "KD_I": {"lo": 0, "hi": 0.01, "log": false},
    "KPFF0_I": "fixed"
  }
}
```

| Key | Meaning |
|---|---|
| `decades` | Half-width of the default log range, in decades. Default 1.0. |
| `range` | `"rig"` or `"device"`. Default `"rig"` (`"device"` for agnostic plans). |
| `gains.<name>` | `"fixed"` keeps the rig value. An object `{"lo", "hi", "log"}` sets the range, and `log` defaults to true when `lo > 0`. A log range needs `lo > 0`. The range must fit the register. |

### Fixed-point quantisation

Each register holds a [fixed-point](glossary.md#fixed-point) number of 32 bits: KP, KV, KI, KD, KVFF, KPFF0 and KPFF1 have 25 fractional bits (a step of 2⁻²⁵ ≈ 3.0 × 10⁻⁸, maximum just under 64), and KAFF has 20 fractional bits (step 2⁻²⁰ ≈ 9.5 × 10⁻⁷, maximum just under 2048). Every candidate is rounded onto this grid before it is scored, so the score always belongs to gains the PandA can actually hold, and two candidates that round to the same register values score the same.

## The optimiser: TuRBO and the Gaussian process

The search is [Bayesian optimisation](glossary.md#bayesian-optimisation): it builds a statistical model of the score from the gain sets evaluated so far, and uses the model to choose the next gain set worth trying. This suits problems where each evaluation is expensive (a simulation of every reference, or a run on the stage) and there is no gradient to follow.

### The Gaussian process

The model is a [Gaussian process](glossary.md#gaussian-process) (GP). Given the evaluated points, it predicts for any untried point both an expected score and an uncertainty. Points close to evaluated ones are predicted confidently, and distant points are uncertain. Here:

- it models `log10(score)`, standardised, so that a factor of two counts the same at any level.
- the kernel (the rule for how quickly correlation fades with distance) is a Matérn 5/2 kernel with a separate length scale per gain (ARD). A gain the score barely depends on gets a long length scale.
- observation noise is held near zero in simulation, which is deterministic, and learned from the data on hardware, which is not.
- if the standard fit fails, an Adam optimiser fits it instead.

### Choosing the next point

The next candidate is the point that maximises the *log expected improvement*: the expected amount by which it would beat the best score so far, given the GP's prediction and uncertainty. This balances trying points predicted to be good against trying points that are uncertain.

### The trust region (TuRBO)

[TuRBO](glossary.md#turbo) (trust-region Bayesian optimisation) restricts the candidate to a box around the best point so far, because a GP is only reliable near its data:

- the box is centred on the best evaluated point. Its edge starts at 0.8 of the unit cube (at most 1.6), and each gain's side is stretched or shrunk by that gain's GP length scale.
- after 5 consecutive improvements (by more than 0.1% of the best score), the box doubles.
- after `max(4, number of searched gains)` consecutive failures, it halves.
- when it shrinks below 0.5⁷ of the cube, the region is exhausted and a **restart** begins: a fresh initial design and a fresh box.

### Initial design, seeds and replay

Each restart opens with `n_init` points before the GP takes over. In simulation these are drawn from the screening pool if there is one, then from a scrambled Sobol sequence (a low-discrepancy sequence that covers the cube more evenly than random points). The rig gains, when used, are added as a prior evaluation of the first region and count toward the budget.

Torch runs with one thread per process, and every random generator is seeded. A seed therefore replays exactly. Parallelism comes from running several seeds in separate processes.

### Changes from the original

Compared with bayesian_pid, the objective is any function of the unit cube, the GP's observation noise can be learned (for hardware), prior evaluations can seed the first region (for resume), and every evaluation is reported as it happens.

## Lightly damped modes: plant_modes and mode-id

The stage model's fit bounds each [mode](glossary.md#mode)'s [damping](glossary.md#damping) below at 1%. A real mode that is much more lightly damped (a very sharp [resonance](glossary.md#resonance)) is narrower than the measured response can resolve, so the fit places it at the 1% floor with a misfitted strength. Such an error can flip the sign of the loop's effect on the mode: the model predicts gains that damp it while the stage shows it slowly growing.

`tune mode-id` measures such a mode on the stage from two recordings:

- **open loop**: an idle capture with the loop in reset (for example a session's `floor_end_idle.h5`), where the mode rings at its own frequency and decay rate.
- **closed loop**: one or more closed-loop runs with known gains, where the loop has moved the mode's pole.

From the shift of the pole between the two, and the PID's identified feedback law at the mode's frequency, it computes the mode's true residue (its strength and phase in the response) on the tuned axis. Each recording is band-passed around the mode (third-order Butterworth, zero phase), 0.3 s is trimmed from each end, and the slopes of the log envelope and of the unwrapped phase give the decay rate and frequency. Several closed runs are averaged.

```bash
uv run janus-motus tune mode-id examples/tune_servo_y.json \
  --open examples/runs/session_y_first/<stamp>/floor_end_idle.h5 \
  --closed examples/runs/session_y_first/<stamp>/<case>/<run> \
  --gains examples/runs/tune_servo_y/<stamp>/gains.toml \
  --near 122.7 --band 115 130
```

| Option | Meaning |
|---|---|
| `PLAN` | the tune plan: plant model and axis |
| `--open` | the idle capture with the mode ringing |
| `--closed` | closed-loop run directories (or `nn_run.h5` files) under `--gains` (repeat the option for several) |
| `--gains` | a TOML file with `[pid.gains]` (a tune run's `gains.toml`), applied over the rig gains |
| `--near` | the frequency of the model's mode, in Hz (a model mode must lie within 2%) |
| `--band` | the band-pass range around the ringing, `LO HI` in Hz |

It prints one `plant_modes` entry and edits nothing. Add it to the plan:

```json
"plant_modes": [
  {
    "near_hz": 122.7,
    "hz": 122.5591,
    "zeta": 0.0001845,
    "residues": {"y,y": [-1.25492, -2.29048]},
    "source": "tune mode-id: ..."
  }
]
```

| Field | Meaning |
|---|---|
| `near_hz` | selects the model mode nearest this frequency (within 2%) |
| `hz` | the measured frequency the mode is moved to |
| `zeta` | the measured damping ratio |
| `residues` | `"<output axis>,<input axis>": [real, imaginary]` residues to set |
| `source` | a free-text note of where the measurement came from |

With `plant_modes` set, the measured-mode perturbations (residue × 1.3, rotated ±25°) join the perturbed plants, because a residue from one pole shift is only known to perhaps 20 to 30%. `tune check-sim` and `tune mode-id` themselves use the model without `plant_modes`.

## check-sim: the gate before trusting the simulation

A simulated optimum is only useful if the simulation reproduces the stage. `tune check-sim` replays SERVO_PID runs recorded by a session at the rig gains through the simulated loop, with each run's own setpoint table and measured rest position, and compares them with what the stage did.

```bash
uv run janus-motus tune check-sim examples/runs/session_tune/<stamp> --plan examples/tune_servo.json
```

- `SESSION` is a session run directory. Every run under it whose path matches `servo_*/*/result.json` and that has an `nn_run.h5` capture is replayed (the `servo` controller at the rig gains, not named `pid_gains` sets).
- `--plan` (default `examples/tune_servo.json`) supplies the plant model, the axis and the rig gains.
- `--select TEXT` keeps only runs whose path contains `TEXT`. `--every N` keeps every Nth run.

It writes `tune_check_sim.md` in the session directory and prints it. For each run:

| Column | Meaning |
|---|---|
| HW RMS nm / sim RMS nm / ratio | RMS following error on the stage and in simulation, up to the stage's trip if it tripped |
| HW trip / sim trip | the sample at which the error first passed the run's watchdog limit, or `-` |
| HW peak Hz / sim peak Hz | the dominant frequency of the error between 10 and 80 Hz |

The footer gives in how many runs the trips agree and the median and range of the sim/stage RMS ratio. Trust `tune sim` when trips agree, the ratio is close to 1 and the peaks coincide. If they do not, improve the model (see [plant-models.md](plant-models.md)) or add `plant_modes` before tuning.

## The simulation phase: tune sim

```bash
uv run janus-motus tune sim examples/tune_servo.json [--objective blend] [--seeds 4] [--budget 100] [--jobs 8]
```

No hardware is touched and the rig is not edited.

| Setting | Plan key | Option | Default |
|---|---|---|---|
| independent searches, one per process | `sim.seeds` | `--seeds` | 4 |
| evaluations per seed (prior evaluations included) | `sim.budget` | `--budget` | 100 |
| initial design size per restart | `sim.n_init` | none | 12 |
| worker processes | none | `--jobs` | number of CPUs (capped at the seed count for the search) |
| screening | `sim.screen` | none | on for agnostic plans |

Steps:

1. The plan is loaded, the stage model reordered for the axis, and (unless agnostic) the rig gains scored as the baseline.
2. Screening runs if enabled.
3. Each seed (numbered 1 to N) runs in its own process: the rig gains as a prior point (unless agnostic), then TuRBO until its budget is spent.
4. The best result across seeds is rescored and written out.

Outputs, in `<session out_dir>/<plan name>/<YYYYMMDD-HHMMSS>/` (a `latest` link points at the newest):

| File | Contents |
|---|---|
| `plan.json` | the plan as run: objective, references, plant, rest, axis, the space and (screened) the space searched, perturbations, seeds, budget, `n_init`, rig gains, fixed fields and the rig gains' full score |
| `screen.json` | screened runs only: the linear map counts, bases, per-term verdicts, the reduced space and the starting pool |
| `evaluations.jsonl` | one line per evaluation as it happens: seed, gains, unit-cube position, elapsed time, total, terms, trips, sensitivity peaks per plant and per-case metrics |
| `best.json` | the best gain set (all gains), its seed and its full score |
| `gains.toml` | a `[pid.gains]` snippet of the searched gains, with a comment naming the run, objective and score |
| `summary.md` | the rig gains and the best against each other: score and terms, each gain (rig, tuned, ratio), each case's metrics, the sensitivity peak per plant, each seed's best, the screening report, and a map of the space (how many evaluations were stable and within the sensitivity ceiling, the failure reasons, and each gain's range over the allowed evaluations and over their best tenth) |

The map at the end of `summary.md` is useful even when the best result is not adopted: it shows which region of each gain is stable and which part of it scores well.

## The hardware phase: tune hw

`tune hw` continues a simulation result on the stage. **It moves the stage.** Read [safety.md](safety.md) and [ck3m.md](ck3m.md) first.

```bash
uv run janus-motus tune hw examples/tune_servo.json --from examples/runs/tune_servo/<stamp>
```

| Option | Meaning |
|---|---|
| `PLAN` | the tune plan the sim run used. Its session must name a CK3M config. |
| `--from` | the `tune sim` run directory. Its `best.json` gives the starting gains, and its `plan.json` the objective preset. |
| `--resume` | continue an earlier `tune hw` run directory |
| `--arm` / `--no-arm` | arm the motors first and re-arm after a trip (default), or require them armed already, in which case a trip stops the tune |
| `--leave-armed` | leave the motors armed at the end (default: killed) |
| `--yes` | skip the confirmation |
| `--baseline` | use this `baseline.json` (or a `tune hw` run holding one) instead of measuring the baseline |
| `--baseline-only` | measure the baseline, write `baseline.json`, and stop |

### Settings

The plan's `hardware` object (unknown keys rejected):

| Key | Default | Meaning |
|---|---|---|
| `budget` | 100 | stage trials, including resumed ones |
| `envelope` | 1.5 | each searched gain stays within × or ÷ this factor of the sim best (log gains), or ± (envelope − 1) × its span (linear gains), inside the plan's space |
| `max_trips` | 10 | the tune stops once trips exceed this |
| `incumbent_repeats` | 2 | extra runs of the best trial at the end |
| `baseline_repeats` | 3 | runs of the tracking references at the rig gains, for the baseline |
| `n_init` | 4 | initial points, all near the sim best |
| `warm_radius` | 0.1 | how far (in the envelope's unit cube) the initial points may sit from the sim best |
| `length` | 0.2 | the trust region's starting edge in the envelope's unit cube |
| `length_max` | 0.4 | its largest edge |

### Sequence and safety behaviour

1. **Preflight.** With `--arm`, the motors are armed (refusal stops the run). The CK3M is checked (queries only). The SERVO_PID is wired onto the session's `pid_axis` if it differs from the rig's own axis.
2. **Envelope.** The search space is the plan's space narrowed to the envelope around the sim best. Gains the sim best has at exactly 0 (off) stay off.
3. **Confirmation.** The first trial's gains are printed and you are asked "Run it on the stage?" (default no) unless `--yes`.
4. **Baseline.** Unless a baseline is given, resumed or the plan is agnostic, the rig gains run every tracking reference `baseline_repeats` times. The mean measured metrics replace the simulated baseline (the simulation has no disturbance, so its quiet-case metrics are far below the stage's). The tripping references keep the simulated baseline: at the rig gains they trip, and the simulation matches the stage up to the trip. A table of the rig gains' measured against simulated metrics is printed. `baseline.json` is written. With `--baseline-only` the command stops here.
5. **Search.** TuRBO starts from the sim best with a small trust region and learned observation noise. On a trust-region collapse the search ends (it does not restart). For each candidate:
   - it is first scored in **simulation**. If the simulation reports any trip (a reference, or instability on any perturbed plant), it never reaches the stage. It is logged as `rejected by sim` with its simulated score.
   - otherwise each reference runs on the stage through the guarded closed-run path: the watchdog armed, the motors killed on a trip. Only the searched gains change. The tracking references run first.
   - a trip ends the trial. The references it did not reach count as not survived (metrics 10 × baseline).
   - after every trial, tripped or not, the rig gains are written back to the PID, read back and checked against the rig file. A mismatch is printed as `RESTORING THE RIG GAINS FAILED`.
   - after a trip, the tune waits 2 s and re-arms the motors (every arm check runs again). It stops if trips exceed `max_trips`, if `--no-arm` was given, or if re-arming is refused.
   - the score is the simulation objective's formula applied to the measured metrics, against the measured baseline. Sensitivity and stability terms still come from the model.
6. **Incumbent repeats.** Unless the tune was stopped, the best stage trial is run `incumbent_repeats` more times and reported by the mean of its scores.
7. **End.** However the tune ends (finished, failed, stopped or interrupted), the rig gains are restored and read back, the PID is wired back to its own axis, and the motors are killed unless `--leave-armed`. If the kill fails, the command prints the `ck3m kill` command to run by hand.

### Outputs

In `<session out_dir>/<plan name>_hw/<YYYYMMDD-HHMMSS>/`:

| File | Contents |
|---|---|
| `plan.json` | the plan, the sim run and its best gains, the objective, the hardware settings, the envelope space and the rig gains |
| `baseline.json` | `{"source", "measured"}`: the baseline metrics by `item/case/metric` |
| `baseline/<n>/<item>/<case>/` | the baseline runs |
| `trials/<nnn>/<item>/<case>/` and `trials/best_<n>/...` | each trial's runs ([run records](glossary.md#run-record)) |
| `evaluations.jsonl` | one line per trial: `trial`, `kind` (`baseline`, `search` or `incumbent`), `how` (`stage`, `tripped` or `rejected by sim`), gains, unit-cube position, time, total, terms, trips, sensitivity and per-case metrics with each run's record path |
| `best.json` | the best stage trial, its gains, the scores of it and its repeats, their mean, and why the tune stopped, if it did |
| `gains.toml` | `[pid.gains]` of the searched gains of the best trial |
| `summary.md` | trial counts (on the stage, tripped, rejected), the best trial and its repeats, each gain (rig, best, envelope) and the best trial's measured metrics |

### Resume

`--resume <tune hw run>` continues in the same directory. The envelope is read from its `plan.json`, its earlier search trials are fed to the GP as prior evaluations (rescored against the current baseline) and count toward the budget, and trial numbering continues. If the directory has a `baseline.json`, it is used and `--baseline` is refused. An agnostic plan refuses `--baseline` and `--baseline-only`.

## rescore

The score depends on the baseline. A baseline measured on a quiet day and one measured on a noisy day rank the same trials differently. `tune rescore` recomputes every stage trial of a `tune hw` run against another baseline, offline:

```bash
uv run janus-motus tune rescore examples/runs/tune_servo_hw/<stamp> --baseline examples/runs/tune_servo_hw/<other stamp>
```

`--baseline` is a `baseline.json` or a `tune hw` run directory holding one (for example one made with `--baseline-only`). Trials rejected by the simulation are left out. It writes `rescore.md` in the run directory: each trial's original score and rank, its rescored score and rank, its tracking and tripping terms, and the new baseline's measured against simulated metrics.

## Using the result

Both phases write `gains.toml`:

```toml
# tune hw 20261216-101500: trial 17, mean score 0.8123 over 3 runs
[pid.gains]
KP_I = 0.01660194993
KV_I = 0.6687248349
KI_I = 7.298588753e-05
KVFF_I = 0.6666418016
KAFF_I = 17.04247379
KPFF1_I = 0.000923126936
```

(Values are illustrative.) It holds only the searched gains. Gains that were fixed, including gains a screened or enveloped search fixed at 0, are not in it.

**Compare before adopting.** A session can run any number of named SERVO_PID gain sets beside the rig's own `servo` controller through `pid_gains`. An entry is either an inline object of the gains that differ from the rig's (keys starting with `_` are notes) or a path to a TOML file with `[pid.gains]`, such as a tune run's `gains.toml`:

```json
{
  "name": "session_ab",
  "rig": "rig.toml",
  "ck3m": "ck3m.toml",
  "controllers": ["servo", "tuned"],
  "pid_gains": {
    "tuned": "runs/tune_servo_hw/<stamp>/gains.toml"
  },
  "items": [ ... ]
}
```

Each named set runs as a controller of its own and is reported side by side with the others. When the session sets `pid_axis` to an axis other than the rig's, the rig's own gains do not apply there, so only named `pid_gains` sets may run. See [closed-loop.md](closed-loop.md) and [configs.md](configs.md).

**Adopt.** Copy the values into the rig file's `[pid.gains]` (see [rig.md](rig.md)). Every value is checked against its register's range and resolution when the rig file is loaded.
