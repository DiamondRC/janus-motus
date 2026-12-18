# JSON configuration formats

Every run that janus-motus makes is described by a JSON file. This page lists each format, what reads it, every field it accepts, and a minimal example. The [rig file](glossary.md#rig-file) (TOML) and [board files](glossary.md#board-file) are described in [rig.md](rig.md). The CK3M description (`ck3m.toml`) is described in [ck3m.md](ck3m.md).

Working examples of every format live in `examples/`. The tables below give the field name, its JSON type, its units, its default (a dash means the field is required), and what it does.

## Conventions shared by every format

- **Relative paths are resolved against the config file's own directory**, not the current working directory. `"rig": "rig.toml"` in `examples/drive.json` means `examples/rig.toml`.
- **`out_dir`** defaults to `"runs"` (relative to the config). Each run is written to `<out_dir>/<name>/<timestamp>/`, where the timestamp is the local start time (`YYYYMMDD-HHMMSS`, with a `-2`, `-3` suffix if two runs start in the same second). A symlink `<out_dir>/<name>/latest` points at the newest run.
- **`axes`** is a list of [axis](glossary.md#axis) names taken from the rig file (for example `["x"]`). Where it is optional, the default is every axis the rig defines, and naming an axis that the rig does not define is an error.
- **`ck3m`** is an optional path to a CK3M description. When given, commands that can drive the stage check the [CK3M](glossary.md#ck3m) before starting and, where they run under a [watchdog](glossary.md#watchdog), [kill](glossary.md#kill) its motors on a [trip](glossary.md#trip).
- **Unknown fields.** The travel, NN run, NN shadow, NN suite, session, session item, campaign segment, tune plan and tune `hardware`/`sim.screen` formats reject any field they do not know. The experiment, profile and campaign top-level formats ignore unknown fields.
- **Counts and setpoint units.** "Counts" are [encoder](glossary.md#encoder) [counts](glossary.md#count) or [DAC](glossary.md#dac) counts, as stated. Closed-loop drive trajectories are in *setpoint units*, which the rig's `[pid]` section converts to nanometres (`nm_per_setpoint`, see [rig.md](rig.md)).

## Which command reads which format

| Format | Read by |
|---|---|
| [Experiment config](#experiment-config) (recon, band, drive, noise) | [`recon`](cli.md#recon), [`preview`](cli.md#preview), [`analyse`](cli.md#analyse), [`plot`](cli.md#plot), [`drive`](cli.md#drive), [`trajectory`](cli.md#trajectory), [`noise`](cli.md#noise), [`inject`](cli.md#inject), [`reset`](cli.md#reset) (optional argument) |
| [Profile config](#profile-config) | [`profile`](cli.md#profile) |
| [Campaign config](#campaign-config) | [`campaign`](cli.md#campaign) |
| [Travel config](#travel-config) | [`travel`](cli.md#travel) |
| [NN run config](#nn-run-config) | [`nn run`](cli.md#nn-run), [`nn compare`](cli.md#nn-compare) |
| [NN shadow config](#nn-shadow-config) | [`nn shadow`](cli.md#nn-shadow) |
| [NN suite config](#nn-suite-config) | [`nn suite`](cli.md#nn-suite) |
| [Session config](#session-config) | [`session`](cli.md#session), [`sim replay`](cli.md#sim-replay) |
| [Tune plan](#tune-plan) | [`tune sim`](cli.md#tune-sim), [`tune check-sim`](cli.md#tune-check-sim), [`tune hw`](cli.md#tune-hw), [`tune mode-id`](cli.md#tune-mode-id), [`tune rescore`](cli.md#tune-rescore) (through the run's `plan.json`) |

---

## Experiment config

One format (`ExperimentConfig` in `src/janus_motus/config.py`) serves several purposes. A config only needs the sections for the run it is used for:

- a **recon** config carries `chirp` and `multisine` (an [open-loop](glossary.md#open-loop) [frequency response](glossary.md#frequency-response) measurement, see [capture.md](capture.md),
- a **band** config, used inside a profile or as a campaign reference band, carries `multisine` only,
- a **drive** config carries `trajectory` (a [closed-loop](glossary.md#closed-loop) run through the board's [PID](glossary.md#pid), see [closed-loop.md](closed-loop.md),
- a **noise** config needs only `name` and `rig`.

A command that needs a section the config lacks stops with an error naming the missing section.

### Top-level fields

| Field | Type | Default | Meaning |
|---|---|---|---|
| `name` | string | - | Experiment name. Runs go to `<out_dir>/<name>/<timestamp>/`. |
| `rig` | path | - | The rig file (TOML). |
| `out_dir` | path | `"runs"` | Where run directories are created. |
| `axes` | list of strings | all rig axes | Axes driven (recon, drive) or reported. |
| `chirp` | object | absent | Log sweep for a first look. See below. |
| `multisine` | object | absent | Periodic [multisine](glossary.md#multisine) [excitation](glossary.md#excitation). See below. |
| `trajectory` | object | absent | Closed-loop setpoint [trajectory](glossary.md#trajectory). See below. |
| `window` | `[start, end]`, seconds | settled middle 80% | The span of a drive run that [following error](glossary.md#following-error) statistics are computed over. `end` must be greater than `start`. |
| `ck3m` | path | absent | CK3M description. A closed-loop run with one kills the motors on a watchdog trip. |

The capture rate is not a config field. `recon`, `drive` and `noise` take `--capture-rate` to override the rig's `sample_rate_hz`.

### `chirp`

A logarithmic frequency sweep, used as a quick first look before the multisine.

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `f_start` | number | Hz | - | Start frequency. |
| `f_end` | number | Hz | - | End frequency. |
| `duration` | number | s | - | Sweep length. |
| `amplitude_fraction` | number | fraction | - | Peak command as a fraction of the axis's `safe_amplitude` (rig file). |

### `multisine`

A periodic sum of sine waves at chosen frequencies ("lines"). Each period is identical, so averaging over periods separates the response from noise.

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `f_start` | number | Hz | - | Lowest line. |
| `f_end` | number | Hz | - | Highest line. |
| `lines` | integer | count | 0 | Number of log-spaced lines. Give exactly one of `lines` and `lines_per_octave`. |
| `lines_per_octave` | number | lines/octave | 0 | Lines per octave on a grid shared by every band, so overlapping bands excite the same frequencies and can be stitched. |
| `period` | number | s | - | Length of one period. The frequency resolution is `1/period`, and every line sits on that grid. |
| `amplitude_fraction` | number | fraction | - | Peak command as a fraction of the envelope (the axis's `safe_amplitude`, or `envelope_counts`). |
| `periods` | integer | count | - | Periods recorded and averaged. |
| `settle_periods` | integer | count | 1 | Periods played first and discarded while the stage settles into a steady response. At least 1. |
| `pre_emphasis_db_oct` | number | dB/octave | 0.0 | Tilt of line amplitudes with frequency (positive gives higher lines more amplitude). |
| `pre_emphasis_pivot` | number | Hz | 1.0 | Frequency at which the tilt is 0 dB. |
| `envelope_counts` | number | DAC counts | 0.0 | A raised peak for this band in place of `safe_amplitude`. Only allowed when the rig sets `max_command_counts` and `raised_command_min_hz`, and only if every line is at or above `raised_command_min_hz` (see [rig.md](rig.md)). 0 means use `safe_amplitude`. |
| `phase_sets` | integer | count | 1 | Independent random-phase multisines with the same lines and amplitudes, each captured separately. The spread between them separates nonlinear distortion from noise (a best linear approximation). 1 keeps the deterministic phases. |
| `phase_seed` | integer | - | 0 | Seed for the random phases when `phase_sets` is above 1. |

### `trajectory`

A setpoint played by a PGEN while the board's PID closes the loop. `shape` selects one of two kinds. Values are in setpoint units. The trajectory is refused before anything is driven if its peak, converted to encoder counts, exceeds the axis's [safe travel](glossary.md#safe-travel) (`travel_limit()` from the rig file).

**`"shape": "trapezoid"`** (the default): a symmetric bipolar ramp, plateau, ramp, smoothed by a moving average so the corners do not excite the stage sharply.

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `shape` | string | | `"trapezoid"` | |
| `duration` | number | s | - | Total length of the shape. |
| `zero_pad` | number | s | - | Time held at zero at each end. |
| `slope` | number | s | - | Time on each ramp. `2 x (zero_pad + slope)` must fit inside `duration`. |
| `amplitude` | number | setpoint units | - | Plateau height. |
| `smoothing` | number | fraction | 0.0 | Moving-average window as a fraction of the whole profile, in `[0, 1)`. |
| `invert` | boolean | | `true` | Negate the profile (on the reference rig the stage travels negative for a positive setpoint). |
| `points` | integer | samples | `duration x` PGEN rate | Table length. Setting it stretches the shape over a different playback time (`points / rate` seconds). |

**`"shape": "moves"`**: point-to-point moves through waypoints, each with a velocity and acceleration limit (a trapezoidal velocity profile, or a triangle if a move is too short to reach full speed).

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `shape` | string | | - | `"moves"`. |
| `waypoints` | list of numbers | setpoint units | - | Positions visited in order. The first is the start. At least two. |
| `velocity` | number | units/s | - | Peak speed. |
| `acceleration` | number | units/s² | - | Acceleration and deceleration. |
| `dwell` | number | s | 0.0 | Hold at each waypoint between moves. |
| `zero_pad` | number | s | 0.0 | Hold at the start and at the end. |
| `invert` | boolean | | `false` | Negate the profile. |

### Examples

Recon (`examples/recon.json`):

```json
{
  "name": "recon",
  "rig": "rig.toml",
  "axes": ["x"],
  "chirp": {"f_start": 5.0, "f_end": 2500.0, "duration": 20.0, "amplitude_fraction": 0.1},
  "multisine": {
    "f_start": 5.0, "f_end": 2500.0, "lines": 150, "period": 1.0,
    "amplitude_fraction": 1.0, "periods": 40, "settle_periods": 2,
    "pre_emphasis_db_oct": 6.0, "pre_emphasis_pivot": 300.0
  }
}
```

Drive with moves (after `examples/trapezoid_a.json`):

```json
{
  "name": "trapezoid_a",
  "rig": "rig.toml",
  "ck3m": "ck3m.toml",
  "axes": ["x"],
  "window": [1.5, 32.6667],
  "trajectory": {
    "shape": "moves",
    "waypoints": [0.0, 500000.0, 0.0, -500000.0, 0.0],
    "velocity": 75000.0, "acceleration": 150000.0, "dwell": 0.5, "zero_pad": 2.0
  }
}
```

Noise (`examples/noise.json`):

```json
{"name": "noise", "rig": "rig.toml", "out_dir": "runs"}
```

The noise duration, closed-loop hold and label are command options (`--duration`, `--hold`, `--label`), see [cli.md](cli.md#noise).

---

## Profile config

Read by [`profile`](cli.md#profile) (`ProfileConfig` in `src/janus_motus/profile.py`). A profile drives every listed axis through every band's multisine in turn, one capture per band per axis, and stitches the bands into one frequency response per driven axis. See [capture.md](capture.md).

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `name` | string | | - | Profile name. |
| `bands` | list of paths | | - | Band configs ([experiment configs](#experiment-config) with a `multisine`). At least one, names unique, all on the same rig. Each band's own `axes` and any `chirp` are ignored. |
| `axes` | list of strings | | the first band's `axes` | Axes driven. |
| `out_dir` | path | | `"runs"` | |
| `capture_rate_hz` | number | Hz | 0 (the rig's `sample_rate_hz`) | Capture rate for every band. |
| `ck3m` | path | | absent | CK3M checked read-only before the run. |
| `level` | number | factor | 1.0 | Multiplies every band's `amplitude_fraction`. The product must not exceed 1. The `--level` option overrides it. |

The profile has no `rig` field: the rig comes from the bands.

```json
{
  "name": "profile",
  "axes": ["x"],
  "bands": ["band_low.json", "band_mid.json", "band_high.json"],
  "capture_rate_hz": 40000,
  "ck3m": "ck3m.toml"
}
```

---

## Campaign config

Read by [`campaign`](cli.md#campaign) (`CampaignConfig` in `src/janus_motus/campaign.py`). A campaign records a large open-loop dataset for fitting a [plant](glossary.md#plant) model: segments run in order, each on every axis in turn (or on groups of axes), with the other axes' commands held at zero. See [capture.md](capture.md).

### Top-level fields

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `name` | string | | - | Campaign name. |
| `rig` | path | | - | Rig file. |
| `out_dir` | path | | `"runs"` | |
| `capture_rate_hz` | number | Hz | 0 (rig rate) | Capture rate. |
| `axes` | list of strings | | all rig axes | Axes driven. |
| `segments` | list of objects | | - | The segments, in run order. At least one, names unique. See below. |
| `reference_bands` | list of paths | | `[]` | Band configs played by `reference` segments. Each must have a `multisine` with `phase_sets` 1. Required if any segment is a `reference`. |
| `baseline` | path | | absent | A profile run directory. Each axis's stitched response is the comparison for every record, shapes `inverse_gain` multisines, and predicts the motion of `mimo`, `noise`, `moves` and `sweep` records before they are driven. Required by those. |
| `ck3m` | path | | absent | CK3M description. |
| `usable_fraction` | number | fraction | 0.875 | Fraction of each axis's measured end stops (`stops_um` in the rig) that predicted motion may use. |
| `stop_margin_um` | number | µm | 40.0 | Further margin taken off the stops (how far the other axes move them at the corners). |
| `travel_runs` | list of paths | | `[]` | Travel run directories to index alongside the records (`travel_index.csv`). |

The `--seed-offset` option shifts the seed of every multisine and signal segment to draw new realisations of the same design. Reference segments keep their seeds.

### Segment kinds

Each segment has a `name` and a `kind`. If `kind` is omitted the segment is a `multisine`.

**`multisine`**: dense random-phase multisines, one capture per record, at each level, offset and realisation.

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `f_start`, `f_end` | number | Hz | - | Band. Every DFT bin of one period between them is excited (or a random-odd subset, see `odd_group`). |
| `period` | number | s | 10.0 | Period length. |
| `periods` | integer | | 3 | Periods recorded. At least 2, so each record's noise can be measured. |
| `settle_periods` | integer | | 1 | Periods discarded first. At least 1. |
| `odd_group` | integer | | 0 | Above 1: random-odd bin selection in groups of this size (leaves some bins unexcited to reveal distortion). |
| `amplitude_fraction` | number | fraction | 0.5 | Peak as a fraction of the envelope. `amplitude_fraction x level` must be in (0, 1]. |
| `envelope_counts` | number | DAC counts | 0.0 | Raised envelope, as in the experiment `multisine`. |
| `levels` | list of numbers | factor | `[1.0]` | Amplitude levels, each a multiplier on `amplitude_fraction`. |
| `offsets` | list of numbers | DAC counts | `[0.0]` | Held command offsets (on the flexure stage a held command is a held position). |
| `offset_fractions` | list of numbers | fraction | `[]` | Instead of `offsets`: fractions in [-1, 1] of each axis's room on that side (its safe offset less the excitation peak). Do not give both. |
| `realisations` | integer | | 1 | Records per level and offset, each with new random phases. |
| `seed` | integer | | 0 | Base seed. Each record's seed is this plus its place in the segment. |
| `pre_emphasis_db_oct` | number | dB/octave | 0.0 | Amplitude tilt. |
| `pre_emphasis_pivot` | number | Hz | 300.0 | Pivot of the tilt. |
| `inverse_gain` | number | power | 0.0 | Above 0: line amplitudes follow one over the baseline's gain to this power (1 asks for an even response across the band). Needs `baseline`. |
| `max_boost_db` | number | dB | 30.0 | Cap on the spread of line amplitudes. |

**`reference`**: plays the campaign's `reference_bands` once on every axis, so drift of the plant over the session shows. Only `name` and `kind`.

**`closed_loop`**: drive runs through the board's PID.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `drives` | list of paths | - | [Drive configs](#experiment-config). At least one, all must exist. |

**Signal kinds** (`mimo`, `noise`, `moves`, `sweep`, `quiet`): records that are not single-axis multisines. All share one field set. Fields that do not apply to a kind are ignored.

| Field | Type | Units | Default | Used by | Meaning |
|---|---|---|---|---|---|
| `groups` | list of lists of strings | | every axis together for `mimo`, each axis alone otherwise | all | Axes driven at once in each record. |
| `records` | integer | | 1 | all | Records per group (and per level for `mimo`, `noise`). |
| `seed` | integer | | 0 | all | Base seed. |
| `seconds` | number | s | 30.0 | `noise`, `quiet` | Record length. |
| `levels` | list of numbers | factor | `[1.0]` | `mimo`, `noise` | Amplitude levels. |
| `amplitude_fraction` | number | fraction | 0.5 | all driven | Peak as a fraction of the envelope. |
| `f_start`, `f_end` | number | Hz | 5.0, 2000.0 | `mimo` | Band. Lines are dealt out so no two axes share one. |
| `period` | number | s | 10.0 | `mimo` | |
| `periods` | integer | | 3 | `mimo` | At least 2. |
| `settle_periods` | integer | | 1 | `mimo` | |
| `envelope_counts` | number | DAC counts | 0.0 | `mimo` | Raised envelope. |
| `bands` | list of `[f_lo, f_hi]` or `[f_lo, f_hi, dB/oct]` | Hz | `[[5, 2000, 0]]` | `noise`, `sweep` | Band-limited Gaussian noise bands, one per record in turn (`noise`), or the noise riding on a sweep. |
| `count` | integer | | 12 | `moves` | Moves per record. |
| `target_fraction` | number | fraction | 0.8 | `moves` | Targets are random within this fraction of the axis's safe offset. In (0, 1]. |
| `move_s` | `[min, max]` | s | `[0.005, 0.4]` | `moves` | Range of move durations. |
| `dwell_s` | `[min, max]` | s | `[0.15, 0.6]` | `moves` | Range of dwell times. |
| `profiles` | list of strings | | `["step", "scurve", "trapezoid"]` | `moves` | Move shapes drawn from. |
| `sweep_period_s` | number | s | 20.0 | `sweep` | Period of the slow sine. |
| `cycles` | integer | | 2 | `sweep` | Cycles of the slow sine. |
| `sweep_fraction` | number | fraction | 0.9 | `sweep` | Fraction of the safe offset range swept. In (0, 1]. |
| `ride_fraction` | number | fraction | 0.1 | `sweep` | Amplitude of the riding noise. |

`quiet` drives nothing (amplifiers on): it records the [noise floor](glossary.md#noise-floor). Every `moves`, `noise` or `sweep` record is predicted through the baseline before it is driven and scaled down if it would leave the allowed range (`usable_fraction`, `stop_margin_um`). The scale factor is recorded.

```json
{
  "name": "campaign",
  "rig": "rig.toml",
  "ck3m": "ck3m.toml",
  "capture_rate_hz": 40000,
  "baseline": "runs/profile/<timestamp>",
  "reference_bands": ["ref_low.json", "ref_high.json"],
  "segments": [
    {"name": "quiet_start", "kind": "quiet", "groups": [["x"]], "seconds": 30.0},
    {"name": "ref_start", "kind": "reference"},
    {"name": "low", "f_start": 5.0, "f_end": 2000.0, "levels": [0.5, 1.0], "seed": 1000},
    {"name": "closed_loop", "kind": "closed_loop", "drives": ["drive.json"]}
  ]
}
```

---

## Travel config

Read by [`travel`](cli.md#travel) (`TravelConfig` in `src/janus_motus/travel.py`). A travel run finds each axis's [end stops](glossary.md#end-stop) in both directions, then each corner with two axes driven together, by pushing out in slow ramps one level at a time and stopping at the first level where the stage stops following its spring. See [safety.md](safety.md) and [capture.md](capture.md).

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `name` | string | | - | |
| `rig` | path | | - | |
| `out_dir` | path | | `"runs"` | |
| `capture_rate_hz` | number | Hz | 0 (rig rate) | |
| `axes` | list of strings | | all rig axes | |
| `ck3m` | path | | absent | |
| `corners` | boolean | | `true` | Also search the corners. |
| `ends` | list of strings | | `[]` (all) | End searches to run, such as `"x+"`, `"x-"`. |
| `start_counts` | number | DAC counts | 300.0 | First level, well inside the travel. It also measures the spring constant. |
| `approach_um` | number | µm | 600.0 | Displacement the second level jumps to. |
| `approach_um_by_end` | object | µm | `{}` | Per end (`{"x+": 500}`), in place of `approach_um`. |
| `step_um` | number | µm | 40.0 | Step between later levels and corner steps: the most a search pushes past a stop. |
| `refine` | integer | | 2 | Halvings between the last free level and the first touching level. |
| `max_um` | number | µm | 1000.0 | Give up searching past this displacement. |
| `corner_start` | number | fraction | 0.6 | First corner level, as a fraction of the ends found. |
| `corner_max` | number | fraction | 1.2 | Furthest a corner search may go, as a fraction of the ends. |
| `ramp_s` | number | s | 1.5 | Ramp out time per level. |
| `hold_s` | number | s | 0.5 | Hold at the top. |
| `rest_s` | number | s | 0.5 | Rest after returning to zero. |
| `stall_ratio` | number | fraction | 0.5 | Contact if the stage gained less than this fraction of what its spring predicts. |
| `slope_ratio` | number | fraction | 0.5 | Contact if the slope at the top of the ramp fell below this fraction of the mid-ramp slope. |
| `usable_fraction` | number | fraction | 0.875 | Fraction of each measured end used for the suggested `safe_offset`. |

```json
{
  "name": "travel",
  "rig": "rig.toml",
  "ck3m": "ck3m.toml",
  "capture_rate_hz": 40000,
  "axes": ["x", "y", "z"],
  "step_um": 40,
  "max_um": 1000
}
```

---

## NN run config

Read by [`nn run`](cli.md#nn-run) and [`nn compare`](cli.md#nn-compare) (`NnRunConfig` in `src/janus_motus/nn_run.py`). Closes the [NN controller](glossary.md#nn-controller) on the stage under the watchdog. See [closed-loop.md](closed-loop.md) and [nn-controllers.md](nn-controllers.md).

The reference comes from exactly one of: `waypoints_um` (moves), `drive` (a drive config's own table), or neither (a hold at rest for `hold_s`). Positions are in µm from the stage's measured [rest](glossary.md#rest).

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `name` | string | | - | |
| `rig` | path | | - | |
| `controller` | string | | - | A controller directory under `nn/controllers/` in the repository. |
| `out_dir` | path | | `"runs"` | |
| `ck3m` | path | | absent | Motors are killed on a trip. |
| `block` | string | | `"NN1"` | The NN block instance on the board. |
| `rate_hz` | number | Hz | 10000.0 | NN tick rate. Must equal the drive config's PGEN rate when `drive` is given. |
| `waypoints_um` | object: axis to list of numbers | µm | `{}` | Per axis, positions visited in order. Each list must start and end at 0. Axes not named hold at rest. |
| `velocity_um_s` | number | µm/s | 50.0 | Move peak speed. |
| `acceleration_um_s2` | number | µm/s² | 500.0 | Move acceleration. |
| `dwell_s` | number | s | 0.5 | Hold between moves. |
| `hold_s` | number | s | 1.0 | Hold at rest before the first and after the last move (also the whole run when there are no moves). |
| `drive` | path | | absent | A [drive config](#experiment-config). Each of its axes plays its PGEN table, with no hold added, so its `window` means the same seconds. Not with `waypoints_um`. |
| `max_error_um` | number | µm | 5.0 | Watchdog: following error limit. |
| `max_output` | number | DAC counts | 200.0 | Watchdog: output limit. |
| `window_margin_um` | number | µm | 20.0 | Watchdog: position window beyond the reference span, each way. |
| `armed` | boolean | | `true` | When false the watchdog records limit crossings but does not act on them. |
| `reference_um` | array | µm | absent | Internal: an explicit reference built by `nn suite`. Not for hand-written configs. |

```json
{
  "name": "nn_moves_50",
  "rig": "rig.toml",
  "ck3m": "ck3m.toml",
  "controller": "<controller-name>",
  "waypoints_um": {"x": [0, 50, 0, -50, 0]},
  "velocity_um_s": 75.0,
  "acceleration_um_s2": 300.0,
  "max_error_um": 5.0,
  "max_output": 250,
  "window_margin_um": 20.0
}
```

---

## NN shadow config

Read by [`nn shadow`](cli.md#nn-shadow) (`NnShadowConfig` in `src/janus_motus/nn_shadow.py`). A [shadow run](glossary.md#shadow-run) runs the NN block on known inputs while the [amplifier](glossary.md#amplifier) outputs stay where they are, then replays the capture through the Python model and checks the outputs are [bit-exact](glossary.md#bit-exact). Nothing is driven. See [nn-controllers.md](nn-controllers.md).

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `name` | string | | - | |
| `rig` | path | | - | |
| `controller` | string | | - | Directory under `nn/controllers/`. |
| `out_dir` | path | | `"runs"` | |
| `block` | string | | `"NN1"` | NN block instance. |
| `rate_hz` | number | Hz | 10000.0 | NN tick rate. |
| `duration_s` | number | s | 2.0 | Length of the test tables. |
| `rest_counts` | list of integers, per axis | encoder counts | `[1500, -2500, 800]` | Test rest positions (exact mode). |
| `amplitude` | list of integers, per axis | encoder counts | `[400, 300, 200]` | Sine amplitude added to the rest. |
| `frequency_hz` | list of numbers, per axis | Hz | `[3.0, 5.0, 7.0]` | Sine frequency. |
| `step` | list of integers, per axis | encoder counts | `[150, -120, 90]` | Step added halfway through. |
| `mode` | string | | `"exact"` | `"exact"`: positions come from the tables, checked bit for bit. `"live"`: positions come from the real encoders and the reference from the tables around the measured rest. |
| `max_slips_per_1000` | number | per 1000 ticks | 5.0 | Live mode: the most input-read slips (an encoder updating between the capture's read and the NN's) that still passes. |

The tables end at rest. There is no `ck3m` field.

```json
{
  "name": "nn_shadow",
  "rig": "rig.toml",
  "controller": "<controller-name>",
  "duration_s": 2.0,
  "rest_counts": [1500, -2500, 800]
}
```

---

## NN suite config

Read by [`nn suite`](cli.md#nn-suite) (`NnSuiteConfig` in `src/janus_motus/nn_suite.py`). Plays workspace reference paths, drawn in advance into `nn/controllers/<controller>/references/<references>`, as one guarded closed-loop NN run each. Each case is played as drawn, then faded smoothly back to rest. Cases over the caps are listed as skipped. See [nn-controllers.md](nn-controllers.md).

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `name` | string | | - | |
| `rig` | path | | - | |
| `controller` | string | | - | Directory under `nn/controllers/`. |
| `out_dir` | path | | `"runs"` | |
| `ck3m` | path | | absent | |
| `references` | string | | `"suite_rest.npz"` | File name in the controller's `references/` directory. |
| `families` | list of strings | | `[]` (all) | Reference families to play. |
| `rows` | list of integers | | `[0, 1, 2, 3]` | Rows (cases) of each family to play. |
| `max_peak_um` | number or null | µm | null (no cap) | Skip cases whose peak displacement exceeds this. |
| `max_speed_um_s` | number or null | µm/s | null (no cap) | Skip cases whose peak speed exceeds this. |
| `max_error_um` | number | µm | 20.0 | Watchdog error limit per case. |
| `max_output` | number | DAC counts | 2100.0 | Watchdog output limit. |
| `window_margin_um` | number | µm | 50.0 | Window beyond each case's own span. |
| `rate_hz` | number | Hz | 10000.0 | |
| `block` | string | | `"NN1"` | |
| `stop_on_trip` | boolean | | `true` | Stop the suite at the first trip. |

```json
{
  "name": "nn_suite_gentle",
  "rig": "rig.toml",
  "ck3m": "ck3m.toml",
  "controller": "<controller-name>",
  "rows": [0, 1, 2, 3, 4, 5, 6, 7],
  "max_peak_um": 20.0,
  "max_speed_um_s": 1000.0,
  "max_error_um": 5.0
}
```

---

## Session config

Read by [`session`](cli.md#session) and [`sim replay`](cli.md#sim-replay) (`SessionConfig` in `src/janus_motus/session.py`), and named by a [tune plan](#tune-plan). A session runs several controllers on the same references, interleaved and repeated under the watchdog, with noise floors at the start and end, into one report. The order is: per repeat, per item, per case, every controller in turn, with the order reversed on alternate repeats so slow drift affects every controller alike. See [closed-loop.md](closed-loop.md).

### Top-level fields

| Field | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `name` | string | | - | |
| `rig` | path | | - | |
| `out_dir` | path | | `"runs"` | |
| `ck3m` | path | | absent | |
| `items` | list of objects | | - | The references. Names must be unique. See below. |
| `controllers` | list of strings | | `["nn", "servo"]` | Controllers run on each item: `"nn"` (the NN block), `"servo"` (SERVO_PID with the rig file's gains), or a name from `pid_gains`. |
| `nn_controller` | string | | `"v13t-stage46"` | NN controller directory under `nn/controllers/`. |
| `nn_block` | string | | `"NN1"` | |
| `repeats` | integer | | 5 | Repeats of every item. |
| `noise_floor_s` | number | s | 30.0 | Length of each noise floor (idle, and a hold under each controller), at the start and at the end. |
| `rate_hz` | number | Hz | 10000.0 | Reference sample rate. |
| `continue_on_trip` | boolean | | `true` | After a trip, re-arm the motors (all arm checks) and carry on. If arming is refused the session stops. |
| `pid_gains` | object: name to gains | | `{}` | Named SERVO_PID gain sets, each run as a controller of its own. A value is either an object of gain name to number (keys starting `_` are notes and ignored, and only gains that differ from the rig file need be given) or a path to a TOML file with a `[pid.gains]` table (such as the `gains.toml` that [tuning](tuning.md) writes). Names may not be `nn` or `servo`, and gain names must be gains the rig's `[pid]` section defines. |
| `pid_axis` | string | | the rig's own PID axis | The axis SERVO_PID closes (`"x"`, `"y"`, `"z"`). On another axis the PID is rewired for the session and the rig's idle wiring restored after. The rig's own gains are for its own axis, so with a different `pid_axis` the `servo` controller is refused: use named `pid_gains`. |

Any item run by a servo controller must move the servo axis alone (`axes` equal to `[pid_axis]`).

### Item fields (every kind)

| Field | Type | Default | Meaning |
|---|---|---|---|
| `name` | string | - | Unique item name. |
| `kind` | string | `"drive"` if `drive` is given | One of `drive`, `moves`, `hold`, `suite`, `shape`. |
| `axes` | list of strings | `["x"]` | Axes the item moves. Other axes are held at rest. A drive item's `axes` must equal its drive config's. |
| `controllers` | list of strings | the session's | Controllers for this item only. |
| `repeats` | integer | the session's | Repeats for this item only. |
| `guard` | object | per controller | Watchdog overrides: `max_error_um` (µm), `max_output` (DAC counts), `window_margin_um` (µm). Defaults for `nn`: 20, 2100, 30. For `servo` and named gain sets: 20, 4000, 30. |

### Item kinds

**`drive`**: `drive` (path to a [drive config](#experiment-config)). Its own PGEN table is played, including its window, lead and end hold.

**`hold`**: `hold_s` (number, s, default 0.0). The stage held at rest.

**`moves`**: `moves` (object). Waypoint moves as in the [NN run config](#nn-run-config). `waypoints_um` is required. `velocity_um_s`, `acceleration_um_s2`, `dwell_s` and `hold_s` take that format's defaults.

**`suite`**: `suite` (object). Workspace suite cases, with any of the [NN suite config](#nn-suite-config) fields that select cases (`references`, `families`, `rows`, `max_peak_um`, `max_speed_um_s`). The session's `nn_controller` provides the reference file.

**`shape`**: `shape` (object). A demonstration path in µm from rest (`src/janus_motus/shapes.py`). Only the shape itself is scored, not the lead-in and lead-out. The object's `shape` field selects the geometry:

| `shape` | Fields (default) | Description |
|---|---|---|
| `spiral` | `plane` (`"xy"`), `winds` (10), `out_and_in` (`true`), `radius_um` (required unless `span` is `"stage"`), `span` (`"stage"`: size from the rig's `stops_um`), `edge_fraction` (0.2, trimmed from each end when `span` is `"stage"`) | Planar spiral out from the centre and back in. |
| `cone` | `base_radius_um` (required), `height_um` (required), `top_radius_um` (0: to the apex), `winds` (20), `tilt_deg` (30, or 0 with `plane`), `azimuth_deg` (0), `plane` (absent) | Helix on a cone, base centred on rest. With `plane` (such as `"xz"`) the circles lie in that plane, untilted. |
| `line` | `direction` (required, `"+x"` to `"-z"`), `length_um` (required) | Straight pass centred on rest. |
| `drift` | `direction` (required, like `"+x-z"`), `plane` (`"xz"`), `length_um` (1200), `winds` (10), `wave` (0.6, in (0, 1)) | Circles drifting along the plane's diagonal. |
| `arcs` | `direction` (required, like `"+x-z"`), `plane` (`"xz"`), `speed_um_s` (required), `arcs` (10), `first_radius_um` (50), `last_radius_um` (250), `max_accel_m_s2` (1.0), `smooth_ms` (10), `lead_speed_um_s` (500), `hop_hold_s` (0.1) | Quarter arcs of growing radius, each at constant speed and scored, joined by unscored hops. Always constant timing. |
| `inject` | `axis` (required), `inject_axis` (required), `speed_um_s` (0: hold at rest), `duration_s` (15), `length_um` (1200), `settle_s` (0.03), `period_s` (0.1, a whole number of ticks), `f_lo_hz` (40), `f_hi_hz` (400), `odd_only` (false), `inject_rms_nm` (200), `seed` (1), `max_accel_m_s2` (1.0), `smooth_ms` (10), `lead_speed_um_s` (500) | Constant-speed passes back and forth along `axis` (or a hold), with a random-phase multisine added to `inject_axis`'s reference throughout. Used for closed-loop [system identification](glossary.md#system-identification) (see [analysis.md](analysis.md)). Sets every axis's reference itself. |

Timing for `spiral`, `cone`, `line` and `drift` (field `timing`):

| `timing` | Fields (default) | Behaviour |
|---|---|---|
| `"min_jerk"` (default) | `peak_speed_um_s` (1000) | Progress along the path follows a minimum-jerk profile, starting and ending with zero velocity and acceleration. Duration is set so the peak speed is `peak_speed_um_s`. |
| `"constant"` | `speed_um_s` (required), `max_accel_m_s2` (0.2), `smooth_ms` (10) | Constant speed along the path, slowed where a turn is too tight for `max_accel_m_s2`, ramped from and to rest, then smoothed. |

All shapes also take `lead_speed_um_s` (500): the peak speed of the minimum-jerk lead-in from rest and lead-out back to rest.

### Example

```json
{
  "name": "session_ab",
  "rig": "rig.toml",
  "ck3m": "ck3m.toml",
  "controllers": ["servo", "trial"],
  "pid_gains": {
    "trial": {"_from": "a note", "KP_I": 0.0166, "KV_I": 0.669}
  },
  "repeats": 3,
  "noise_floor_s": 10,
  "items": [
    {"name": "drive", "drive": "drive.json"},
    {"name": "hold", "kind": "hold", "hold_s": 5.0},
    {
      "name": "moves_50", "kind": "moves",
      "moves": {"waypoints_um": {"x": [0, 50, 0, -50, 0]}, "velocity_um_s": 75.0}
    },
    {
      "name": "line_+x", "kind": "shape",
      "shape": {"shape": "line", "direction": "+x", "length_um": 600,
                "timing": "constant", "speed_um_s": 1500, "max_accel_m_s2": 1.0},
      "guard": {"max_error_um": 20.0}
    }
  ]
}
```

---

## Tune plan

Read by the `tune` commands (`TuneConfig` in `src/janus_motus/tune/objective.py`). A tune plan names a session whose items are the references the SERVO_PID gains are scored on, and settings for the simulated and hardware search. What each setting means, and the whole workflow, is in [tuning.md](tuning.md). This section lists the fields.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `name` | string | - | `tune sim` writes to `<session out_dir>/<name>/<timestamp>/`, `tune hw` to `<session out_dir>/<name>_hw/<timestamp>/`. |
| `session` | path | - | A [session config](#session-config). Its `pid_axis` (or the rig's PID axis) is the axis tuned. |
| `references` | object | - | `{"tracking": [item names], "tripping": [item names]}`. Every name must be an item of the session. |
| `objective` | string or object | `"blend"` | A preset name (`"tracking"`, `"tripping"`, `"blend"`) or an object `{"preset": ..., "weights": {"tracking": w, "tripping": w, "sensitivity": w}, "ceiling_db": 6.0, "floor_nm": 5.0}`. Preset `"custom"` starts all weights at 0. The `--objective` option of `tune sim` overrides it. |
| `plant` | path | `"../nn/plants/modal-20261210/model.npz"` | The stage model used in simulation. |
| `rest_counts` | integer | 0 | Encoder reading (counts) of the tuned axis at rest, the start point of each simulation. |
| `space` | object | `{}` | Search space: `decades` (number, default 1.0), `range` (`"rig"` default, or `"device"`), `gains` (per gain: `"fixed"`, or `{"lo": number, "hi": number, "log": boolean}`). Tunable gains: `KP_I`, `KV_I`, `KI_I`, `KD_I`, `KVFF_I`, `KAFF_I`, `KPFF1_I`, `KPFF0_I`. |
| `agnostic` | boolean | `false` | Search without reference to the rig's gains (space defaults to `range: "device"`, scoring against `reference_nm`, screening on by default). |
| `reference_nm` | number | 100.0 | Fixed reference value (nm) for tracking metrics in an agnostic plan. |
| `sim` | object | `{}` | `seeds` (4), `budget` (100), `n_init` (12), `screen` (`true`/`false`, or an object of `points` (16384), `stiff_hz` ([1, 5, 20]), `bases` (16), `tries` (96), `levels` (8), `pool` (512), `seed` (7)). `screen` defaults to on for agnostic plans and off otherwise. |
| `hardware` | object | `{}` | `budget` (100), `envelope` (1.5), `max_trips` (10), `incumbent_repeats` (2), `baseline_repeats` (3), `n_init` (4), `warm_radius` (0.1), `length` (0.2), `length_max` (0.4). Unknown keys are rejected. |
| `perturbations` | list of objects | built-in set | Model perturbations the stability check also tries: each `{"gain": factor (1.0), "delay_us": extra delay (0)}`. The built-in set is gain 0.8, gain 1.25, 20 µs extra delay, and residue changes on measured modes. |
| `plant_modes` | list of objects | `[]` | Measured [modes](glossary.md#mode) replacing the model's: each `{"near_hz": the model mode to replace (required, within 2%), "hz": measured frequency, "zeta": measured [damping](glossary.md#damping) ratio, "residues": {"out,in": [re, im]}}`. Other keys (such as `source`) are ignored. `tune mode-id` produces these. |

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
