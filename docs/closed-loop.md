# Closed-loop runs

This page covers running [controllers](glossary.md#controller) on the [stage](glossary.md#stage): how a [reference](glossary.md#reference) is built, how a controller is wired in on the [PandA](glossary.md#panda), what each command writes, and how to compare controllers with a [session](glossary.md#session).

In a [closed loop](glossary.md#closed-loop) the controller reads the stage's position from its [encoder](glossary.md#encoder) every tick, compares it with the reference, and sets the [command](glossary.md#command) sent to the [amplifier](glossary.md#amplifier) so as to shrink the difference. That difference (reference minus position) is the [following error](glossary.md#following-error), and it is the quantity every command on this page measures.

Every command here moves the stage except `trajectory` (preview only) and `nn shadow` (the controller computes, but its outputs are never connected to an amplifier). Read [safety.md](safety.md) before running any of them. For the full option tables see [cli.md](cli.md).

## Commands at a glance

| Command | Controller | Watchdog | Purpose |
|---|---|---|---|
| [`trajectory`](cli.md#trajectory) | none | no hardware | Render a drive config's [trajectory](glossary.md#trajectory) for review |
| [`drive`](cli.md#drive) | the rig's [PID](glossary.md#pid) loop (or the [LQR](glossary.md#lqr) with `--lqr`) | only with `--lqr` | Play a trajectory closed-loop, report the following error |
| [`reset`](cli.md#reset) | none | n/a | Put the board back in its idle wiring |
| [`inject`](cli.md#inject) | the downstream controller | no | Fault-finding: add a position offset to what the encoder output reports |
| [`nn shadow`](cli.md#nn-shadow) | the [NN controller](glossary.md#nn-controller), outputs unconnected | n/a | Check the NN block on the board is [bit-exact](glossary.md#bit-exact) against the Python model |
| [`nn run`](cli.md#nn-run) | the NN controller | yes | One guarded run of the NN on a reference |
| [`nn suite`](cli.md#nn-suite) | the NN controller | yes | The evaluation suite's workspace paths, one guarded run each |
| [`session`](cli.md#session) | NN and SERVO_PID (several gain sets) | yes | The comparison tool: many references, many controllers, interleaved and repeated |

Two ways of running a controller exist in the code:

- **`drive`** plays a trajectory through the rig's PID block in its idle wiring (the PID's output already drives the amplifier). It has no software watchdog unless `--lqr` is given.
- **Guarded runs** (`nn run`, `nn suite`, `session`, and `tune hw` described in [tuning.md](tuning.md)) all go through one routine that measures the [rest](glossary.md#rest) position, builds the reference around it, switches the controller in under the [watchdog](glossary.md#watchdog), and hands back afterwards. The same routine serves the NN and SERVO_PID. It is described under [The guarded run](#the-guarded-run).

## Units

Two unit systems appear in configs:

- **Setpoint units** (drive configs). The PID block compares its [setpoint](glossary.md#setpoint) with the encoder in its own units, set by the rig's `setpoint_pm` (picometres per setpoint unit). With `setpoint_pm = 1000`, one setpoint unit is 1 nm, so a trapezoid `amplitude` of `500000` is 500 µm. The encoder [count](glossary.md#count) is a separate unit (`pm_per_count`, 256 pm by default), and janus converts between the two with `setpoint_pm / pm_per_count` encoder counts per setpoint unit.
- **Micrometres from rest** (NN run configs, session items, shapes). The reference is a displacement from the stage's measured rest position. The guarded run adds the rest and converts to whatever unit the controller's reference input takes (encoder counts for the NN, setpoint units for SERVO_PID).

## How a reference is built

### Drive trajectories

A drive config is an experiment config (see [configs.md](configs.md)) with a `trajectory` section and, optionally, a `window`. Two trajectory shapes exist, chosen by `shape`.

**Trapezoid** (`"shape": "trapezoid"`, the default): a symmetric ramp, plateau and ramp back, smoothed by a moving average so the corners do not kick the stage.

| Field | Default | Meaning |
|---|---|---|
| `duration` | required | Length of the shape in seconds |
| `zero_pad` | required | Seconds held at zero at each end |
| `slope` | required | Seconds spent on each ramp |
| `amplitude` | required | Plateau height in setpoint units |
| `smoothing` | `0.0` | Moving-average window as a fraction of the profile, in [0, 1) |
| `invert` | `true` | Negate the trajectory (on the original rig the stage travels negative for a positive setpoint) |
| `points` | duration x loop rate | Table length. Set it to stretch the shape over a different playback time: `examples/drive.json` plays a 10 s shape over 140,000 points, which at 10 kHz takes 14 s |

Both pads and both ramps must fit inside `duration`, and `slope` must be positive.

**Moves** (`"shape": "moves"`): point-to-point moves through waypoints, each accelerating at a fixed rate to a peak velocity, cruising, decelerating (a triangle if the move is too short to reach the velocity), then dwelling. The acceleration is therefore a series of rectangular pulses. `examples/trapezoid_a.json` is this kind.

| Field | Default | Meaning |
|---|---|---|
| `waypoints` | required | Positions visited in order (setpoint units), at least two. The first is the start |
| `velocity` | required | Peak speed, setpoint units per second |
| `acceleration` | required | Setpoint units per second squared |
| `dwell` | `0.0` | Seconds held at each waypoint between moves |
| `zero_pad` | `0.0` | Seconds held at the start and the end |
| `invert` | `false` | Negate the trajectory |

The trajectory is sampled at the rate PGEN plays it (the PID's loop rate, `pid.rate_hz`), rounded to whole setpoint units and loaded as a [PGEN](glossary.md#pgen) table (PGEN is the PandA block that plays a table of values, one row per trigger).

Before anything is written, the peak is converted to encoder counts and checked against the axis's `safe_travel`. A trajectory that would exceed it is refused (see [safety.md](safety.md#limits-in-the-rig-file)).

`window` is a pair `[start, end]` in seconds into the run. The drive report summarises the following error inside it. Without it the settled middle 80% of the capture is used.

### Previewing a trajectory

```
uv run janus-motus trajectory examples/drive.json
```

Builds every axis's trajectory without connecting to anything, and writes a new run directory under `<out_dir>/<name>/` holding `manifest.json` (rig, PID wiring and gains, and per axis the table length, duration, peak in setpoint units, nm and encoder counts, and peak velocity), `<axis>_trajectory_preview.svg` and `<axis>_trajectory.npy` (the setpoint array). It refuses, before creating the directory, any trajectory past `safe_travel`.

### NN run references

An `nn run` config describes its reference in one of three ways (they are exclusive):

- **`waypoints_um`**: per axis, a list of positions in µm from rest, which must start and end at `0`. Each axis's moves use the same `velocity_um_s` (default 50), `acceleration_um_s2` (default 500) and `dwell_s` (default 0.5) as the moves profile above. Axes not named hold at rest. The reference is a `hold_s` hold at rest (default 1.0 s), the moves (shorter axes held at 0 after they finish), and another `hold_s` hold.
- **`drive`**: the path of a drive config. Each of the drive config's axes plays that config's own PGEN table, converted to µm, with no hold added (so its `window` means the same seconds). The drive table's rate must equal the NN's `rate_hz`.
- **`reference_um`**: the reference itself, `[N, axes]` µm from rest, one row per tick. `nn suite` uses this internally.

### Session item kinds

A session item is a set of references. Its `kind` selects how they are built. Each reference becomes a "case" (most kinds have exactly one case, a suite item has one per suite path).

| Kind | Reference | Scored samples |
|---|---|---|
| `hold` | The stage held at rest for `hold_s` seconds | All of it |
| `moves` | Waypoint moves, as for `nn run`. The `moves` object holds `waypoints_um` and any of `velocity_um_s`, `acceleration_um_s2`, `dwell_s`, `hold_s` | All of it |
| `drive` | A drive config's own PGEN table (`"drive": "drive.json"`). `kind` defaults to `drive` when `drive` is given. The drive config's axes must equal the item's `axes` | All of it, plus the drive report's window statistics |
| `suite` | The evaluation suite's workspace paths (see [nn suite](#nn-suite)). The `suite` object takes the `nn suite` config fields (`rows`, `families`, `max_peak_um`, ...). Paths with no motion on the item's axes are skipped | The path, not the holds or the fade back to rest |
| `shape` | A demonstration path from the `shape` object (below) | The shape itself, not the lead-in and lead-out |

Each item names the `axes` it moves (default `["x"]`). Motion on the other axes is removed, so they hold at rest. Every reference is expressed for all three axes, so the NN (which always closes all three) holds the unmoved ones.

### Shapes

A `shape` item's `shape` object selects a path with `"shape"`. Spirals, cones, lines and drifts share the timing options below. Arcs and inject shapes always run at constant speed.

| `shape` | Fields (defaults) | Path |
|---|---|---|
| `spiral` | `plane` (`"xy"`), `winds` (10), `out_and_in` (true), either `radius_um` or `"span": "stage"` with `edge_fraction` (0.2) | A planar spiral from its centre, `winds` turns out and (with `out_and_in`) as many back in. The radius follows a smooth envelope so it grows from zero and shrinks back. With `"span": "stage"` it fills the middle of each axis's measured travel (`stops_um`), `edge_fraction` trimmed from each end, an ellipse centred mid-travel |
| `cone` | `base_radius_um`, `height_um` (required), `winds` (20), `top_radius_um` (0), `tilt_deg` (30, or 0 with `plane`), `azimuth_deg` (0), `plane` | A helix on a cone, from the base rim up to the apex (or to a top rim, a frustum, when `top_radius_um` is set: no constant speed can be held around a point). The cone's axis is tilted from z by `tilt_deg` towards `azimuth_deg` so every axis moves. With `plane` (for example `"xz"`) the circles lie in that plane and the height runs along the third axis, untilted |
| disk | a `cone` with `plane` and `"height_um": 0` | Flat circles in the plane |
| `line` | `direction` (`"+x"` to `"-z"`), `length_um` (required) | A straight pass centred on the rest. With constant timing, a constant-speed pass in one direction |
| `drift` | `plane` (`"xz"`), `direction` (like `"+x-z"`), `length_um` (1200), `winds` (10), `wave` (0.6, strictly between 0 and 1) | Circles drifting along the plane's diagonal. The circle radius is sized from `wave` so the velocity never leaves the drift's quadrant: the loops become waves |
| `arcs` | `plane` (`"xz"`), `direction` (like `"+x-z"`), `speed_um_s` (required), `arcs` (10), `first_radius_um` (50), `last_radius_um` (250), `max_accel_m_s2` (1.0), `smooth_ms` (10), `lead_speed_um_s` (500), `hop_hold_s` (0.1) | Quarter arcs of growing radius about the rest, each run at constant speed in `direction` and scored. Between arcs, an unscored hold and a smooth hop to the next arc's start |
| `inject` | see [Injection items](#injection-items) | Constant-speed passes (or a hold) with a [multisine](glossary.md#multisine) added to one axis's reference |

**Timing** (`timing`, for spiral, cone, line and drift):

- `"min_jerk"` (default): progress along the path follows a minimum-jerk profile, so the shape starts and ends with no step in velocity or acceleration. The duration is chosen so the peak speed along the path is `peak_speed_um_s` (default 1000). The speed varies along the path.
- `"constant"`: the path runs at `speed_um_s` (required). Where a turn is too tight to take at that speed within `max_accel_m_s2` (default 0.2 m/s² here), the speed drops there. It ramps up from rest and down to rest within the same acceleration, and the result is smoothed over `smooth_ms` (default 10) so the acceleration has no steps. The fraction of the shape run at the set speed is reported.

Where the shape does not start or end at rest, a minimum-jerk move at peak `lead_speed_um_s` (default 500) joins it to the rest, with 0.2 s held either side. Only the shape itself is scored.

### Injection items

A `shape` item with `"shape": "inject"` measures the closed loop's response to a known signal. It runs constant-speed passes back and forth along `axis` (or holds at rest when `speed_um_s` is 0), and adds a periodic random-phase multisine to `inject_axis`'s reference throughout.

| Field | Default | Meaning |
|---|---|---|
| `axis` | required | Axis the passes run along |
| `inject_axis` | required | Axis whose reference carries the multisine |
| `speed_um_s` | 0 | Pass speed. 0 holds at rest for `duration_s` |
| `length_um` | 1200 | Length of each pass, centred on the rest |
| `duration_s` | 15 | Seconds of passes (always ending on a return pass, so both directions are balanced) |
| `settle_s` | 0.03 | Seconds after reaching speed before a scored window starts |
| `period_s` | 0.1 | Multisine period. Must be a whole number of ticks |
| `f_lo_hz`, `f_hi_hz` | 40, 400 | Band of the multisine lines (whole multiples of 1/period) |
| `odd_only` | false | Odd multiples only (a 0.2 s period then puts lines at 45, 55, 65 Hz and so on, clear of mains harmonics) |
| `inject_rms_nm` | 200 | RMS of the multisine |
| `seed` | 1 | Phase seed |
| `max_accel_m_s2`, `smooth_ms`, `lead_speed_um_s` | 1.0, 10, 500 | As for constant timing |

An inject shape sets every axis's reference itself (the multisine can be on an axis the item does not move), so its `axes` usually lists all three. The scored windows are the stretches at speed, tagged `+` or `-` by direction (or `rest`). The multisine, its lines, phases and windows are written into each run's `result.json` (`inject`) together with the capture's column names (`columns`) for the analysis described in [analysis.md](analysis.md).

## How the controller is wired in

### `drive`: the rig's PID loop

```
uv run janus-motus drive examples/drive.json
uv run janus-motus drive examples/drive.json --arm
uv run janus-motus drive examples/drive.json --loop servo_pid --capture-rate 20000
```

`drive` relies on the board's idle wiring, in which the PID's output already carries the driven axis's amplifier command and every other axis's command is `ZERO`. The rig file's `[pid]` section names the PID block, its setpoint source (normally `PGEN1.OUT`), its feedback encoder, its tick source and its [gains](glossary.md#gain). `--loop <name>` drives with another PID section of the rig file instead (any top-level table with a PID `kind`, for example `servo_pid`). See [rig.md](rig.md).

The order of a drive run:

1. Every axis's trajectory is built (and checked against `safe_travel`) before any directory is created.
2. With a CK3M named in the config (`"ck3m"`), the [CK3M](glossary.md#ck3m) is checked: its [servo rate](glossary.md#servo-rate) must be at least the rig's open-loop command rate (`open_loop_rate_hz`, or the loop rate when that is unset), and each driven axis's [motor](glossary.md#motor-ck3m) must be running with `Servo.Kp` 1 (the [pass-through](glossary.md#pass-through)). `--arm` first [arms](glossary.md#arm) the driven axes' motors, after every arm check. Without `--arm` a killed motor stops the run here.
3. A run directory is created and the preview files written into it (as `trajectory` does).
4. Per axis: the PGEN is stopped and the PID held in reset (`INIT` high) while the table is loaded and the gains written (and read back for the record). The [CLOCK](glossary.md#clock) block that steps PGEN runs at the loop rate (as a one-cycle pulse when the loop is ticked from it). A second clock triggers [PCAP](glossary.md#pcap) at the rig's `sample_rate_hz`, or at `--capture-rate`. The encoders' capture `SCALE` is set so positions are recorded in setpoint units.
5. Once PCAP is armed, PGEN is enabled and the PID released together. The capture is framed by PGEN's `ACTIVE` output, so it covers exactly the table.
6. Afterwards PGEN is stopped, the PID put back in reset, the capture scales restored and PCAP disarmed. Each of these steps runs even if an earlier one failed.

The PID's setpoint is absolute, so the PID pulls the stage from wherever it sits onto the trajectory as the run starts.

**Ctrl-C** once stops the run early but keeps the data: PCAP is disarmed, which ends the capture normally, and the report is still written, marked as stopped by the operator with the statistics taken over the whole capture. A second Ctrl-C abandons the run (the board is still put back, but the data and report may be lost).

**`--dry-run`** builds the trajectories and writes the preview into a new run directory, and does not touch the PandA or the CK3M.

A drive run with the PID has no software watchdog. What bounds it is the trajectory check against `safe_travel` and the hardware behind it (see [safety.md](safety.md#runs-without-a-software-watchdog)).

### `drive --lqr` and `--shadow-lqr`

The rig's `[lqr]` section describes an LQR block (an earlier state-feedback controller) with its own PGEN and hold counters.

- `--shadow-lqr` runs the LQR on the same inputs as the PID, with its outputs captured but never routed to an amplifier. Its reference is the PID's trajectory converted to encoder counts, played by the LQR's PGEN on the same clock edges. Every field it touches is read first and put back afterwards. The report adds whether the LQR's gains streamed (its `GEN` counter is polled through the run) and how its output compares with the PID's.
- `--lqr` drives with the LQR instead of the PID, on one axis only (the PID's feedback axis). The PID stays in reset. The other LQR setpoints are held at zero. The axis's encoder output (`encoder_out` in the rig file) is switched to the LQR's output in reset (refused if that would step what the amplifier receives), then the LQR is released. A watchdog then watches following error, output and position (see [safety.md](safety.md#the-watchdog-during-a-run)). A trip kills the CK3M's motors (when the config names a CK3M) and hands the output back to its previous source. Ctrl-C only hands back.
- `--no-watchdog` (with `--lqr` only) leaves the watchdog recording but never handing back. Nothing then stops a runaway except the operator.

`--lqr` and `--shadow-lqr` are exclusive.

### The guarded run

`nn run`, `nn suite`, `session` and `tune hw` run every reference through the same sequence, whichever controller drives. A controller is described to it as a "loop": its block, the axes it drives, the unit of its reference, how it is wired, held, released and reset, which outputs and status fields the watchdog reads, and which command outputs must be switched to it.

| | NN | SERVO_PID |
|---|---|---|
| Axes | All three (`NN1.OUT0..2`) | The one axis its feedback encoder belongs to |
| Reference unit | Encoder counts (rest plus motion) | Setpoint units, absolute (rest converted to setpoint units, plus motion) |
| Held | `INIT` high, `ENABLE` low | `INIT` high |
| Wired | `POSn` from each encoder, `REFn` from each PGEN, `HELDn` at `ZERO`, `RESTn` the measured rest, `TICK` from the clock | Gains loaded (the rig's setpoint source must be the first PGEN and its tick source the clock, or the run is refused) |
| Tracking before release | Out of reset but disabled: it tracks and outputs `HELD` (0) | Held at 0 by `INIT` |
| Command outputs | Each axis's amplifier command output switched to the NN | Already carries the PID's output in the idle wiring (checked, refused otherwise: run `reset`) |
| Released by | `ENABLE` high | `INIT` low |
| Reset after | `ENABLE` low, `INIT` high | `INIT` high |
| Status watched | `NN1.STATUS` must read 0 or 1 (bit 1 loader error and bit 2 tick overrun must be clear) | `SERVO_PID1.OVERRUN` must read 0 |

The sequence:

1. **Checks**. The motion is checked against each axis's allowed window (`stops_um` scaled by `usable_fraction`, less `stop_margin_um`, see [safety.md](safety.md#limits-in-the-rig-file)). The current source of every command output to be switched is saved, and the run is refused if one already reads from the controller's own block (hand-back would then restore the controller).
2. **Hold and clock**. The controller is held. The PGENs (the rig's `pgen_block` and its `extra_pgens`, one per axis) are stopped and triggered from the rig's `clock_block`, which runs at the session's `rate_hz` as a one-cycle pulse per period.
3. **Rest**. Each encoder is read 20 times, 5 ms apart, and the means rounded: the stage's rest. The reference tables are built around it (rest plus motion, in the loop's unit). Each PGEN is primed with a one-row table holding its first value, so the reference starts exactly where the stage is.
4. **Wire**. The controller's inputs, rest and gains are set. The tables are loaded, each played once. The extra PGENs are enabled by the first PGEN's `ACTIVE`, so all axes advance on the same clock edges. PCAP captures each encoder, each PGEN output, the controller's outputs and the timestamp, once per clock tick, framed by the first PGEN's `ACTIVE`. The controller is then put in tracking (the NN leaves reset but stays disabled).
5. **Hand over and release**. Each command output is switched to the controller, refused if the controller's present output differs from what the output carries now by more than 2000 counts. The watchdog starts. The controller is released.
6. **Settle**. The controller holds the stage at rest for 0.3 s. The second half of that hold is where the "still" error is measured (see [The still-stage check](#the-still-stage-check)).
7. **Play**. The first PGEN is enabled and the tables play, with the capture running. Then 0.2 s of hold.
8. **Hand back**. The watchdog stops. Every command output goes back to its saved source (back to back), then the controller's reset puts are written, the PGENs stopped, their capture turned off, every field the run touched put back as it was found, the clock stopped and PCAP disarmed. Each step runs even if an earlier one failed.

A [trip](glossary.md#trip) kills the CK3M's motors and hands back (see [safety.md](safety.md#what-happens-on-a-trip)). A failure while the controller is engaged kills the motors too. Ctrl-C hands back.

The per-axis statistics, computed from the capture: following error RMS, the |error| [percentiles](glossary.md#percentile) p50, p95 and p99, the worst |error| (all in nm), and the output's range. The error is the reference (converted to counts) minus the encoder, multiplied by the encoder's nm per count. Capture sample `s` holds the reference row the controller ticked on at `s`, which is table row `s - 1`, and the scoring accounts for that.

### `reset`

```
uv run janus-motus reset examples/rig.toml
uv run janus-motus reset examples/drive.json --dry-run
```

Puts the board back as janus leaves it between runs, for a run that did not finish putting it back. In order: the PID axis's amplifier command output back on the PID's output, every other axis's command output at `ZERO`, the PID, every other PID loop and the LQR in reset, the PGENs stopped, the LQR's inputs, its PGEN and hold counters idle, every encoder's capture `SCALE` at 1, and PCAP disarmed. It lists each field it changed (`field: was -> set now`). `--dry-run` only lists what is not idle. The argument is the rig TOML or any experiment config (for its rig).

### `inject`

```
uv run janus-motus inject examples/drive.json --amplitude 2000 --dry-run
uv run janus-motus inject examples/drive.json --amplitude 2000 --axis x
```

A fault-finding test for a rig where the encoder output reports position to a downstream controller that closes its own loop on it. It tells a fault in the control stage from one downstream of it. The PID is held in reset, and the axis's encoder output (`encoder_out`) is switched to a CALC block computing `encoder + injection`, where the injection is a slow ramp from zero to `--amplitude` counts (over `--ramp` seconds, default 3), held for `--dwell` seconds (default 1) at each end and ramped back. If the stage follows, everything below the encoder output works.

The CK3M pass-through project janus deploys (see [ck3m.md](ck3m.md)) does not close a loop: it sends what the encoder output reports straight to the amplifier. On that setup `inject` would feed the stage's own position back as its command, so do not use it there. It applies only when the downstream controller runs a position loop of its own.

The real encoder stays in the loop, so the stage moves by the injection and stops. If it instead walks away, `--encoder-sign` (the sign of the encoder term in CALC, default +1) is wrong for the rig: stop it. The table is biased by the encoder reading taken just before the switch so the reported position is continuous at the switch, and the switch is refused if it would still step the report by more than 2000 counts. The original source of the encoder output is put back afterwards whatever happens.

`--dry-run` prints the profile (points, duration, peak, largest step, the table's first and last rows) and does not connect. A real run writes `<axis>_injection.h5`, `<axis>_injection.svg` and `report.md` (the response slope: -1 is full tracking, 0 none, and the encoder link's health) into a new run directory. The amplitude must not exceed the axis's `safe_travel`.

## `nn shadow`

```
uv run janus-motus nn shadow examples/nn_shadow.json
uv run janus-motus nn shadow examples/nn_shadow_live.json
```

Runs the NN block on the board with every amplifier output left alone, and checks its outputs against the Python model of the block (`nn_model`). This is the check to run after loading a new [image](glossary.md#image) or a new controller, before closing the NN on the stage. It is refused if any amplifier command output reads from the NN.

- **`"mode": "exact"`** (default): the NN's position inputs come from PGEN1-3 playing known tables (rest plus a sine plus a step halfway, ending at rest), its reference inputs at `ZERO`, `REST` set to `rest_counts`. The capture is replayed through the model at a few candidate tick offsets, and the run passes only if, at one of them, every tick's output word matches bit for bit.
- **`"mode": "live"`**: the real stage on the inputs, still driving nothing. Positions from the encoders, `REST` their measured mean, references from PGEN1-3 around it. The replay is fed the captured inputs. Occasional differences caused by an encoder updating between PCAP's read and the NN's read are explained as single "read slips". The run passes when every difference after the first few ticks is explained by such a slip and the slips occur no more often than `max_slips_per_1000` per 1000 ticks.

| Field | Default | Meaning |
|---|---|---|
| `name`, `rig`, `controller`, `out_dir` | | Run name, rig TOML, controller name (a directory under `nn/controllers/`), output root |
| `block` | `"NN1"` | The NN block |
| `rate_hz` | 10000 | Tick rate |
| `duration_s` | 2.0 | Length of the tables |
| `rest_counts` | `[1500, -2500, 800]` | `REST` values in exact mode |
| `amplitude`, `frequency_hz`, `step` | `[400, 300, 200]`, `[3, 5, 7]`, `[150, -120, 90]` | Per axis: sine amplitude (counts), sine frequency, step size (counts) |
| `mode` | `"exact"` | `exact` or `live` |
| `max_slips_per_1000` | 5.0 | Live mode: most read slips per 1000 ticks that still passes |

With a [board file](glossary.md#board-file) in the rig, the image is first checked for every NN field the run needs. `--dry-run` prints the plan and that check only. A run writes `nn_shadow.h5` and `check.json` (the verdict, offsets, first mismatch or slips) into a new run directory. The command exits non-zero if the check fails.

## `nn run`

```
uv run janus-motus nn run examples/nn_hold.json --dry-run
uv run janus-motus nn run examples/nn_moves_50.json --arm
uv run janus-motus nn run examples/nn_drive_x.json --against runs/drive_x/<run>
```

One guarded run of the NN on the stage (the sequence in [The guarded run](#the-guarded-run)). The controller's exported constants are read from `nn/controllers/<controller>/` (see [nn-controllers.md](nn-controllers.md)).

| Field | Default | Meaning |
|---|---|---|
| `name`, `rig`, `out_dir` | | Run name, rig TOML, output root (`runs`) |
| `ck3m` | required by the command | CK3M config: a trip must be able to kill the motors |
| `controller` | required | Controller directory name under `nn/controllers/` |
| `block` | `"NN1"` | The NN block |
| `rate_hz` | 10000 | Tick rate |
| `waypoints_um`, `velocity_um_s`, `acceleration_um_s2`, `dwell_s`, `hold_s` | see [NN run references](#nn-run-references) | Waypoint moves |
| `drive` | | A drive config whose table to play instead |
| `reference_um` | | A reference array instead |
| `max_error_um` | 5.0 | Watchdog following-error limit |
| `max_output` | 200 | Watchdog output limit ([DAC](glossary.md#dac) counts) |
| `window_margin_um` | 20.0 | Watchdog position window: the motion's span plus this margin either way |
| `armed` | true | `false` makes the watchdog watch-only: it records limits crossed but never trips |

Before anything is touched it checks the image has every NN field (with a board file), that the moves stay inside the allowed window, and that `--against` runs are drive runs. `--dry-run` prints the plan, each axis's span and the watchdog limits, and stops. A real run then optionally arms the motors (`--arm`), checks the CK3M (servo rate and pass-through on every NN axis), holds a gpascii session open for killing the motors, and runs.

For a config made from a drive config, `--against <drive run>` (repeatable) scores the listed drive runs alongside the NN run with the same window statistics, and writes `comparison.md` and `<axis>_following.svg` into the NN run. The same comparison can be made afterwards, with no hardware, by `nn compare` (see [analysis.md](analysis.md)).

The command exits non-zero on a trip.

## `nn suite`

```
uv run janus-motus nn suite examples/nn_suite_gentle.json --dry-run
uv run janus-motus nn suite examples/nn_suite_gentle.json --arm
```

Plays the controller evaluation suite's workspace references (families such as move, line, arc, spiral, helix, raster and smooth), one guarded run each. The references come from `nn/controllers/<controller>/references/<references>`, drawn by `nn/tools/draw_suite.py` with the training repository's own generator (see [nn-controllers.md](nn-controllers.md)). Each row of a family is a path in nm from rest at the NN's rate, drawn past the 1 s case. The case is played as drawn, and the part past it is faded to rest with a minimum-jerk window, so the reference ends smoothly at rest. Each run is a 0.2 s hold, the case, the fade, and another 0.2 s hold.

| Field | Default | Meaning |
|---|---|---|
| `name`, `rig`, `controller`, `out_dir`, `ck3m` | | As for `nn run` (`ck3m` required) |
| `references` | `"suite_rest.npz"` | Reference file in the controller's `references/` |
| `families` | all | Families to play |
| `rows` | `[0, 1, 2, 3]` | Rows of each family |
| `max_peak_um`, `max_speed_um_s` | none | Skip cases past these caps (listed as skipped) |
| `max_error_um`, `max_output`, `window_margin_um` | 20.0, 2100, 50.0 | Watchdog per case |
| `rate_hz` | 10000 | Must equal the rate the references were drawn at |
| `block` | `"NN1"` | The NN block |
| `stop_on_trip` | true | Stop at the first trip |

Each case is scored over its path alone using the 3D error norm (the length of the error vector across x, y and z): RMS, p50, p95, p99, worst, and the largest output. The run directory holds `summary.md` (a table per case, and the skipped cases), `summary.json`, and one subdirectory per case containing that case's run record. `--dry-run` lists the cases, the skipped ones and the limits.

## Sessions

```
uv run janus-motus session examples/session_compare.json --dry-run
uv run janus-motus session examples/session_compare.json
```

A session is the main comparison tool. It runs every item's references under each controller, interleaved and repeated, each run guarded and each starting from the measured rest, with [noise floors](glossary.md#noise-floor) at the start and the end, into one [run record](glossary.md#run-record) and one report.

### Session config

| Field | Default | Meaning |
|---|---|---|
| `name` | required | Session name (the record goes under `<out_dir>/<name>/`) |
| `rig` | required | Rig TOML |
| `ck3m` | required by the command | CK3M config |
| `out_dir` | `"runs"` | Output root |
| `items` | required | The items (below) |
| `controllers` | `["nn", "servo"]` | Controllers every item runs under, unless the item overrides |
| `nn_controller` | `"v13t-stage46"` | The NN controller (directory under `nn/controllers/`), also used for suite references |
| `nn_block` | `"NN1"` | The NN block |
| `repeats` | 5 | Repeats of each item, unless the item overrides |
| `noise_floor_s` | 30.0 | Seconds of each noise-floor capture |
| `rate_hz` | 10000 | Loop and capture rate |
| `continue_on_trip` | true | After a trip, re-arm and go on (needs `--arm`) |
| `pid_gains` | `{}` | Named SERVO_PID gain sets (below) |
| `pid_axis` | the rig's | The axis SERVO_PID closes: `"x"`, `"y"` or `"z"` |

Unknown fields are refused, at the top level and in items.

### Items

| Item field | Default | Meaning |
|---|---|---|
| `name` | required, unique | Item name |
| `kind` | `drive` if `drive` is given | `hold`, `moves`, `drive`, `suite` or `shape` |
| `axes` | `["x"]` | Axes the item moves |
| `controllers` | the session's | Controllers for this item only |
| `repeats` | the session's | Repeats for this item only |
| `guard` | per controller (below) | Watchdog overrides: `max_error_um`, `max_output`, `window_margin_um` |
| `drive`, `moves`, `hold_s`, `suite`, `shape` | | The reference, by kind (see [Session item kinds](#session-item-kinds)) |

Default watchdog limits per controller kind:

| Controller | `max_error_um` | `max_output` | `window_margin_um` |
|---|---|---|---|
| `nn` | 20 | 2100 counts | 30 |
| `servo` (and named gain sets) | 20 | 4000 counts | 30 |

An item's `guard` overrides these key by key.

### Controllers, named gain sets and the PID axis

A session controller is one of:

- `nn`: the NN block, closing all three axes. Unmoved axes are held at rest.
- `servo`: the rig's `[pid]` loop, which must be a SERVO_PID (kind `servo`), with the rig file's gains.
- a name from `pid_gains`: SERVO_PID with some gains replaced.

`pid_gains` maps a name to the gains that differ from the rig's. Each entry is either an object (keys starting with `_` are notes and ignored, for example `"_from"`) or the path of a TOML file with a `[pid.gains]` table, such as the `gains.toml` that [tuning](tuning.md) writes. A name may not be `nn` or `servo`, and every key must be one of the rig PID's gains. Each gain is checked against its fixed-point register range when the gain set is applied (see [safety.md](safety.md#checks-before-anything-is-touched)). After a session with named gain sets, the rig's own gains are written back to the PID.

SERVO_PID closes one axis, so every item a SERVO_PID controller runs must move that axis alone. By default it is the axis of the rig's PID feedback. `pid_axis` closes it on another axis for the session: before the first run the PID is held in reset and the board put in the idle wiring for that axis (its amplifier command on the PID, the others at `ZERO`), and after the last the rig's own idle wiring and gains are put back. With `pid_axis` set, the plain `servo` controller is refused (the rig's own gains are for its own axis), so use named `pid_gains` instead.

### Order and repeats

The plan runs, for each repeat, each item, each case, every controller in turn. The controller order is reversed on alternate repeats (A B, then B A, ...), so slow drift (the stage's rest creeps over time) and any order effect fall on all controllers alike. An item with fewer repeats than others simply drops out of the later repeats.

`--dry-run` prints the plan: per item its kind, axes, cases, repeats, controllers, run count and watchdog limits, and an estimated duration (each run's reference length plus about 3 s of overhead, plus the noise floors). It does not touch the hardware.

### Noise floors

At the start and the end of a session:

1. **Idle floor**: no controller driving (every command output at its idle source, the stage on its springs). Every encoder is captured for `noise_floor_s`. Each axis's position about its mean gives the standard deviation and the |deviation| percentiles and worst, in nm.
2. **Held floor**: a `hold` of `noise_floor_s` under each of the session's `controllers`, on the SERVO_PID axis, run and scored as any other run.

These show what each controller does with no motion asked of it, and what the stage does with no controller at all, so a following error can be read against them. The end floors are skipped if the session stopped early.

### Trips and `continue_on_trip`

A trip is recorded in `session.json` (`trips`) and in the run's row. Then:

- with `continue_on_trip` true and `--arm` (the default): after a 2 s settle the motors are re-armed, with every arm check, and the session continues. If re-arming is refused the session stops.
- otherwise (`continue_on_trip` false, or `--no-arm`): the session stops at the trip.

### The still-stage check

Each guarded run measures the largest |following error| while the controller holds the stage still after release, before the reference starts (the second half of the 0.3 s settle: the first half is skipped because the loop is still pulling the stage in after release). This is `still_max_error` in `result.json`.

The session compares it with that controller's start held floor: the limit is 3 times the floor's worst error, and at least 150 nm. If two runs in a row exceed it, the stage is taken to be ringing before its runs (a mode left excited by the runs before) and the session stops, recording why in `session.json` (`stopped`). A run within the limit resets the count. A controller that ran no start floor (one named only in an item's `controllers`) is not checked.

### What the command does

1. Loads and validates the config and prints the plan. Stops here with `--dry-run`.
2. With `--arm` (the default), arms the motors behind all three axes (those not already running), after every arm check. `--no-arm` requires them to be armed already.
3. Checks the CK3M (servo rate at least `rate_hz`, every motor running at `Servo.Kp` 1).
4. Opens a gpascii session to the CK3M (so a trip can kill the motors with one write) and a PandA connection.
5. Wires SERVO_PID to `pid_axis` if set, runs the start floors, the planned runs, and the end floors, writing the record after every run. Puts the rig's gains and wiring back.
6. Kills the motors, however the session ended, unless `--leave-armed`.
7. Unless `--no-report`, writes the following-error report (as [`report`](cli.md#report) does, with animations unless `--no-report-gifs`). If the report fails, the runs are still saved and the report can be regenerated with `uv run janus-motus report <session run directory>`.

The command exits non-zero if the session did not complete.

## Run records

Every run directory is named by its local start time (`YYYYMMDD-HHMMSS`, with a `-2`, `-3` suffix for a second run in the same second), and a `latest` link in the parent points at the newest. See [capture.md](capture.md) for the HDF5 capture format.

### Drive

`<out_dir>/<name>/<stamp>/`:

| File | Contents |
|---|---|
| `manifest.json` | Rig, PID block, rate, wiring and gains as configured, capture rate, units, per-axis trajectory summary |
| `<axis>_trajectory_preview.svg`, `<axis>_trajectory.npy` | The preview and the setpoint array |
| `<axis>_trajectory.h5` | The capture: encoders (in setpoint units), the PGEN setpoint, the PID outputs, timestamps, and the bit words carrying encoder-link health. With `--lqr`/`--shadow-lqr` also the LQR's outputs and a record of the run stamped on the file |
| `<axis>_following.svg` | Setpoint, position, following error and output |
| `report.md` | Rig, loop, gains as read back, and per axis the following-error statistics over the window |

### Guarded runs (`nn run`, each suite case, each session run)

`<root>/<stamp>/`:

| File | Contents |
|---|---|
| `nn_run.h5` | One sample per tick: each encoder (counts), each PGEN output (the reference, in the loop's unit), the controller's outputs, `PCAP.TS_START` |
| `result.json` | `loop`, `kind` (`nn` or `servo`), `axes`, `counts_per_unit` (encoder counts per reference unit), `rest_counts`, `handed_back` (why), `killed` (why, or null), `watch` (polls, worst error and output seen, `trip`, `tripped_at` in seconds from the watch's start, `armed`, `still_max_error`, and per axis when there are several), `stats` (per axis RMS, p50, p95, p99, max error in nm, output range), `finished`, and the caller's additions (below) |

`nn run` adds `controller`, `drive` and `config`. A session run adds `session`, `item`, `case`, `scored` (the scored row spans), and for inject items `inject` and `columns`.

### Session

```
<out_dir>/<name>/<stamp>/
  session.json            metadata and every run's row
  runs.csv                one line per run, one column per score
  summary.md              the comparison tables
  floor_start_idle.h5     idle floor captures
  floor_end_idle.h5
  floor_start/floor_start/<controller>_0/<stamp>/   held floors (nn_run.h5, result.json)
  floor_end/floor_end/<controller>_0/<stamp>/
  <item>/rep<N>/<case>/<controller>_<r>/<stamp>/   each run (nn_run.h5, result.json)
  report/                 the following-error report (report.md, figures)
```

`rep<N>` counts from 1, the `<r>` in `<controller>_<r>` from 0. `session.json` holds `name`, `idn` (the PandA's identification string), `git` (commit and whether the tree was dirty), `nn_controller`, `started`, `finished`, `planned_runs`, `completed`, `floors` (the idle floor statistics), `trips`, `stopped` (when the still-stage check stopped it) and `runs`. Each run row holds `item` (or `floor start`/`floor end`), `case`, `controller`, `repeat`, `record` (its directory), `tripped` (the reason or null), `rest` and `scores`.

`runs.csv` columns are `item`, `case`, `controller`, `repeat` (from 1), `tripped`, `record`, then every score key. Score keys:

- `<axis> rms_error_nm`, `<axis> p50_error_nm`, `p95`, `p99`, `<axis> max_error_nm`, `<axis> min_output`, `<axis> max_output` for each axis the controller drives. An axis the item does not move is tagged `<axis> (held)`.
- `3D rms_nm`, `3D p50_nm`, `3D p95_nm`, `3D p99_nm`, `3D max_nm` for items moving more than one axis (the error norm across the moved axes).
- `drive ...` for drive items: the drive report's window statistics (mean, std, percentile ranges, max range, |e| percentiles), run RMS and peak, the mean error while cruising in each direction (`drive lead moving +`, `-`), and the mean over the final hold (`drive end hold mean`).

`summary.md` has a header (board, git state, NN controller, times, run and trip counts), the noise-floor table, then one table per item: per case and controller, the number of untripped repeats, the trips, and each metric as mean ± standard deviation over the untripped repeats (all in nm). Single-axis items show that axis's RMS, p50, p95, p99 and worst. Multi-axis items show the 3D norm. Drive items add the drive window's std, 95% range, |e| p99 and worst, the two lead values and the end hold mean. A list of trips closes the file. The three record files are rewritten after every run, so a stopped session still has a complete record of what ran.

## Comparing controllers

The session is built for fair comparison:

- **Same reference, same start.** Every controller plays the same motion, offset by the rest measured immediately before its own run.
- **Interleaving.** Controllers alternate within each case, and their order flips on alternate repeats, so drift and order effects are shared.
- **Repeats.** Each metric is reported as mean ± standard deviation over repeats, so a difference can be judged against the run-to-run spread.
- **Noise floors.** The idle and held floors at the start and end show the measurement floor and any change in the stage over the session.
- **Same watchdog.** Every run is guarded, and tripped runs are counted separately and excluded from the means.

A typical workflow:

1. Write a session config naming the controllers (`nn`, `servo`, named `pid_gains` sets) and the items. The `examples/session_*.json` files cover many patterns: `session_compare.json` (NN against SERVO_PID on drives, moves and the suite), `session_ab.json` (two named gain sets), `session_spirals.json`, `session_lines.json`, `session_inject.json`, and the `session_tune_*` / `session_y_*` configs using `pid_axis`.
2. Run it with `--dry-run` to check the plan and its duration.
3. Run it. Watch the console line printed after each run (RMS, p99 and worst error on the item's first axis, and any trip).
4. Read `summary.md` for the tables, `runs.csv` for per-run numbers, and `report/report.md` for per-axis figures and animations. Regenerate the report at any time with [`report`](cli.md#report). For inject items, [`nn injection`](cli.md#nn-injection) analyses the closed-loop response.

Outside a session, a single NN run on a drive config can be compared with drive runs of the PID by `nn run --against` or, afterwards, `nn compare`. See [analysis.md](analysis.md) for the report formats and metrics.

## Related pages

- [safety.md](safety.md): every limit and check these commands apply
- [configs.md](configs.md): JSON config formats
- [rig.md](rig.md): the rig file (PID loops, PGENs, clocks, stage limits)
- [ck3m.md](ck3m.md): arming, killing and checking the CK3M
- [nn-controllers.md](nn-controllers.md): NN controller exports and the suite references
- [tuning.md](tuning.md): `tune hw`, which runs SERVO_PID gain candidates through the same guarded run
- [analysis.md](analysis.md): reports, figures and comparisons
