# Safety model

janus drives a real [stage](glossary.md#stage). This page gathers in one place every limit, check and fallback the code applies: what is refused before anything is touched, what is checked at the hardware before driving, what the [watchdog](glossary.md#watchdog) does during a run, what happens between runs, and which steps are left to the operator.

Read it before running any command that moves the stage. The commands themselves are described in [closed-loop.md](closed-loop.md), [capture.md](capture.md), [ck3m.md](ck3m.md) and [images.md](images.md).

## The layers

| Layer | When | What it does |
|---|---|---|
| [Rig limits](#limits-in-the-rig-file) | Config time | Numbers in the [rig file](glossary.md#rig-file) that bound every command and every predicted position |
| [Refusals before touching anything](#checks-before-anything-is-touched) | Config load and planning | Configs, references and gains that would break a limit are rejected before any connection is opened |
| [Checks at the hardware](#checks-at-the-hardware-before-driving) | Just before driving | The [CK3M](glossary.md#ck3m) and the [PandA](glossary.md#panda) are read and the run refused if they are not in a safe state |
| [The watchdog](#the-watchdog-during-a-run) | During a closed-loop run | A software guard that polls position, error and output, and on a [trip](glossary.md#trip) kills the motors and hands the stage back |
| [Checks between runs](#checks-between-runs) | Between runs of a session or suite | Stop on trip or re-arm with every check, and stop if the stage is ringing before its runs |
| [Teardown](#putting-the-board-back) | After every run, however it ends | Every field put back, each step attempted whatever the others did |
| [Operator steps](#steps-the-operator-must-approve) | Never automated | Flashing the PandA [image](glossary.md#image), deploying and pairing the CK3M |

Behind all of these sit two hardware backstops that janus does not control: the CK3M's output clamp (`MaxDac`, part of the locked CK3M project) and the stage itself, a spring-loaded [flexure](glossary.md#flexure) that returns to [rest](glossary.md#rest) when its motors are [killed](glossary.md#kill).

The watchdog is software, polling over the PandA's control port. It reacts in milliseconds, not within one servo cycle: it stops a runaway, it does not prevent one.

## Limits in the rig file

These live in the rig TOML (see [rig.md](rig.md)). Each bounds a different quantity, in its own unit.

| Field | Where | Unit | Bounds |
|---|---|---|---|
| `safe_amplitude` | `[axis.<name>]`, required | [DAC](glossary.md#dac) counts | The peak of an open-loop [excitation](glossary.md#excitation). Chirps and multisines are scaled to a fraction of it, and refused if they would exceed it |
| `max_command_counts`, `raised_command_min_hz` | top level | counts, Hz | A raised envelope above `safe_amplitude`, allowed only for a [multisine](glossary.md#multisine) whose every line is at or above `raised_command_min_hz`, and never above `max_command_counts`. 0 (the default) allows none |
| `safe_offset` | `[axis.<name>]` | counts | The largest constant open-loop command that may hold the stage away from rest, one number for both directions or `[negative, positive]`. On a spring stage a held command is a held position. Absent: no offset allowed |
| `travel_search` | `[axis.<name>]` | counts | The largest command the end-stop search (`travel`) may push the axis to. Absent: no search allowed |
| `stops_um` | `[axis.<name>]` | µm from rest | Where the end stops are, as `travel` measured them `[negative, positive]` |
| `usable_fraction` | `[stage]`, default 0.875 | fraction | The share of each end stop any command may be predicted to reach |
| `stop_margin_um` | `[stage]`, default 40 | µm | Taken off that share (how far the other axes moved the stops at the corners) |
| `safe_travel` | `[axis.<name>]` | encoder counts | The largest excursion of a `drive` trajectory and of an `inject` offset. It is a position in encoder counts, not a command, and is deliberately not defaulted from `safe_amplitude` |
| `abort_error`, `abort_output` | `[lqr]`, defaults 100,000 nm and 10,000 counts | nm, counts | The watchdog limits for `drive --lqr` |

The **allowed window** of an axis, used for every closed-loop reference and every predicted open-loop motion, is

```
low  = usable_fraction x stops_um[0] + stop_margin_um
high = usable_fraction x stops_um[1] - stop_margin_um
```

in µm from rest. An axis without `stops_um` has no allowed window, so any guarded closed-loop run on it is refused.

The CK3M config adds `max_reclose_output` (default 100), the largest output a motor may produce at the moment its loop closes (see [Arming](#arming)).

## Checks before anything is touched

These are applied when a config is loaded or a run is planned, before any connection to the PandA or the CK3M is opened.

**All configs**

- Session, NN run, NN shadow, NN suite and travel configs refuse unknown fields.
- PID [gains](glossary.md#gain) are checked against their [fixed-point](glossary.md#fixed-point) registers whenever a PID spec is built (when the rig file is loaded, and when a session's named `pid_gains` set is applied to it). A gain outside the register's range is refused, and so is a non-zero gain smaller than the register's resolution, which the hardware would quantise to zero ("below the device resolution").

**Closed-loop references**

- `drive`: every axis's trajectory is built first, its peak converted from setpoint units to encoder counts and compared with `safe_travel`. A trajectory past it is refused before the run directory is created.
- `drive --lqr`: one axis only, and the axis must name its `encoder_out`.
- Guarded runs (`nn run`, `nn suite`, `session`, `tune hw`): the motion on every axis is checked against the allowed window. A move past it is refused. NN waypoints must start and end at 0 (the rest). A drive table played by the NN must be at the NN's rate, as must the suite's references.
- `nn run`, `nn suite` and `session` refuse a config that names no `ck3m`: a trip must be able to kill the motors.
- With a [board file](glossary.md#board-file) in the rig, `nn run` and `nn shadow` refuse an image that lacks any NN field they need.
- `session`: a controller must be `nn`, `servo` or a `pid_gains` name. An item run by SERVO_PID must move SERVO_PID's axis alone. A drive item's drive config must move the item's axes. With `pid_axis` set, the plain `servo` controller is refused (the rig's gains belong to its own axis).
- `inject`: the amplitude must be non-zero and within `safe_travel`, and the ramp must be longer than zero (a step would kick the stage).

**Open-loop commands**

- Excitations are scaled to `safe_amplitude` (or a permitted raised envelope) and refused if the result would exceed it.
- `campaign`: a held offset must be within `safe_offset`, including the excitation's peak on top of it. Every record's motion is predicted through the measured [plant](glossary.md#plant) model before driving. A record whose predicted motion would leave the allowed window is scaled down to fit (to 98% of the largest scale that fits), except multi-axis records, which are refused. A command reaching the CK3M's clamp (3932 counts, less a 32-count margin) is refused, as is a table longer than PGEN holds.
- `travel`: refused without `travel_search` for each axis, or when the first level is past it.

## Checks at the hardware before driving

These read the hardware and refuse the run if it is not in a safe state.

### The CK3M pre-flight

Every command that drives the stage through a CK3M named in its config reads it first (queries only):

- its servo rate must be at least the rate the commands are sent at (otherwise commands are thinned on the way to the amplifier),
- each driven axis's motor must be running (loop closed, amplifier enabled),
- and its `Servo.Kp` must be exactly 1, the [pass-through](glossary.md#pass-through). A motor at Kp 0 would record a run of noise without an error.

Any failure stops the run with "Not ready" or "Not run" and the list of problems.

### Arming

[Arming](glossary.md#arm) closes a [motor's](glossary.md#motor-ck3m) loop where it stands. The pass-through then sends its amplifier `Servo.Kp x ActPos` at once, `ActPos` being what the PandA's encoder output carries. So arming (`ck3m arm`, the `--arm` option of `drive`, `profile`, `campaign`, `travel`, `nn run`, `nn suite`, `session` and `tune hw`, and every re-arm after a trip) is refused, and nothing is sent, unless for each motor:

- the CK3M runs the locked project (the same comparison as `ck3m verify` against the expected settings),
- its amplifier reports no fault,
- `Servo.Kp` is 1,
- the output it would give on closing (`Kp x ActPos`) is within `max_reclose_output`,
- it is tied to a rig axis (`axis_motors`), since otherwise janus cannot check what it would be sent,
- that axis's PandA command output is `ZERO` or a source carrying no more than `max_reclose_output`,
- and that axis's encoder reports `HEALTH` OK.

The motors are then armed and read back. A motor that does not read as running is an error. Automated arming only acts on motors that are not already running. `ck3m arm` also asks for confirmation unless `--yes`.

### PandA checks

- **Switch step.** Whenever a command output is switched to a new source (an open-loop drive taking an output, the handover to a controller, an injection, every output put back), the new source's value is compared with what the output carries now. A step of more than 2000 counts is refused. The stage's own ring is a few hundred counts, so a larger step means the amplifier command would jump.
- **Stale sources.** A run that would switch an output to a controller is refused if that output already reads from the controller's block, because hand-back would then restore the controller as its source. The same applies to `inject` (an encoder output already on CALC) and `drive --lqr`.
- **Idle wiring.** A SERVO_PID guarded run is refused unless the PID's amplifier command output carries its output (the idle state). The message says to run `reset`.
- **Wiring consistency.** SERVO_PID's setpoint source and tick source must be the PGEN and clock the run uses.
- **Output configuration.** An encoder output used as a command output must share `PROTOCOL`, `BITS` and `ENCODING` with the first axis's, or the CK3M would read nothing meaningful.
- **Encoder health.** The open-loop pre-flight check (used by `profile`, `campaign` and `travel`) requires every axis's encoder `HEALTH` to be OK, and refuses any command output already carrying more than the switch-step limit.
- **NN shadow.** Refused if any amplifier command output reads from the NN block.
- **Starting values.** PGEN holds its last value, so before a PGEN is wired to anything it is played a one-row table (zero for open-loop drives, the reference's first value for closed-loop runs) and read back. In a guarded run the reference therefore starts exactly at the measured rest.

## The watchdog during a run

The watchdog guards every run in which janus hands the stage to a controller: the guarded runs (`nn run`, `nn suite`, `session`, `tune hw`) and `drive --lqr`.

### What it reads

The watchdog watches one channel per driven axis. On each poll, for each channel, it reads the reference, the encoder position, the reference again, and the controller's output. Each read is a separate control-port round trip, so the reference is read on both sides of the position and the following error is measured to the nearer end of that bracket (zero if the position lies inside it). This keeps a moving reference from producing phantom errors.

It rests 2 ms between polls. Every 10th poll (and the first) it also reads the status fields:

- each driven axis's encoder `HEALTH`, which must read `OK` (a dropped encoder freezes its position and stops its encoder output answering the CK3M),
- the controller's status: `NN1.STATUS` must read 0 or 1 (a loader error or a tick overrun is a trip), and `SERVO_PID1.OVERRUN` must read 0.

### What trips it

Per channel, in order:

1. **Release step** (first poll only): the output just after release must be within 2000 counts.
2. **Following error**: |reference − position| past the limit.
3. **Output**: |output| past the limit.
4. **Window**: the position must stay inside its window. For guarded runs that is the reference's span from rest plus `window_margin_um` either way, clipped to the axis's allowed window around the measured rest. For `drive --lqr` it is ±`safe_travel` counts.

Then, for guarded runs:

5. **Growth**: a slowly growing oscillation that a plain error limit would only see once it is large. The peak |error| in each 0.5 s window is tracked. It trips when, over the last 12 windows (6 s), no window's peak fell below 0.9 x the one before, the last is at least 1.6 x the first, and the last is at least 200 nm.
6. **Status**: any status field not reading an allowed value.

A watchdog that itself fails (a read the server refuses, a value that is not a number) trips too, whether armed or not: the controller must never keep the stage with nothing watching it.

### Limits

| Run | Following error | Output | Window margin |
|---|---|---|---|
| `nn run` (config defaults) | 5 µm | 200 counts | 20 µm |
| `nn suite` (config defaults) | 20 µm | 2100 counts | 50 µm |
| `session`, NN | 20 µm | 2100 counts | 30 µm |
| `session`, SERVO_PID | 20 µm | 4000 counts | 30 µm |
| `drive --lqr` | rig `abort_error` | rig `abort_output` | ±`safe_travel` |

Session limits can be overridden per item (`guard`). `tune hw` uses the SERVO_PID limits of the session its plan names, with the same per-item overrides (see [tuning.md](tuning.md)).

### Armed and watch-only

An armed watchdog acts on the first limit crossed. A watch-only one (`"armed": false` in an `nn run` config, or `drive --lqr --no-watchdog`) records the crossing in the run record but never acts. Nothing then stops a runaway but the operator.

### What happens on a trip

1. The reason and time are recorded (`watch.trip`, `watch.tripped_at`).
2. The CK3M's motors are killed. A gpascii session is held open for the whole run so this is one write, independent of the PandA. `#n k` is sent for every configured motor (opening the loop and dropping the amplifier enable), then read back.
3. The stage is handed back: every command output goes back to its saved source, back to back, then the controller's reset is written (the NN disabled and held in reset, SERVO_PID held in reset).
4. The watchdog stops polling.

Steps 2 and 3 each run even if the other fails: a hand-back that cannot reach the PandA must not stop the kill, nor the other way round. The first failure is raised after both have been tried. For `drive --lqr`, the kill happens only when the config names a CK3M, otherwise the trip only hands back.

With the motors killed, the spring-loaded stage relaxes to rest.

### Other ways a run ends

- **A failure while engaged** (any error after the controller has its outputs or has been released) kills the motors as a trip would, then hands back.
- **Ctrl-C** hands back without killing. In `drive`, the first Ctrl-C ends the capture normally and keeps the data, and a second abandons the run. `session` and `tune hw` kill the motors at their end however they end, including an interruption, unless `--leave-armed`. If that final kill fails, they print a loud message telling the operator to run `ck3m kill`.
- **Normal end**: the hand-back runs as above, with "end of run" as the reason.

## Checks between runs

**Sessions**

- After a trip, with `continue_on_trip` (and `--arm`), the session waits 2 s, then re-arms the motors with every arm check. If re-arming is refused, the session stops. Without `continue_on_trip`, or with `--no-arm`, the first trip stops the session.
- The still-stage check: each run measures the largest error while the controller holds the stage still after release, before the reference plays. If two runs in a row exceed 3 x the controller's start held-floor worst error (and at least 150 nm), the session stops: the stage is ringing before its runs. See [closed-loop.md](closed-loop.md#the-still-stage-check).
- There is a 0.3 s pause between runs.

**Suites**: `nn suite` stops at the first trip by default (`stop_on_trip`).

**Campaigns and travel searches**: a `campaign` halts when a driven axis's encoder link dropped during a capture (open-loop or under the PID), and `travel` raises an error when a driven axis's encoder dropped. `travel` stops each search at the first level where the stage stops following its spring line (contact), when the held position reaches its configured maximum, or at `travel_search`.

## Runs without a software watchdog

Some commands drive the stage with no watchdog polling during the run:

- **`drive` with the PID**: bounded by the `safe_travel` check on the trajectory, the CK3M pre-flight, and the hardware backstops.
- **Open-loop captures** (`recon`, `profile`, `campaign`, `travel`): bounded by the excitation scaling to `safe_amplitude`, the `safe_offset` and allowed-window predictions, the switch-step checks, and the CK3M clamp check. An open-loop single-axis drive stopped with Ctrl-C switches the driven output to `ZERO` at once. A multi-axis drive always plays to its end (every table ends at zero), so the stage is never stepped back from a large command.
- **`inject`**: the real encoder stays in the loop, so the stage moves by the injection and stops. If it walks away instead, the encoder sign is wrong for the rig and the operator must stop it. This holds only when the downstream controller closes its own position loop. The CK3M pass-through janus deploys does not, so `inject` is not for that setup.

## Putting the board back

Every command that changes the PandA reads what it will change first and puts it back in a `finally` block, so a failed run leaves the board as it found it. The teardown steps each run whatever the ones before did: a put that fails or times out is noted and the rest still go ahead, and the first failure is raised once all have been tried. A second Ctrl-C cannot cut the teardown short. Every control-port command has a timeout (5 s, 60 s for a table), so a lost answer cannot hang a run part way through putting the board back.

If a run still leaves the board part way (for example the process was killed), restore the idle state with:

```
uv run janus-motus reset examples/rig.toml --dry-run
uv run janus-motus reset examples/rig.toml
```

Every axis's command output is made idle, not only the PID's: the pass-through sends each amplifier `Kp x` whatever its encoder output carries the moment its loop closes, so a stray source on another axis would kick that axis when armed.

To stop the motors at any time, from any terminal:

```
uv run janus-motus ck3m kill examples/ck3m.toml
```

Kill is never refused. It opens the loop and drops the amplifier enable of every configured motor (or those `--motor` names), then reads each back and reports an error if any still reads closed or enabled. `ck3m status` shows each motor's state.

## Steps the operator must approve

These change what the hardware runs persistently or how janus authenticates to it. They are operator decisions and are never run by automation.

| Command | What it changes | Built-in safeguards |
|---|---|---|
| [`image flash`](cli.md#image-flash) | Swaps the PandA's [rootfs](glossary.md#rootfs) for the built one and reboots the board | The image must match its recorded md5. It is copied under a new name and md5-checked on the board, the old one kept as `.prev`. There is no confirmation prompt. Kill the CK3M motors first. Afterwards run `image verify` (with `--rig` it also checks every command output is idle) |
| [`ck3m deploy`](cli.md#ck3m-deploy) | Loads a Power PMAC project on the CK3M and copies it to flash | Backs up the flash copy locally, kills the motors, uploads and loads the project, checks every element the expected-settings file lists, and only then asks before copying to flash (unless `--yes`). The motors stay killed. `--dry-run` prints the commands only |
| [`ck3m pair`](cli.md#ck3m-pair) | Installs janus's SSH key on the CK3M and writes it into the locked project | The CK3M password is typed into ssh, never seen by janus. Key login is checked. The key only survives a reboot once the project is deployed |

See [images.md](images.md) and [ck3m.md](ck3m.md) for these workflows.

## Related pages

- [closed-loop.md](closed-loop.md): the guarded run sequence and sessions
- [capture.md](capture.md): open-loop captures
- [rig.md](rig.md): the rig file fields referenced here
- [ck3m.md](ck3m.md): the CK3M, its locked project, arming and killing
