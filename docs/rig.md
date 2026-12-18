# Rig file and board files

Every command that talks to hardware starts from a [rig file](glossary.md#rig-file): a TOML file that describes one [rig](glossary.md#rig) (the [stage](glossary.md#stage), its [PandA](glossary.md#panda) wiring, its safety limits and the [PID](glossary.md#pid) gains to load). A rig file may point at a [board file](glossary.md#board-file): a copy of the block and field list that a PandA [image](glossary.md#image) was built with, so the rig can be checked against the image before anything moves.

This page lists every section and key of both. The JSON configs that point at a rig file are described in [configs.md](configs.md).

- The parser is `RigSpec.from_toml` in `src/janus_motus/rig/core.py`, with the plant section in `rig/plant.py`, the PID kinds in `rig/controllers.py` and board files in `rig/board.py`.
- The example rig file is `examples/rig.toml`. `examples/rig-0.1.1.toml` is the same rig for an older image that carries the reference PID block instead of SERVO_PID.

## How a rig file is found

Most commands take a JSON config whose `rig` key is a path to the rig file. A relative path is resolved against the directory of the JSON file. A few commands take the rig file directly:

| Command | Uses the rig file for |
|---|---|
| [`board check`](cli.md#board-check) | Checking every field the rig names against its board file, and with `--live` the board file against the PandA |
| [`reset`](cli.md#reset) | Putting every field a run changes back to its idle value (accepts a rig TOML or any experiment JSON) |
| [`image check`](cli.md#image-check) | `--rig`: checking the rig's fields against a newly generated image |
| [`image verify`](cli.md#image-verify) | `--rig`: also checking that every command output is idle |
| [`ck3m arm`](cli.md#ck3m-arm) | `--rig`: each motor's PandA output and encoder |

Inside the rig file, the relative paths `board` and `[plant] baseline` are resolved against the directory of the rig file itself.

```bash
uv run janus-motus board check examples/rig.toml
uv run janus-motus reset examples/rig.toml --dry-run
```

## Units used in a rig file

Several different units appear, and mixing them up is the most common mistake.

| Unit | Meaning |
|---|---|
| encoder [count](glossary.md#count) | One step of the position [encoder](glossary.md#encoder) (here an [interferometer](glossary.md#interferometer)). Its size is `pm_per_count` picometres. |
| command count (DAC count) | One step of the [amplifier](glossary.md#amplifier) [command](glossary.md#command) written to the [DAC](glossary.md#dac). Not a position. On a spring-loaded [flexure](glossary.md#flexure) stage a held command does produce a held position, and `um_per_count` records how much. |
| setpoint unit | One unit of the PID [setpoint](glossary.md#setpoint). Its size is `[pid] setpoint_pm` picometres (1000, so a nanometre, by default). |
| um from rest | Micrometres of stage displacement, measured from where the stage sits with no command (its [rest](glossary.md#rest)). |
| Hz | Rates and frequencies. PandA clock periods are derived from them using the 125 MHz PandA base clock. |

## Top-level keys

| Key | Type | Units | Default | Meaning and use |
|---|---|---|---|---|
| `name` | string | | required | Rig name, shown in reports and error messages. |
| `board` | path | | none | Directory of the board file for the image this rig runs (for example `"../boards/pandabox-lqr-0.2.2"`). Relative to the rig file. With no `board`, `board check` refuses and no field check is made. See [Board files](#board-files). |
| `panda_address` | string | | required | Host name or address of the PandA, for example `"panda.example.org"`. Every command that connects uses it. |
| `sample_rate_hz` | float | Hz | required | Rate at which [PCAP](glossary.md#pcap) captures (the capture clock's rate). Several commands accept `--capture-rate` to override it for one run. In the example it is twice the PID [loop rate](glossary.md#loop-rate), so the capture is not itself the band limit. |
| `pm_per_count` | float | pm per encoder count | `256` | Encoder resolution. Used to convert encoder counts to nanometres everywhere, and in the encoder capture scale (below). |
| `axes` | list of strings | | required | The [axis](glossary.md#axis) names, in order. Each needs an `[axis.<name>]` section. The order matters: LQR axis *i* and NN axis *i* take rig axis *i*. |
| `open_loop_rate_hz` | float | Hz | `0` | Rate at which [PGEN](glossary.md#pgen) steps an [open-loop](glossary.md#open-loop) table (recon, profile, campaign, travel). `0` means the PGEN rate of a closed-loop run (see `pgen_rate_hz` below). |
| `max_command_counts` | float | command counts | `0` | Ceiling for a raised [multisine](glossary.md#multisine) envelope. `0` allows no raised envelope. See [Raised envelopes](#raised-envelopes). |
| `raised_command_min_hz` | float | Hz | `0` | A multisine may use a raised envelope only if every one of its lines is at or above this frequency. |
| `clock_sync` | string (block name) | | `""` | A `BITS` block whose output A starts an open-loop run's PGEN and PCAP clocks on the same FPGA tick. `""` starts them one after another, which leaves a small, run-to-run varying offset between command and capture. |
| `command_source` | string (field) | | required | The position output that carries the command, for example `"PGEN1.OUT"`. Open-loop runs route it to the driven axis's `dac`. |
| `pgen_block` | string (block) | | required | The PGEN that plays the trajectory or excitation table, for example `"PGEN1"`. |
| `extra_pgens` | list of strings | | `[]` | Further PGENs for driving several axes at once (campaign records with several driven axes, travel corners). Axis *n* of a multi-axis run uses `pgen_block` first, then these in order. A run that drives more axes than there are PGENs is refused. The PGEN named in `[lqr] pgen` may also appear here, as the two are never used in the same run. |
| `clock_block` | string (block) | | required | The [CLOCK](glossary.md#clock) that advances PGEN, one setpoint per loop iteration in closed loop. A ticked PID (`kind = "servo"`) steps on this clock's output unless `tick_source` says otherwise. |
| `capture_clock` | string (block) | | `""` | The CLOCK that triggers PCAP at `sample_rate_hz`. `""` reuses `clock_block`. |
| `calc_block` | string (block) | | `"CALC1"` | A spare CALC (adder) block, used only by the injection test ([`inject`](cli.md#inject)). |

Derived values that are not keys but follow from them:

- **PGEN rate.** In closed loop PGEN steps at `[pid] rate_hz`. With no `[pid]` section it steps at `sample_rate_hz`. Open loop it steps at `open_loop_rate_hz` if set, otherwise at that same rate.
- **Encoder capture scale.** Before a closed-loop run, each encoder's capture `SCALE` is set to `pm_per_count / setpoint_pm` (0.256 with the defaults), so captured position is in setpoint units, the same unit the PID compares it in. [`reset`](cli.md#reset) puts `SCALE` back to 1.
- **Encoder counts per setpoint unit** is `setpoint_pm / pm_per_count` (3.906 with the defaults).

### Raised envelopes

`safe_amplitude` (per axis) bounds the peak of an ordinary open-loop multisine. Displacement is dominated by low frequencies, so a band that contains only high frequencies moves the stage far less per count. A multisine band may therefore set its own `envelope_counts` above `safe_amplitude` if, and only if:

1. `max_command_counts` is above zero,
2. the band's lowest line is at or above `raised_command_min_hz`, and
3. `envelope_counts` is at most `max_command_counts`.

Otherwise the band is refused. The band fields are described in [configs.md](configs.md).

## `[pid]`: the PID loop

The [PID](glossary.md#pid) block that closes the loop in [`drive`](cli.md#drive), sessions and tuning runs. A rig with no `[pid]` section can still run open-loop captures, but every closed-loop command refuses it.

| Key | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `block` | string | | required | The PandA block, for example `"SERVO_PID1"` or `"PID1"`. |
| `kind` | string | | `"brett"` | Which PID block this is. `"servo"` is SERVO_PID, `"brett"` is the reference PID block of the 0.1.x images. See the table below. |
| `rate_hz` | float | Hz | required | Loop rate. Must be positive. PGEN steps one setpoint per loop at this rate. For the reference PID the loop period register is derived from it. |
| `setpoint_source` | string (field) | | required | Position output routed to the block's `SETPOINT` input, normally `"PGEN1.OUT"`. |
| `feedback_source` | string (field) | | required | Position output routed to the block's feedback input, for example `"INENC1.VAL"`. This also decides which axis the PID closes: the axis whose `encoder` equals it. Sessions move it to another axis's encoder when they drive that axis. |
| `setpoint_pm` | float | pm per setpoint unit | `1000` | Size of one setpoint unit. The default makes the setpoint nanometres, which is what the PID works in internally. Drive reports check this ratio against what the stage did. |
| `tick_source` | string (field) | | `"<clock_block>.OUT"` for a ticked kind, `""` otherwise | The bit that steps a ticked PID (`kind = "servo"`). Required for that kind, filled in from `clock_block` when omitted. |
| `capture_fields` | list of strings | | the kind's output (`["OUTPUT"]` or `["REAL_OUTPUT"]`) | Fields of the block captured alongside the encoders, by field name. Which fields exist depends on the image. |
| `gains` | table | | `{}` | Register values loaded into the block before every run. See [`[pid.gains]`](#pidgains). |

The two kinds differ as follows (from `rig/controllers.py`):

| | `kind = "servo"` (SERVO_PID) | `kind = "brett"` (reference PID) |
|---|---|---|
| Feedback input | `POSITION` | `REAL_INPUT` |
| Output | `OUTPUT` | `REAL_OUTPUT` |
| How it steps | On each `TICK` pulse (ticked) | On its own period, `PID_PERIOD_I` |
| Registers janus derives | none | `PID_PERIOD_I` (from `rate_hz`) |
| Registers it does not have | `K_TOT_I`, `PID_PERIOD_I` | |
| Registers forced on every run | `DT_SOURCE_I = 0` | |
| Inputs set on every run | `ENABLE = ONE`, `HELD = ZERO`, `FF = ZERO`, `FF_VALID = ZERO` | |

Before each run janus holds the block in reset (`INIT = ONE`), routes `SETPOINT`, the feedback input and (for a ticked kind) `TICK`, sets the fixed inputs above, writes every gain, then reads every gain back. The read-back values, not the rig file's, are what the run record stores. The block is released when the trajectory starts.

### Further PID loops

Any other top-level table whose `kind` is a known PID kind (`"servo"` or `"brett"`) is read as an additional loop, with the same keys as `[pid]`. For example a `[servo_pid]` section. `drive --loop <section-name>` runs with that loop in place of `[pid]` (see [cli.md#drive](cli.md#drive)). [`reset`](cli.md#reset) holds every such loop in reset as well. The example rig file has no further loops.

### `[pid.gains]`

The keys are raw PandA register names, so a new register in a later image needs only a new line, not a code change. They are written verbatim before every run, which makes a run reproducible from its rig file alone. Session configs and the tuner can override them for one run (see [configs.md](configs.md) and [tuning.md](tuning.md)).

SERVO_PID registers (the example values are only illustrations):

| Key | Fixed-point format | Example | Meaning (from the image's block description) |
|---|---|---|---|
| `KP_I` | Q7.25 | `0.004` | [Proportional](glossary.md#proportional) gain on the position error |
| `KV_I` | Q7.25 | `0.9` | Velocity feedback gain |
| `KI_I` | Q7.25 | `0.0002` | [Integral](glossary.md#integral) gain |
| `KD_I` | Q7.25 | `0.0` | [Derivative](glossary.md#derivative) gain |
| `KVFF_I` | Q7.25 | `3.7` | [Feedforward](glossary.md#feedforward): velocity gain |
| `KAFF_I` | Q12.20 | `100.0` | Feedforward: acceleration gain |
| `KPFF0_I` | Q7.25 | `0.0` | Feedforward: squared-position gain |
| `KPFF1_I` | Q7.25 | `0.00196` | Feedforward: position gain |
| `DT_I` | Q7.25 | `1.0` | Tick period, for the integral |
| `DT_INV_I` | Q23.9 | `1.0` | Tick rate, for the differences |
| `MAX_OUTPUT_I` | integer | `3932.0` | Cap on the output, in command counts |
| `MAX_INTEGRAL_I` | integer | `28000.0` | Cap on the integral term, in output units |
| `DIR_TOGGLE_I` | bit (0/1) | `0.0` | Negate the output, after its cap |
| `DO_VEL_DIFF_I` | bit (0/1) | `0.0` | Take the derivative of the position rather than of the error |
| `DT_SOURCE_I` | bit | (forced `0`) | Measure DT and DT_INV from the ticks. janus always writes 0 and refuses any other value. |

Exactly what each gain multiplies inside the block is explained in [tuning.md](tuning.md).

`DT_I` and `DT_INV_I` stay at 1 in the example. The images janus targets fold the loop period into the gains themselves, so writing the real period (or its inverse) there would rescale the whole loop. janus does not derive them.

The reference PID block has the same gain registers plus `K_TOT_I` (Q2.30, an overall output scale) and `PID_PERIOD_I`, which janus computes from `rate_hz` as `round(125 MHz / rate_hz)` ticks.

Checks made when the rig file is parsed, before anything connects:

- A gain that janus derives (`PID_PERIOD_I`) must not appear in `gains`. Set `rate_hz` instead.
- A register the kind does not have (`K_TOT_I` or `PID_PERIOD_I` on SERVO_PID) is refused.
- A forced register (`DT_SOURCE_I`) with a different value is refused.
- Every fixed-point register must fit its format: the value must lie in the range the register can hold, and a non-zero value must not be smaller than one least-significant bit (it would round to zero on the device). The formats, as integer bits (including sign) and fractional bits, are:

| Registers | Format | Range | Resolution |
|---|---|---|---|
| `KP_I`, `KV_I`, `KI_I`, `KD_I`, `KVFF_I`, `KPFF0_I`, `KPFF1_I`, `DT_I` | Q7.25 | -64 to just under 64 | 2^-25 (about 2.98e-8) |
| `KAFF_I` | Q12.20 | -2048 to just under 2048 | 2^-20 (about 9.54e-7) |
| `K_TOT_I` | Q2.30 | -2 to just under 2 | 2^-30 |
| `DT_INV_I` | Q23.9 | -4194304 to just under 4194304 | 2^-9 |

Integer and bit registers (`MAX_OUTPUT_I`, `MAX_INTEGRAL_I`, `DIR_TOGGLE_I`, `DO_VEL_DIFF_I`) are written as whole numbers and are not range-checked.

## `[lqr]`: the LQR block

Optional. Needed for `drive --shadow-lqr` (the [LQR](glossary.md#lqr) runs alongside the PID, its output not connected to the stage, a [shadow run](glossary.md#shadow-run)) and `drive --lqr` (the LQR drives in place of the PID). LQR axis *i* takes rig axis *i*. The LQR converts setpoints by 0.256 as well as positions, so it is fed setpoints in encoder counts.

| Key | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `block` | string | | `"LQR1"` | The LQR block. |
| `pgen` | string | | `"PGEN2"` | A PGEN that replays the trajectory in encoder counts, in lockstep with the PID's, as the driven axis's setpoint. |
| `holds` | list of strings | | `["COUNTER5", "COUNTER6", "COUNTER7"]` | COUNTER blocks that hold each other axis's setpoint at its starting position. There must be at least one per rig axis. |
| `output_range` | `[lo, hi]` integers | command counts | unset | The rails of the LQR outputs `U0`-`U2`, if known. Used only in the report, to say how much of the run each output spent at a rail. Must satisfy `lo < hi`. |
| `abort_error` | float | nm | `100000` | `drive --lqr` only. The LQR output has no clamp, so a [watchdog](glossary.md#watchdog) polls the driven axis and hands control back to the reset PID if the [following error](glossary.md#following-error) passes this. Must be positive. |
| `abort_output` | float | command counts | `10000` | `drive --lqr` only. The watchdog also hands back if the LQR output passes this. Must be positive. |

With `drive --lqr`, the watchdog also uses the driven axis's `safe_travel` (if set) as a position window. Every field the LQR uses is returned to idle after the run, and by [`reset`](cli.md#reset).

## `[stage]`: allowed travel

Optional. Bounds how far any command may be predicted to move the stage, using each axis's measured `stops_um`.

| Key | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `usable_fraction` | float | fraction | `0.875` | The share of each [end stop](glossary.md#end-stop) a command may be predicted to reach. |
| `stop_margin_um` | float | um | `40.0` | Subtracted from each side, to allow for the other axes shifting the stops (measured at the corners). |

The allowed range on an axis is:

```
low  = usable_fraction * stops_um[0] + stop_margin_um
high = usable_fraction * stops_um[1] - stop_margin_um
```

It is used by campaigns (predicted motion of moves, noise, sweep and multi-axis records), by closed-loop runs and sessions (planned motion checked before driving), and by the closed-loop guard (an absolute encoder window around the measured rest). See [safety.md](safety.md).

## `[plant]`: plant model

Optional. Which [plant](glossary.md#plant) model the rig is predicted and simulated with, built by `RigSpec.model()`. In the current code its main user is the simulated board in the test suite (`tests/rigs.py`). Campaigns read their own `baseline` and the tuner reads its own `plant` from their JSON configs (see [configs.md](configs.md) and [plant-models.md](plant-models.md)).

| Key | Type | Units | Default | Meaning |
|---|---|---|---|---|
| `kind` | string | | required | `"frf"` or `"linear"`. |
| `baseline` | path | | none | `frf` only, and required for it: a profile run directory containing `<axis>_stitched.npz` for every axis (the measured [frequency response](glossary.md#frequency-response) of all axis pairs). Relative to the rig file. |
| `mode_hz` | float | Hz | `0` | `linear` only: one second-order [mode](glossary.md#mode) applied to every driving axis. `0` means static (no dynamics). |
| `zeta` | float | | `0.1` | `linear` only: the mode's [damping](glossary.md#damping) ratio. |
| `coupling` | list of lists | um per command count | `[]` | `linear` only: a full gain matrix, row = the axis that moves, column = the axis driven. Without it the gain is diagonal, from each axis's `um_per_count` (which must then be set). |
| `noise_um` | float | um RMS | `0` | `linear` only: sensor noise added to predictions. |
| `stops` | bool | | `true` | `linear` only: clip predicted positions at each axis's `stops_um`. |

The `frf` model interpolates the measured response between the profile's lines. Below the lowest line it holds the gain and runs the phase linearly to zero at DC. Above the highest line the gain is zero.

## `[axis.<name>]`: one section per axis

One section for each name in `axes`.

| Key | Type | Units | Default | Meaning and use |
|---|---|---|---|---|
| `encoder` | string (field) | | required | The position output carrying this axis's encoder, for example `"INENC1.VAL"`. Captured on every run. Its block's `HEALTH` field is also checked by `board check`. Its `SCALE` is set for closed-loop captures and reset to 1 afterwards. |
| `safe_amplitude` | float | command counts (peak) | required | Largest peak of an open-loop multisine command on this axis (unless a raised envelope applies). Excitations are scaled to it. |
| `dac` | string (field) | | none | The output this axis's amplifier command goes out on, for example `"OUTENC1.VAL"`. Open-loop runs route PGEN into it and hold every other axis's at `ZERO`. Required for any open-loop run on the axis and for closing the PID on it. Idle value: `ZERO`, except on the PID's axis where it carries the PID output. |
| `encoder_out` | string (block) | | none | The [OUTENC](glossary.md#outenc) block that reports this axis to the downstream controller, for example `"OUTENC1"`. Needed by the injection test and by shadow runs. Its `CLK` bit is captured as a link-health signal. |
| `safe_offset` | float, or `[negative, positive]` | command counts | none (no offset allowed) | Largest constant command a campaign may hold the axis at. A single number allows the same distance either way. A pair gives separate limits for a stage whose rest is not centred (first value negative, second positive). The offset plus the excitation peak must also stay within it. The [`travel`](cli.md#travel) command suggests a value. |
| `stops_um` | `[negative, positive]` | um from rest | none | Where the end stops are, as measured by [`travel`](cli.md#travel). Feeds the allowed range in `[stage]`. A campaign with any signal segment other than `quiet` refuses an axis without it. |
| `um_per_count` | float | um per command count | none | Static gain near rest: how far a held command moves the stage. Used by the `linear` plant model. |
| `travel_search` | float | command counts | none (no search) | The most the [`travel`](cli.md#travel) command may ever command while pushing the axis out to find its end stop. The search stops at first contact. Keep it below the controller's DAC clamp, or a clamped command will look like a stage that stopped moving. |
| `safe_travel` | float | encoder counts | none | Largest closed-loop position excursion. A drive trajectory that would exceed it is refused, and with `drive --lqr` it is the watchdog's position window. Required for any drive on the axis. Not the same quantity as `safe_amplitude` and deliberately not defaulted from it. |

`safe_amplitude` bounds a command in open loop, `safe_travel` bounds a position in closed loop, and `safe_offset` and `stops_um` bound held positions. See [safety.md](safety.md) for how these limits combine with run-time guards.

Before any open-loop run, janus also checks that every `dac` output is configured like the first axis's (for `OUTENC` outputs), and that switching any `dac` to `ZERO` or to PGEN would not step its amplifier command by more than 2000 counts. These checks are built in, not rig-file keys.

## A minimal rig file

```toml
name = "my-stage"
board = "../boards/pandabox-lqr-0.2.2"
panda_address = "panda.example.org"
sample_rate_hz = 20000
axes = ["x"]
command_source = "PGEN1.OUT"
pgen_block = "PGEN1"
clock_block = "CLOCK1"
capture_clock = "CLOCK2"

[pid]
block = "SERVO_PID1"
kind = "servo"
rate_hz = 10000
setpoint_source = "PGEN1.OUT"
feedback_source = "INENC1.VAL"

[pid.gains]
KP_I = 0.004
KV_I = 0.9
DT_I = 1.0
DT_INV_I = 1.0
MAX_OUTPUT_I = 3932

[axis.x]
encoder = "INENC1.VAL"
dac = "OUTENC1.VAL"
safe_amplitude = 500.0
safe_travel = 2343750.0  # encoder counts: 600 um at 256 pm per count
```

## Board files

A board file records which blocks and fields a PandA image has. When an image is built, its build writes this information to `autogen/config_d`. janus keeps a copy per image under `boards/<image-name>/`, made with [`board import`](cli.md#board-import):

```bash
uv run janus-motus board import <build-dir>/autogen/config_d pandabox-lqr-0.2.2
```

`board import` parses the directory first (and refuses one that does not parse), refuses a name that already exists, then copies the three files below. `--boards` chooses another destination directory (default: the repository's `boards/`). See [images.md](images.md) for building and flashing images.

The repository holds `pandabox-lqr-0.1.1` (with the reference PID block `PID`), and `pandabox-lqr-0.2.0`, `0.2.1` and `0.2.2` (with `SERVO_PID` and `NN`). All have `LQR`.

### Files

| File | Read by janus | Contents |
|---|---|---|
| `config` | yes, required | Every block with its instance count, and every field with its type. |
| `registers` | yes, if present | The register base address of each block (and register numbers of its fields). |
| `description` | no (copied for people) | A one-line description of each block and field. |

`config` format. A block line starts in column 0, with the instance count in brackets (`SERVO_PID[1]`, `PGEN[3]`, omitted means 1). Each field line is indented by four spaces: the field name, then its type (`param`, `read`, `pos_mux`, `pos_out`, `bit_mux`, `bit_out`, ...), then an optional subtype (`scalar`, `int`, `bit`, ...), then for a scalar its scale (one register LSB) and offset:

```
SERVO_PID[1]
    INIT                bit_mux
    POSITION            pos_mux
    KP_I                param scalar 0.0000000298023223876953125 0
    KAFF_I              param scalar 0.00000095367431640625 0
    MAX_OUTPUT_I        param int
    DIR_TOGGLE_I        param bit
    OUTPUT              pos_out 1 0
```

Deeper-indented lines (table sub-fields, enum labels) and `#` comments are ignored. A scalar whose scale is a power of two has a fixed-point format: 2^-25 is Q7.25 on a 32-bit register. The board file therefore carries the same formats as the table in [`[pid.gains]`](#pidgains), although the parse-time gain check currently uses the built-in table.

`registers` format: lines of `BLOCK <base>` (for example `SERVO_PID 23`) give each block's base. `image check` compares these with the bases janus expects.

### What the board file is used for

- **Field check.** `board check <rig.toml>` lists every field the rig names that the image does not have: each axis's `encoder` and its block's `HEALTH`, `dac`, `encoder_out`'s `VAL`, `command_source`, the `TABLE` of every PGEN, the `PERIOD` of both clocks, `clock_sync`'s `A`, and for every PID loop its sources, `INIT`, feedback input, captured outputs, every gain, `TICK` and fixed inputs, and for the LQR its `INIT`, PGEN table, hold counters' `START` and outputs `U0`-`U2`. `ZERO` and `ONE` are constants, not fields. A field such as `PID1.KP_I` matches a single-instance block written as `PID`.
- **Live check.** `board check --live` also queries the PandA (`*BLOCKS?` and `<BLOCK>.*?`, read only) and lists every block, instance count, field or field type that differs between the board and the board file. This confirms the PandA is running the image the rig expects.
- **Image build.** `image check --rig` checks the rig against a freshly generated image before it is built.

Change the rig file's `board` whenever the PandA is reflashed with a different image, and run `board check --live` before the first run on it.
