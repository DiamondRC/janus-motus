# Command-line reference

Generated from the command-line interface by `uv run python -m
janus_motus.clidoc`; do not edit by hand. Each command is run as
`uv run janus-motus <command> ...`. The [guides](README.md) explain when and
why to use each one.


## Commands

- [`analyse`](#analyse): Re-plot and re-report a capture already on disk.
- [`board check`](#board-check): Check that every field the rig names is in its image, and with --live that the PandA on the wire is that image.
- [`board import`](#board-import): Copy an image's config, registers and description into boards/<name>, for a rig's `board = ...` to point at.
- [`campaign`](#campaign): Record plant data: every segment of the campaign on every axis, raw captures kept and indexed in records.csv, references repeated through the session to show drift.
- [`ck3m arm`](#ck3m-arm): Close the loop of the motors --motor names (or --all) where they stand (#n j/), after every check: the locked project (ck3m verify), no amplifier fault, Kp 1, a small output on closing, and each motor's PandA output idle and encoder healthy.
- [`ck3m deploy`](#ck3m-deploy): Deploy a project to the CK3M over SSH and lock it on flash.
- [`ck3m gui`](#ck3m-gui): Live table and plots of CK3M elements.
- [`ck3m kill`](#ck3m-kill): Open the loop and drop the amplifier enable (#n k) of every configured motor, or those --motor names, then read each back.
- [`ck3m pair`](#ck3m-pair): Pair janus with the CK3M: make the config's key if it is missing, install its public key on the CK3M over a password login (ssh asks for the password; janus never sees it), check key login, and write the key into the locked project so the CK3M restores it after a reboot once deployed.
- [`ck3m read`](#ck3m-read): Read elements once and print them.
- [`ck3m servo-rate`](#ck3m-servo-rate): Set the CK3M's servo rate (which the amplifier pass-through runs at).
- [`ck3m status`](#ck3m-status): Each motor's loop, amplifier enable and fault, output, position and gain (every configured motor unless --motor names some).
- [`ck3m survey`](#ck3m-survey): Read what the CK3M runs and how it boots (read-only): the project on its flash, the servo module, the startup scripts and load log, the mounts, tools and ssh setup, and the motor, clock and encoder elements.
- [`ck3m verify`](#ck3m-verify): Check the CK3M runs the expected project: every element its expected.toml lists, read (queries only) and compared.
- [`ck3m watch`](#ck3m-watch): Poll elements and reprint them until Ctrl-C.
- [`drive`](#drive): Play each axis's trajectory closed-loop and report the following error.
- [`export`](#export): Pack runs into numbered tar parts of at most --part-gb each (for a filesystem with a 4 GB file limit), with a sha256 manifest and unpack.py: on the receiving machine, 'python unpack.py <folder> <dest>' reassembles and verifies every file (standard library only).
- [`figures`](#figures): The write-up's figures from a comparison session, into <session>/figures: the tracking gain of the PID against the NN, the drive error, two NN repeats on the drive ramp, the percentile sweep (PNG and SVG); and GIFs of NN vs PID on one path and the NN on 3D paths (error magnified, labelled).
- [`gui`](#gui): Launch the desktop app.
- [`image check`](#image-check): Before Vivado: generate the app, check the block bases, compile every module's HDL together, and check the rig's fields against the new image.
- [`image flash`](#image-flash): Swap the board's rootfs for the built one: copied under a new name, md5-checked on the board, the old one kept as .prev, then a reboot.
- [`image fpga`](#image-fpga): Build host: Vivado builds the staged tree; the bitstream and config_d go to build/images/<version>/ once timing is met.
- [`image rootfs`](#image-rootfs): Build host: kas builds the image with this version's bitstream.
- [`image stage`](#image-stage): Fetch the pinned framework into build/ and lay janus's modules, app and the chosen network over it.
- [`image steps`](#image-steps): The whole build and flash, step by step, with where each step runs.
- [`image sync`](#image-sync): Refresh fpga/modules from the upstream VHDL repo (fpga/sources.toml), with this image's settings applied.
- [`image timing`](#image-timing): On the build host, after a failed `image fpga`: every failing path of the last Vivado run, grouped by module (build/images/<version>/timing.csv).
- [`image verify`](#image-verify): The board runs the image just built: its FPGA version, every block and field, and (with --rig) every command output idle.
- [`inject`](#inject): DRIVES THE STAGE.
- [`nn compare`](#nn-compare): Score a finished NN drive-trajectory run against drive runs, no hardware: the same window stats, lead and end hold for each; writes comparison.md.
- [`nn injection`](#nn-injection): Closed-loop injection analysis: the error's measured response to the reference multisine per operating point, against the NN linearised there (into <session>/injection).
- [`nn linearize`](#nn-linearize): Predict, offline, where the NN's closed loop rings: the NN (bit-exact) linearised at rest and moving along +-x, +-y, +-z at 0.5 / 1.5 / 3 mm/s, closed with the measured stage; the sensitivity's peaks per operating point (prediction.json, prediction.md, sensitivity.png).
- [`nn run`](#nn-run): Close the NN on the stage: rest measured, the reference played around it by PGEN1-3, every axis's output handed to the NN under the watchdog (window, following error, output, encoder HEALTH, NN STATUS).
- [`nn shadow`](#nn-shadow): Run the NN block with every amplifier output left alone and check its outputs against nn_model.
- [`nn suite`](#nn-suite): Play the controller evaluation suite's workspace references (move, line, arc, spiral, helix, raster, smooth; drawn by nn/tools/draw_suite.py) one guarded closed-loop run each, stopping at the first trip; a table of each case's 3D error.
- [`noise`](#noise): Capture every encoder with nothing driven: the noise floor.
- [`plot`](#plot): Open a capture in an interactive viewer: pick keys and colours, zoom, FFT.
- [`preview`](#preview): Render and save each axis's excitation for review.
- [`profile`](#profile): Drive every axis through every band, one capture each, and stitch the bands into one response per driven axis.
- [`recon`](#recon): Drive each axis open-loop, one at a time, and estimate the command-to-position FRF into every axis.
- [`report`](#report): Following-error report for every item, case and controller of a session, any number of axes: per axis and for the total (the error norm), mean, std, RMS, |e| percentiles and worst, signed percentile bands; mean ± std over repeats; repeat 1's figure (path, each axis's error, the total) and animation.
- [`reset`](#reset): Put the board back as janus leaves it between runs.
- [`session`](#session): A comparison session: every item's references under each controller, interleaved and repeated, each run guarded (watchdog, kill on trip) from the measured rest, noise floors at the start and end; one report (summary.md, runs.csv, session.json).
- [`sim export-plant`](#sim-export-plant): Write the stage model and the NN loop's timing as a training plant for nn-motion-control (its ModalPlant): model.npz, timing.toml, a reference vector the implementation must reproduce, and the nn/plants entry.
- [`sim fit`](#sim-fit): Fit the stage model (vector fitting) to a profile's FRFs and save it.
- [`sim replay`](#sim-replay): Run a session's inject items through the simulated loop, recorded as the session would be, then the injection analysis on it (as 'nn injection'), so it compares line for line with the hardware session.
- [`trajectory`](#trajectory): Render and save each axis's setpoint trajectory for review.
- [`travel`](#travel): Find the end stops: each axis out both ways, then every corner (two axes together), in slow ramps that step out until the stage stops following its spring.
- [`tune check-sim`](#tune-check-sim): Replay recorded SERVO_PID runs through the simulated loop (their own setpoints and rest, the plan's rig gains) and compare with the stage: RMS, trips and the 10-80 Hz error peak.
- [`tune hw`](#tune-hw): Tune SERVO_PID1 on the stage (moves it), from a 'tune sim' result: the rig gains first measured on the tracking references (the score's baseline), then small guarded steps inside an envelope around the sim best, each candidate vetted in simulation first, the rig gains restored and read back after every trial; the motors killed at the end however it ends.
- [`tune mode-id`](#tune-mode-id): A lightly damped mode measured on the stage: its pole open loop and under known gains give its true damping and residue on the plan's axis.
- [`tune rescore`](#tune-rescore): Rescore a 'tune hw' run's stage trials against another baseline (no hardware): the ranking under both, written to <run>/rescore.md.
- [`tune sim`](#tune-sim): Tune SERVO_PID1's gains on the simulated stage: TuRBO, one seed per process.
- [`unpack`](#unpack): Verify and extract an export (the same as its unpack.py).

## analyse<a id="analyse"></a>

```
uv run janus-motus analyse CONFIG [CAPTURE] [OPTIONS]
```

Re-plot and re-report a capture already on disk. No hardware.

Works for drive and injection captures alike, and writes beside the capture without touching the run's original report. A recon run directory is re-analysed whole: its plots, data and report are rewritten, the first report kept as report_original.md.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |
| `CAPTURE` | argument (optional) | latest | Capture HDF5, a run directory, or 'latest' (the default) |
| `--axis` | text |  | Axis; defaults to the first |
| `--window` | text |  | Seconds to summarise, as START:END (e.g. 4:10) |

## board

PandA images: their blocks and fields, and whether a rig fits one.

### board check<a id="board-check"></a>

```
uv run janus-motus board check RIG_TOML [OPTIONS]
```

Check that every field the rig names is in its image, and with --live that the PandA on the wire is that image.

| name | kind | default | description |
|---|---|---|---|
| `RIG_TOML` | argument |  | Rig TOML naming a board |
| `--live` | flag | off | Also compare the board file with the PandA (queries) |

### board import<a id="board-import"></a>

```
uv run janus-motus board import CONFIG_D NAME [OPTIONS]
```

Copy an image's config, registers and description into boards/<name>, for a rig's `board = ...` to point at.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG_D` | argument |  | An image build's autogen/config_d directory |
| `NAME` | argument |  | Image name, e.g. pandabox-lqr-0.2.0 |
| `--boards` | path | /workspaces/janus-motus/boards | Where boards live |

## campaign<a id="campaign"></a>

```
uv run janus-motus campaign CONFIG [OPTIONS]
```

Record plant data: every segment of the campaign on every axis, raw captures kept and indexed in records.csv, references repeated through the session to show drift.

Checks first, without driving: every record's peak and offset against the rig's limits, the CK3M (read only) and the PandA's command outputs. Ctrl-C once ends the current capture, keeps it and writes the report; --resume carries on from there.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Campaign config JSON |
| `--axes` | text |  | Axes to drive in turn, e.g. x,y,z; default the config's |
| `--arm` | flag | off | Close the driven axes' CK3M loops first (every ck3m arm check must pass); without it a killed motor stops the run |
| `--dry-run` | flag | off | Check the CK3M and the records' limits; drive nothing |
| `--resume` | path |  | Carry on a stopped run: its directory, or 'latest' |
| `--reanalyse` | path |  | Check every record again and rewrite the report, no hardware: its directory or 'latest' |
| `--seed-offset` | integer | 0 | Add this to every segment's seed (not the references'): new realisations of the same design; give it again with --resume |

## ck3m

The CK3M amplifier controller over SSH: read, check, arm, kill, pair and deploy (reads are queries only; changes are limited to an allowlist).

### ck3m arm<a id="ck3m-arm"></a>

```
uv run janus-motus ck3m arm CONFIG [OPTIONS]
```

Close the loop of the motors --motor names (or --all) where they stand (#n j/), after every check: the locked project (ck3m verify), no amplifier fault, Kp 1, a small output on closing, and each motor's PandA output idle and encoder healthy. Nothing is sent if any check fails.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `--rig` | path, required |  | Rig TOML: each motor's axis, its PandA output and encoder |
| `--motor` / `-m` | integer |  | A motor to act on (repeatable); see 'motors' |
| `--all` | flag | off | Arm every configured motor |
| `--expected` | path | /workspaces/janus-motus/ck3m/passthrough/expected.toml | What the locked project sets |
| `--yes` | flag | off | Arm without asking |

### ck3m deploy<a id="ck3m-deploy"></a>

```
uv run janus-motus ck3m deploy CONFIG [OPTIONS]
```

Deploy a project to the CK3M over SSH and lock it on flash.

Backs up the flash copy locally, kills the motors, uploads and loads the project, checks every element expected.toml lists, and only then (asking first) copies it to flash. The motors stay killed: arm them with `janus-motus ck3m arm` once the PandA's command outputs are idle.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `--project` | path | /workspaces/janus-motus/ck3m/passthrough/Project | The Power PMAC project to deploy |
| `--expected` | path | /workspaces/janus-motus/ck3m/passthrough/expected.toml | What the loaded project must set |
| `--yes` | flag | off | Copy to flash without asking (after every check passes) |
| `--dry-run` | flag | off | Print the commands each step sends; send nothing |

### ck3m gui<a id="ck3m-gui"></a>

```
uv run janus-motus ck3m gui CONFIG [NAMES] [OPTIONS]
```

Live table and plots of CK3M elements. Needs the gui extra.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `NAMES` | argument (optional) |  | Elements, e.g. Motor[1].Servo.Kp |
| `--group` / `-g` | text |  | A [watch] group from the config |

### ck3m kill<a id="ck3m-kill"></a>

```
uv run janus-motus ck3m kill CONFIG [OPTIONS]
```

Open the loop and drop the amplifier enable (#n k) of every configured motor, or those --motor names, then read each back. Never refused.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `--motor` / `-m` | integer |  | A motor to act on (repeatable); see 'motors' |

### ck3m pair<a id="ck3m-pair"></a>

```
uv run janus-motus ck3m pair CONFIG [OPTIONS]
```

Pair janus with the CK3M: make the config's key if it is missing, install its public key on the CK3M over a password login (ssh asks for the password; janus never sees it), check key login, and write the key into the locked project so the CK3M restores it after a reboot once deployed.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `--project` | path | /workspaces/janus-motus/ck3m/passthrough | The locked project whose key file to update |

### ck3m read<a id="ck3m-read"></a>

```
uv run janus-motus ck3m read CONFIG [NAMES] [OPTIONS]
```

Read elements once and print them.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `NAMES` | argument (optional) |  | Elements, e.g. Motor[1].Servo.Kp |
| `--group` / `-g` | text |  | A [watch] group from the config |

### ck3m servo-rate<a id="ck3m-servo-rate"></a>

```
uv run janus-motus ck3m servo-rate CONFIG RATE_HZ [OPTIONS]
```

Set the CK3M's servo rate (which the amplifier pass-through runs at).

Stops each running motor, sets the servo clock divider, the servo period and the real-time interrupt's divider, restarts the motors and checks the result. Refuses a rate the phase clock cannot be divided to, or a motor that would kick on restart.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `RATE_HZ` | argument |  | Servo rate in Hz, e.g. 20000 |
| `--save` | flag | off | Save to the CK3M's flash after; else a reset undoes it |
| `--dry-run` | flag | off | Show what would be sent; send nothing |
| `--yes` / `-y` | flag | off | Do not ask to confirm |

### ck3m status<a id="ck3m-status"></a>

```
uv run janus-motus ck3m status CONFIG [OPTIONS]
```

Each motor's loop, amplifier enable and fault, output, position and gain (every configured motor unless --motor names some). Queries only.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `--motor` / `-m` | integer |  | A motor to act on (repeatable); see 'motors' |

### ck3m survey<a id="ck3m-survey"></a>

```
uv run janus-motus ck3m survey CONFIG [OPTIONS]
```

Read what the CK3M runs and how it boots (read-only): the project on its flash, the servo module, the startup scripts and load log, the mounts, tools and ssh setup, and the motor, clock and encoder elements.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `--out` | path |  | Write the survey here (Markdown); default: print it |

### ck3m verify<a id="ck3m-verify"></a>

```
uv run janus-motus ck3m verify CONFIG [OPTIONS]
```

Check the CK3M runs the expected project: every element its expected.toml lists, read (queries only) and compared.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `--expected` | path | /workspaces/janus-motus/ck3m/passthrough/expected.toml | The project's expected.toml |

### ck3m watch<a id="ck3m-watch"></a>

```
uv run janus-motus ck3m watch CONFIG [NAMES] [OPTIONS]
```

Poll elements and reprint them until Ctrl-C.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | CK3M config TOML, e.g. examples/ck3m.toml |
| `NAMES` | argument (optional) |  | Elements, e.g. Motor[1].Servo.Kp |
| `--group` / `-g` | text |  | A [watch] group from the config |
| `--hz` | float | 0.0 | Poll rate; defaults to poll_hz |

## drive<a id="drive"></a>

```
uv run janus-motus drive CONFIG [OPTIONS]
```

Play each axis's trajectory closed-loop and report the following error.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |
| `--dry-run` | flag | off | Preview only; do not touch the PandA |
| `--shadow-lqr` | flag | off | Also run the LQR on the same inputs, output unwired, and report whether its gains streamed and how it compares with the PID |
| `--lqr` | flag | off | Drive with the LQR instead of the PID: the axis's encoder output reports the LQR's output for the run, under a watchdog, with the other LQR setpoints at zero |
| `--no-watchdog` | flag | off | With --lqr: the watchdog only records and never hands back. DANGEROUS: nothing stops a runaway but the operator (Ctrl-C once: hands back, keeps the data, writes the report) and the drive's own limits |
| `--capture-rate` | float | 0.0 | Capture at this rate in Hz instead of the rig's sample_rate_hz |
| `--arm` | flag | off | Close the driven axes' CK3M loops first (every ck3m arm check must pass); without it a killed motor stops the run |
| `--loop` | text | pid | The rig's PID loop to drive with, by section name (pid, servo_pid, ...) |

## export<a id="export"></a>

```
uv run janus-motus export SOURCES [OPTIONS]
```

Pack runs into numbered tar parts of at most --part-gb each (for a filesystem with a 4 GB file limit), with a sha256 manifest and unpack.py: on the receiving machine, 'python unpack.py <folder> <dest>' reassembles and verifies every file (standard library only).

| name | kind | default | description |
|---|---|---|---|
| `SOURCES` | argument |  | Run directories or files |
| `--to` | path, required |  | Destination folder (e.g. the USB drive) |
| `--part-gb` | float | 3.9 | Largest part, GB (1e9 bytes) |
| `--root` | path |  | Keep paths relative to this (default: the common parent) |

## figures<a id="figures"></a>

```
uv run janus-motus figures SESSION [OPTIONS]
```

The write-up's figures from a comparison session, into <session>/figures: the tracking gain of the PID against the NN, the drive error, two NN repeats on the drive ramp, the percentile sweep (PNG and SVG); and GIFs of NN vs PID on one path and the NN on 3D paths (error magnified, labelled).

| name | kind | default | description |
|---|---|---|---|
| `SESSION` | argument |  | A session's run directory |
| `--gifs` / `--no-gifs` | flag | --gifs | Also render the GIFs |

## gui<a id="gui"></a>

```
uv run janus-motus gui CONFIG
```

Launch the desktop app. Needs the gui extra: uv sync --extra gui.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |

## image

Build PandA images: stage, check, fpga and rootfs (build host), flash, verify. `image steps` walks through it.

### image check<a id="image-check"></a>

```
uv run janus-motus image check [OPTIONS]
```

Before Vivado: generate the app, check the block bases, compile every module's HDL together, and check the rig's fields against the new image.

| name | kind | default | description |
|---|---|---|---|
| `--rig` | path |  | Rig TOML to check against |

### image flash<a id="image-flash"></a>

```
uv run janus-motus image flash [OPTIONS]
```

Swap the board's rootfs for the built one: copied under a new name, md5-checked on the board, the old one kept as .prev, then a reboot. Kill the CK3M motors first.

| name | kind | default | description |
|---|---|---|---|
| `--version` | text |  | Default fpga/build.toml's |
| `--dry-run` | flag | off | Print the commands only |

### image fpga<a id="image-fpga"></a>

```
uv run janus-motus image fpga [OPTIONS]
```

Build host: Vivado builds the staged tree; the bitstream and config_d go to build/images/<version>/ once timing is met.

| name | kind | default | description |
|---|---|---|---|
| `--collect-only` | flag | off | Take the last Vivado run's bitstream (if its timing is met); build nothing |

### image rootfs<a id="image-rootfs"></a>

```
uv run janus-motus image rootfs
```

Build host: kas builds the image with this version's bitstream.

### image stage<a id="image-stage"></a>

```
uv run janus-motus image stage [OPTIONS]
```

Fetch the pinned framework into build/ and lay janus's modules, app and the chosen network over it.

| name | kind | default | description |
|---|---|---|---|
| `--nn` | text, required |  | Network from nn/controllers to build in |

### image steps<a id="image-steps"></a>

```
uv run janus-motus image steps [OPTIONS]
```

The whole build and flash, step by step, with where each step runs.

| name | kind | default | description |
|---|---|---|---|
| `--nn` | text |  | Network; default the staged one |

### image sync<a id="image-sync"></a>

```
uv run janus-motus image sync [OPTIONS]
```

Refresh fpga/modules from the upstream VHDL repo (fpga/sources.toml), with this image's settings applied.

| name | kind | default | description |
|---|---|---|---|
| `--from` | path |  | The VHDL repo checkout; default fpga/sources.toml's |
| `--check` | flag | off | Report what differs from upstream; change nothing |

### image timing<a id="image-timing"></a>

```
uv run janus-motus image timing [OPTIONS]
```

On the build host, after a failed `image fpga`: every failing path of the last Vivado run, grouped by module (build/images/<version>/timing.csv).

| name | kind | default | description |
|---|---|---|---|
| `--depth` | integer | 6 | Hierarchy levels to group paths by |

### image verify<a id="image-verify"></a>

```
uv run janus-motus image verify [OPTIONS]
```

The board runs the image just built: its FPGA version, every block and field, and (with --rig) every command output idle. Read-only.

| name | kind | default | description |
|---|---|---|---|
| `--version` | text |  | Default fpga/build.toml's |
| `--rig` | path |  | Also check its outputs idle |

## inject<a id="inject"></a>

```
uv run janus-motus inject CONFIG [OPTIONS]
```

DRIVES THE STAGE. Inject a position offset with the PID held in reset.

Tells a fault in the control stage from one downstream of it. The real encoder stays in the loop, so the stage moves by the injection and stops; if it instead walks away, encoder_sign is wrong for this rig -- stop it. Only for a downstream controller that closes its own position loop: not for the CK3M pass-through, which would take the position as its command.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |
| `--amplitude` | float, required |  | Peak offset in encoder counts |
| `--ramp` | float | 3.0 | Seconds from zero to the peak |
| `--dwell` | float | 1.0 | Seconds held at each end |
| `--axis` | text |  | Axis; defaults to the first |
| `--encoder-sign` | integer | 1 | Sign of the encoder term in CALC; flip if the stage walks |
| `--dry-run` | flag | off | Print the profile and exit; no PandA |

## nn

The NN controller on the PandA: shadow checks, guarded runs, the evaluation suite and their analysis.

### nn compare<a id="nn-compare"></a>

```
uv run janus-motus nn compare CONFIG RUN [OPTIONS]
```

Score a finished NN drive-trajectory run against drive runs, no hardware: the same window stats, lead and end hold for each; writes comparison.md.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | The NN run's config, e.g. examples/nn_drive_x.json |
| `RUN` | argument |  | The NN run's directory |
| `--against` | path | [] | A drive run (its directory) to score alongside (repeatable) |

### nn injection<a id="nn-injection"></a>

```
uv run janus-motus nn injection SESSION [OPTIONS]
```

Closed-loop injection analysis: the error's measured response to the reference multisine per operating point, against the NN linearised there (into <session>/injection). 'session --report' runs it too.

| name | kind | default | description |
|---|---|---|---|
| `SESSION` | argument |  | A session run with inject items |
| `--controller` | text |  | Default: the session's NN controller |
| `--baseline` | path |  | A profile run whose stitched FRFs are the stage |

### nn linearize<a id="nn-linearize"></a>

```
uv run janus-motus nn linearize [OPTIONS]
```

Predict, offline, where the NN's closed loop rings: the NN (bit-exact) linearised at rest and moving along +-x, +-y, +-z at 0.5 / 1.5 / 3 mm/s, closed with the measured stage; the sensitivity's peaks per operating point (prediction.json, prediction.md, sensitivity.png).

| name | kind | default | description |
|---|---|---|---|
| `--controller` | text |  | A controller in nn/controllers (default: the one staged for the image build) |
| `--baseline` | path | examples/runs/profile/20261015-141040 | A profile run whose stitched FRFs are the stage |
| `--out` | path | examples/runs/nn_linear | Directory for the prediction files |
| `--encoder` / `--no-encoder` | flag | --encoder | Feed the NN the position as the encoder reports it (15.15 kHz updates, whole counts) rather than a smooth one |

### nn run<a id="nn-run"></a>

```
uv run janus-motus nn run CONFIG [OPTIONS]
```

Close the NN on the stage: rest measured, the reference played around it by PGEN1-3, every axis's output handed to the NN under the watchdog (window, following error, output, encoder HEALTH, NN STATUS). A trip kills the CK3M's motors and hands back.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | NN run config JSON, e.g. examples/nn_hold.json |
| `--arm` | flag | off | Close the driven axes' CK3M loops first (every ck3m arm check must pass); without it a killed motor stops the run |
| `--dry-run` | flag | off | Show the plan and the limits; touch nothing |
| `--against` | path | [] | A drive run (its directory) to score alongside, for a config made from a drive config (repeatable) |

### nn shadow<a id="nn-shadow"></a>

```
uv run janus-motus nn shadow CONFIG [OPTIONS]
```

Run the NN block with every amplifier output left alone and check its outputs against nn_model. mode "exact" (default): POS from PGEN1-3, REF at ZERO, REST test values, every tick's DAC word bit for bit. mode "live": POS from the encoders, REST their measured mean, REF from PGEN1-3 around it; passing when every difference is explained by encoder read slips, at most max_slips_per_1000 per 1000 ticks.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | NN shadow config JSON, e.g. examples/nn_shadow.json |
| `--dry-run` | flag | off | Show the plan and check the image; touch nothing |

### nn suite<a id="nn-suite"></a>

```
uv run janus-motus nn suite CONFIG [OPTIONS]
```

Play the controller evaluation suite's workspace references (move, line, arc, spiral, helix, raster, smooth; drawn by nn/tools/draw_suite.py) one guarded closed-loop run each, stopping at the first trip; a table of each case's 3D error.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | NN suite config JSON, e.g. examples/nn_suite_gentle.json |
| `--arm` | flag | off | Close the driven axes' CK3M loops first (every ck3m arm check must pass); without it a killed motor stops the run |
| `--dry-run` | flag | off | List the cases and the limits; touch nothing |

## noise<a id="noise"></a>

```
uv run janus-motus noise CONFIG [OPTIONS]
```

Capture every encoder with nothing driven: the noise floor.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |
| `--duration` | float | 50.0 | Seconds to capture |
| `--hold` | flag | off | Release the PID onto a zero setpoint (closed-loop hold) instead of leaving it in reset |
| `--label` | text |  | Free text for the report, e.g. 'amp off' |
| `--capture-rate` | float | 0.0 | Capture at this rate in Hz instead of the rig's sample_rate_hz |

## plot<a id="plot"></a>

```
uv run janus-motus plot CONFIG [CAPTURE] [OPTIONS]
```

Open a capture in an interactive viewer: pick keys and colours, zoom, FFT.

No hardware. Needs the gui extra: uv sync --extra gui.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |
| `CAPTURE` | argument (optional) | latest | Capture HDF5, a run directory, or 'latest' (the default) |
| `--axis` | text |  | Axis; defaults to the first |

## preview<a id="preview"></a>

```
uv run janus-motus preview CONFIG
```

Render and save each axis's excitation for review.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |

## profile<a id="profile"></a>

```
uv run janus-motus profile CONFIG [OPTIONS]
```

Drive every axis through every band, one capture each, and stitch the bands into one response per driven axis.

First checks, without driving: the CK3M servo rate and each driven axis's pass-through (read only), and that the PandA's command outputs are ready. Ctrl-C once ends the current capture, keeps it and writes the reports; --resume carries on from there.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Profile config JSON |
| `--axes` | text |  | Axes to drive in turn, e.g. x,y,z; default the config's |
| `--level` | float | 0.0 | Scale every band's amplitude by this (<= 1 at full bands), e.g. 0.5 |
| `--arm` | flag | off | Close the driven axes' CK3M loops first (every ck3m arm check must pass); without it a killed motor stops the run |
| `--dry-run` | flag | off | Check the CK3M and preview; drive nothing |
| `--resume` | path |  | Carry on a stopped run: its directory, or 'latest' |
| `--reanalyse` | path |  | Re-analyse and re-stitch a run, no hardware: its directory or 'latest' |

## recon<a id="recon"></a>

```
uv run janus-motus recon CONFIG [OPTIONS]
```

Drive each axis open-loop, one at a time, and estimate the command-to-position FRF into every axis.

PGEN goes straight to the driven axis's amplifier command; the other axes' commands are held at zero. Ctrl-C once takes the drive off, keeps the capture and writes the report; twice abandons the run (the outputs are still put back).

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |
| `--dry-run` | flag | off | Preview only; do not touch the PandA |
| `--capture-rate` | float | 0.0 | Capture at this rate in Hz instead of the rig's sample_rate_hz |

## report<a id="report"></a>

```
uv run janus-motus report SESSION [OPTIONS]
```

Following-error report for every item, case and controller of a session, any number of axes: per axis and for the total (the error norm), mean, std, RMS, |e| percentiles and worst, signed percentile bands; mean ± std over repeats; repeat 1's figure (path, each axis's error, the total) and animation. Into <session>/report, with report.md.

| name | kind | default | description |
|---|---|---|---|
| `SESSION` | argument |  | A session's run directory |
| `--gifs` / `--no-gifs` | flag | --gifs | Also animate each run |
| `--all-cases` | flag | off | Figures for every case, suite items included |

## reset<a id="reset"></a>

```
uv run janus-motus reset CONFIG [OPTIONS]
```

Put the board back as janus leaves it between runs.

The encoder output back on the PID, every other axis's amplifier command at ZERO, the PID and LQR in reset, the PGENs stopped, the LQR's inputs, its replay generator and hold counters idle, the encoders' capture SCALE 1, and PCAP disarmed. Lists each field it changed. For a run that did not finish putting the board back.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | The rig TOML, or any experiment config JSON (for its rig) |
| `--dry-run` | flag | off | Only list what is not idle; write nothing |

## session<a id="session"></a>

```
uv run janus-motus session CONFIG [OPTIONS]
```

A comparison session: every item's references under each controller, interleaved and repeated, each run guarded (watchdog, kill on trip) from the measured rest, noise floors at the start and end; one report (summary.md, runs.csv, session.json).

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Session config JSON, e.g. examples/session_compare.json |
| `--arm` / `--no-arm` | flag | --arm | Arm the motors first (every ck3m arm check), and re-arm after a trip when the config says continue_on_trip; --no-arm: they must be armed already, and a trip stops the session |
| `--leave-armed` | flag | off | Leave the motors armed at the end (by default the session kills them, however it ends) |
| `--report` / `--no-report` | flag | --report | Write the following-error report (metrics, figures, GIFs) when the runs finish, as 'janus-motus report' does |
| `--report-gifs` / `--no-report-gifs` | flag | --report-gifs | Animate each run in the report |
| `--dry-run` | flag | off | List the plan and its duration; touch nothing |

## sim

Simulate the NN's closed loop on a stage model fitted to the measured FRFs: the bit-exact NN, the 10 kHz command hold and the encoder as the NN reads it. Offline: no hardware.

### sim export-plant<a id="sim-export-plant"></a>

```
uv run janus-motus sim export-plant [OPTIONS]
```

Write the stage model and the NN loop's timing as a training plant for nn-motion-control (its ModalPlant): model.npz, timing.toml, a reference vector the implementation must reproduce, and the nn/plants entry.

| name | kind | default | description |
|---|---|---|---|
| `--model` | path | examples/runs/stage_sim/model.npz | From 'sim fit' |
| `--out` | path | nn/plants/modal-20261210 | Plant directory to write (an existing one is overwritten) |

### sim fit<a id="sim-fit"></a>

```
uv run janus-motus sim fit [BASELINE] [OPTIONS]
```

Fit the stage model (vector fitting) to a profile's FRFs and save it.

| name | kind | default | description |
|---|---|---|---|
| `BASELINE` | argument (optional) | examples/runs/profile/20261015-141040 | A profile run whose stitched FRFs are the stage |
| `--out` | path | examples/runs/stage_sim/model.npz | Model file |
| `--pairs` | integer | 40 | Complex pole pairs |
| `--f-hi` | float | 6000.0 | Highest line fitted, Hz |
| `--min-damping` | float | 0.01 | No fitted resonance sharper than this |

### sim replay<a id="sim-replay"></a>

```
uv run janus-motus sim replay CONFIG [OPTIONS]
```

Run a session's inject items through the simulated loop, recorded as the session would be, then the injection analysis on it (as 'nn injection'), so it compares line for line with the hardware session.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | A session config with inject items |
| `--model` | path | examples/runs/stage_sim/model.npz | From 'sim fit' |
| `--controller` | text |  | Default: the config's NN controller |
| `--out` | path |  | Default: examples/runs/stage_sim/<session name> |
| `--select` | text |  | Only the items whose names contain this |
| `--ideal-encoder` | flag | off | Fresh position every tick, fine counts |

## trajectory<a id="trajectory"></a>

```
uv run janus-motus trajectory CONFIG
```

Render and save each axis's setpoint trajectory for review.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Experiment config JSON |

## travel<a id="travel"></a>

```
uv run janus-motus travel CONFIG [OPTIONS]
```

Find the end stops: each axis out both ways, then every corner (two axes together), in slow ramps that step out until the stage stops following its spring. Reports each end, the span per axis and a safe_offset.

Ctrl-C once finishes the level playing (it ramps back to zero), then reports; --resume keeps the searches already finished.

| name | kind | default | description |
|---|---|---|---|
| `CONFIG` | argument |  | Travel config JSON |
| `--axes` | text |  | Axes to search, e.g. x,y,z; default the config's |
| `--arm` | flag | off | Close the driven axes' CK3M loops first (every ck3m arm check must pass); without it a killed motor stops the run |
| `--dry-run` | flag | off | Check the CK3M and the limits; drive nothing |
| `--resume` | path |  | Carry on a stopped run: its directory, or 'latest' |
| `--reanalyse` | path |  | Judge a run's end searches again with this config's contact tests and rewrite its report, no hardware: its directory or 'latest' |

## tune

Bayesian-optimisation tuning of SERVO_PID1's gains (needs the 'tune' extra: uv sync --extra tune).

### tune check-sim<a id="tune-check-sim"></a>

```
uv run janus-motus tune check-sim SESSION [OPTIONS]
```

Replay recorded SERVO_PID runs through the simulated loop (their own setpoints and rest, the plan's rig gains) and compare with the stage: RMS, trips and the 10-80 Hz error peak. The gate before trusting 'tune sim'.

| name | kind | default | description |
|---|---|---|---|
| `SESSION` | argument |  | A session run dir with servo runs |
| `--plan` | path | examples/tune_servo.json | For the plant and gains |
| `--select` | text |  | Only runs whose path has this |
| `--every` | integer | 1 | Every Nth run only |

### tune hw<a id="tune-hw"></a>

```
uv run janus-motus tune hw PLAN [OPTIONS]
```

Tune SERVO_PID1 on the stage (moves it), from a 'tune sim' result: the rig gains first measured on the tracking references (the score's baseline), then small guarded steps inside an envelope around the sim best, each candidate vetted in simulation first, the rig gains restored and read back after every trial; the motors killed at the end however it ends.

| name | kind | default | description |
|---|---|---|---|
| `PLAN` | argument |  | The tune plan the sim run used |
| `--from` | path, required |  | A 'tune sim' run directory (its best.json) |
| `--resume` | path |  | Continue a 'tune hw' run directory |
| `--arm` / `--no-arm` | flag | --arm | Arm the motors first and re-arm after a trip (as 'session'); --no-arm: they must be armed already, and a trip stops the tune |
| `--leave-armed` | flag | off | Leave the motors armed at the end |
| `--yes` | flag | off | Skip the confirmation |
| `--baseline` | path |  | Score against this baseline.json (or a 'tune hw' run holding one) instead of measuring the rig gains first |
| `--baseline-only` | flag | off | Measure the rig gains' baseline (baseline.json) and stop |

### tune mode-id<a id="tune-mode-id"></a>

```
uv run janus-motus tune mode-id PLAN [OPTIONS]
```

A lightly damped mode measured on the stage: its pole open loop and under known gains give its true damping and residue on the plan's axis. Prints the plan's plant_modes entry; edits nothing.

| name | kind | default | description |
|---|---|---|---|
| `PLAN` | argument |  | Tune plan: plant, axis (pid_axis) |
| `--open` | path, required |  | An idle capture with the mode ringing (e.g. a session's floor_end_idle.h5) |
| `--closed` | path, required |  | Closed-loop run dirs (nn_run.h5) under --gains |
| `--gains` | path, required |  | The gains the closed runs used: a gains TOML ([pid.gains], e.g. a tune run's gains.toml) |
| `--near` | float, required |  | The model mode's Hz |
| `--band` | <float float>, required |  | Band-pass around the ringing, Hz (lo hi) |

### tune rescore<a id="tune-rescore"></a>

```
uv run janus-motus tune rescore RUN [OPTIONS]
```

Rescore a 'tune hw' run's stage trials against another baseline (no hardware): the ranking under both, written to <run>/rescore.md.

| name | kind | default | description |
|---|---|---|---|
| `RUN` | argument |  | A 'tune hw' run directory |
| `--baseline` | path, required |  | A baseline.json, or a 'tune hw' run holding one (--baseline-only) |

### tune sim<a id="tune-sim"></a>

```
uv run janus-motus tune sim PLAN [OPTIONS]
```

Tune SERVO_PID1's gains on the simulated stage: TuRBO, one seed per process. Writes the evaluations, a summary against the rig gains and a [pid.gains] snippet. No hardware; the rig is not edited.

| name | kind | default | description |
|---|---|---|---|
| `PLAN` | argument |  | A tune plan, e.g. examples/tune_servo.json |
| `--objective` | text |  | tracking, tripping or blend (default: the plan's). A preset given here replaces the plan's whole objective, its weights, ceiling_db and floor_nm included |
| `--seeds` | integer |  | Default: the plan's |
| `--budget` | integer |  | Evaluations per seed (default: the plan's) |
| `--jobs` | integer |  | Processes (default: CPUs) |

## unpack<a id="unpack"></a>

```
uv run janus-motus unpack EXPORT_DIR DEST
```

Verify and extract an export (the same as its unpack.py).

| name | kind | default | description |
|---|---|---|---|
| `EXPORT_DIR` | argument |  | A folder 'export' wrote |
| `DEST` | argument |  | Where to extract |
