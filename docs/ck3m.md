# The CK3M

This page describes the [CK3M](glossary.md#ck3m) motion controller in the [rig](glossary.md#rig), the configuration file janus uses to reach it, every `ck3m` subcommand, and the locked project janus deploys to it. Option tables for each command are in the generated [CLI reference](cli.md#ck3m-status).

## What the CK3M does in this rig

The CK3M is an Omron controller built on the [Power PMAC](glossary.md#power-pmac) motion-control platform. In this rig it does not run any control law of its own. It sits between the [PandA](glossary.md#panda) and the [amplifiers](glossary.md#amplifier):

```
PandA OUTENC1..3  --serial encoder link-->  CK3M  --DAC-->  amplifier x, y, z  -->  stage
```

- The PandA writes each [axis](glossary.md#axis)'s [command](glossary.md#command) to one of its [OUTENC](glossary.md#outenc) outputs, which emulate a position encoder.
- The CK3M reads each OUTENC as if it were an [encoder](glossary.md#encoder) on one of its serial encoder channels.
- For each axis, one CK3M [motor](glossary.md#motor-ck3m) (a Power PMAC servo channel: an input, a control algorithm and an output) passes that value to the axis's [DAC](glossary.md#dac) output, which drives the amplifier.

The control algorithm on each motor is a small custom servo routine called `user_p_ctrl`, compiled into the project as a kernel module. On every servo cycle it computes:

```
output = Servo.Kp * ActPos     (clamped to +/- MaxDac)
output = 0                     when the motor's loop is open
```

`ActPos` is the motor's position as read from its OUTENC, and `Servo.Kp` is a [proportional](glossary.md#proportional) [gain](glossary.md#gain). With `Kp = 1` the output equals the input: the routine is a 1x [pass-through](glossary.md#pass-through), and the CK3M simply relays each PandA command to its amplifier. All control (PID, LQR, NN controllers) happens on the PandA. See [architecture.md](architecture.md) for the wider picture.

The pass-through runs once per servo cycle, so the CK3M's [servo rate](glossary.md#servo-rate) is the fastest rate at which anything janus plays can reach the stage. The locked project sets a 20 kHz phase clock with a servo clock divider of 0 (servo at 20 kHz) and a real-time interrupt at half that.

Two terms used throughout this page:

- To **[kill](glossary.md#kill)** a motor (gpascii command `#<n>k`) opens its loop and drops its amplifier enable. The pass-through then outputs nothing. On the spring-loaded [flexure](glossary.md#flexure) stage a killed axis relaxes to its [rest](glossary.md#rest) position.
- To **[arm](glossary.md#arm)** a motor (gpascii command `#<n>j/`) closes its loop where it stands and enables its amplifier. From that cycle on, the amplifier receives `Kp * ActPos`, that is whatever the PandA's OUTENC is carrying.

Because arming immediately sends the current OUTENC value to the amplifier, janus refuses to arm unless that value is near zero (see [arm](#arm)).

## Connectivity

### SSH and gpascii

janus talks to the CK3M over SSH. Every connection runs `ssh` as a subprocess (no Python SSH library) with these options:

| Option | Purpose |
|---|---|
| `-T` | No terminal. |
| `-p <port>` | The configured port. |
| `BatchMode=yes` | Key login only. ssh never prompts for a password, so a missing or rejected key fails at once instead of hanging. |
| `StrictHostKeyChecking=accept-new` | The first contact records the CK3M's host key. A changed host key is refused. |
| `ConnectTimeout=<timeout_s>` | Rounded to whole seconds, at least 1. |
| `ServerAliveInterval=5` | Detects a dead link. |
| `-i <key>`, `IdentitiesOnly=yes` | Only when `key` is set: use that key and no other. |
| `PubkeyAcceptedAlgorithms=+ssh-rsa` | Only when `legacy_rsa = true` (see below). |

Reads, kills, arms and servo-rate changes go through `gpascii`, the Power PMAC's text command interpreter. janus starts it as `gpascii -2` on the CK3M, waits for its banner (`STDIN Open for ASCII Input`), then writes one line per query. Each query is a Power PMAC data-structure element name such as `Motor[1].Servo.Kp`, and gpascii answers `name=value`. Values can be decimal numbers, `$`-prefixed hexadecimal numbers, or addresses (for example `EncTable[1].a`). A line gpascii refuses comes back with its error message (`error #<n>: ...`) rather than stopping the read.

One gpascii session stays open for `watch`, `gui`, `status`, `kill`, `arm` and `servo-rate`, so each poll costs one round trip rather than a new SSH login. `survey` and `deploy` additionally run fixed shell commands over SSH (see [The read-only allowlist](#the-read-only-allowlist)).

If the configured key file does not exist on the local machine, janus says so before running ssh (ssh itself would only report "Permission denied"). A rebuilt development container that has lost `~/.ssh` is the usual cause. Run [`ck3m pair`](#pair) to make and install a new key.

### Legacy RSA and OpenSSH constraints

The CK3M runs an old OpenSSH server (6.0). This has three consequences:

- The key must be RSA. The server cannot accept ed25519 keys.
- The server only verifies SHA-1 `ssh-rsa` signatures, which OpenSSH 8.8 and later clients no longer offer by default. `legacy_rsa = true` adds `ssh-rsa` back to the accepted public-key algorithms for these connections only.
- The option that does this changed name in OpenSSH 8.5 (`PubkeyAcceptedKeyTypes` before, `PubkeyAcceptedAlgorithms` after), and each version refuses the other's name. janus runs `ssh -V` once and picks the name the local client understands.

The server's `StrictModes` setting also refuses key login while `/root` is group- or world-writable, so `/root` must be mode 755.

### How the key persists across reboots

On the CK3M, `/root` is a RAM layer over a read-only SD card. Anything written there, including `/root/.ssh/authorized_keys` and the 755 permission on `/root`, is lost at every reboot.

The locked project solves this. Its `Configuration/pp_startup.txt` runs `Configuration/janus_boot.sh` after every project load, which happens at every boot. The script:

1. creates `/root/.ssh` if needed,
2. appends the public key held in the project's `Configuration/janus_authorized_keys` to `/root/.ssh/authorized_keys`, unless it is already there,
3. sets `/root/.ssh` to 700, `authorized_keys` to 600 and `/root` to 755.

[`ck3m pair`](#pair) writes the current public key into `janus_authorized_keys` in the local copy of the project. The key only survives a reboot once that project has been deployed with [`ck3m deploy`](#deploy).

## The CK3M config file

A CK3M config is a TOML file. `examples/ck3m.toml` is the example. Other configs (experiment, profile, campaign, travel, session, NN run and suite configs) name it with a `"ck3m"` key holding its path, relative to that JSON config (see [configs.md](configs.md)).

| Field | Type | Default | Meaning |
|---|---|---|---|
| `name` | string | required | A label, shown in messages and the GUI title. |
| `host` | string | required | The CK3M's address, e.g. `<ck3m-address>`. |
| `port` | integer | `22` | SSH port. |
| `user` | string | `"root"` | SSH user. |
| `key` | path | none | Private key file. `~` expands. A relative path is relative to the TOML file. Its public half must be in the CK3M's `/root/.ssh/authorized_keys`. Required by `ck3m pair`. |
| `legacy_rsa` | bool | `false` | Re-enable SHA-1 `ssh-rsa` signatures (needed for this CK3M's old server). |
| `gpascii` | string | `"gpascii"` | The interpreter's command on the CK3M. Use the full path (for example `/opt/ppmac/gpascii/gpascii`) if it is not on the user's `PATH`. |
| `timeout_s` | float | `5.0` | How long to wait for any answer, and the SSH connect timeout. Must be positive. |
| `poll_hz` | float | `5.0` | Default poll rate for `watch` and `gui`. Each poll is one round trip. Must be positive. |
| `motors` | list of int | `[]` | The motors janus acts on: `status`, `kill`, `arm` and `servo-rate` use only these, and a run's trip kill kills all of them. |
| `clock_gate` | int | `0` | The `Gate3[...]` index that is the clock master (its `PhaseFreq` and `ServoClockDiv` set the servo rate). |
| `rti_max_hz` | float | `10000` | The fastest the real-time interrupt (which runs PLC and motion programs) may run. `servo-rate` keeps it at or under this. |
| `max_reclose_output` | float | `100` | The largest output, in DAC counts, a motor may give the instant its loop is closed (`Servo.Kp * ActPos`). Used by `arm` and `servo-rate`. |
| `axis_motors` | table | `{}` | Which motor passes each rig axis's command to its amplifier, e.g. `{ x = 1, y = 2, z = 3 }`. Used by the pre-run checks and by `arm` to find each motor's PandA output and encoder. |
| `[watch]` | table of lists | `{}` | Named groups of elements for `read`, `watch` and `gui` (`--group <name>`). Every name is checked by the read-only allowlist when the file loads, so a group cannot hold a command. |

The example's watch groups are `clocks` (phase frequency, servo divider and period, serial encoder control), `servo` (motor 1's control address, gains, DAC limit and encoder pointers) and `passthrough` (what each OUTENC reads as, each motor's `ServoOut` and amplifier enable).

## The read-only allowlist

janus can change very little on the CK3M, and what it can change is enforced in code, not by convention. A wrong line sent to gpascii could reconfigure a motor, start a motion program or reboot the controller, and on this rig a motor that is armed wrongly drives an amplifier. So every line is checked before anything is sent, and a single bad line stops the whole request with nothing sent.

**Queries (`check_query`).** Every line sent by a read must be one of:

- a data-structure element: dotted segments, each optionally indexed, with at least one dot (`Motor[1].Servo.Kp`, `Gate3[0].PhaseFreq`, `CK3WECS[1].Chan[0].SerialEncDataA`). A bare word such as `save` or `reboot` never matches.
- a numbered P, M, Q or L variable (`P100`).

Anything else is refused: assignments, online commands, and also arrays or function-call syntax (`name(n)`), because that is also how a C function is called from script.

**Statements (`check_statement`).** The only lines janus will ever write to gpascii are:

| Statement | Effect |
|---|---|
| `Gate3[<g>].ServoClockDiv=<d>` | Servo clock divider. |
| `Sys.ServoPeriod=<ms>` | The servo period the software uses. |
| `Sys.RtIntPeriod=<r>` | Real-time interrupt divider. |
| `#<n>k` | Kill one motor. |
| `#<n>j/` | Close one motor's loop where it stands (arm). |
| `save` | Save the active configuration to flash. |

Each statement is sent on its own, followed by a read of `Sys.MaxMotors` whose answer marks that the statement has been taken. If gpascii reports an error for a statement, janus stops there and raises an error naming it. Statements after it are not sent. `save` is given 60 s to complete.

**Shell commands.** `survey` and `deploy` also run shell commands over SSH. These are fixed strings in the source (`SHELL_READS` in `ck3m_survey.py`, `commands()` in `ck3m_deploy.py`) with nothing interpolated from user input. The survey's commands only read (`ls`, `cat`, `find`, `md5sum`, `mount`, `ps` and similar). The deploy's commands are listed in [Deploy steps](#deploy-steps), and `ck3m deploy --dry-run` prints them. `pair` runs one fixed install script over a password login.

## Commands

All commands take the CK3M config TOML as their first argument.

| Command | Changes the CK3M? | Asks first? |
|---|---|---|
| [`status`](#status) | No | No |
| [`read`](#read) | No | No |
| [`watch`](#watch) | No | No |
| [`gui`](#gui) | No | No |
| [`survey`](#survey) | No | No |
| [`verify`](#verify) | No | No |
| [`arm`](#arm) | Closes motor loops | Yes, unless `--yes` |
| [`kill`](#kill) | Opens motor loops | No (always allowed) |
| [`servo-rate`](#servo-rate) | Clock settings, optionally saved to flash | Yes, unless `--yes` |
| [`deploy`](#deploy) | Replaces the project, then flash | Before writing flash, unless `--yes` |
| [`pair`](#pair) | Installs an SSH key | ssh asks for the CK3M password |

`deploy`, `pair` and `servo-rate --save` change what the CK3M does after a reboot. Run them only with the approval of whoever is responsible for the controller.

### status

```
uv run janus-motus ck3m status examples/ck3m.toml
uv run janus-motus ck3m status examples/ck3m.toml --motor 1
```

Reads, for each configured motor (or each `--motor`, repeatable, which must be in `motors`), its `ClosedLoop`, `AmpEna`, `AmpFault`, `ServoOut`, `ActPos` and `Servo.Kp`, and prints one line per motor:

```
Motor[1] running: loop yes, amp yes, fault no, ServoOut 0, ActPos 0, Kp 1
```

The state is `running` (loop closed and amplifier enabled), `killed` (both off) or `partial`. Use it before and after a run to see whether the motors are armed. Queries only. [Options](cli.md#ck3m-status).

### read

```
uv run janus-motus ck3m read examples/ck3m.toml "Motor[1].Servo.Kp"
uv run janus-motus ck3m read examples/ck3m.toml --group clocks
uv run janus-motus ck3m read examples/ck3m.toml --group servo "Motor[2].Servo.Kp"
```

Reads the named elements and/or a `[watch]` group once and prints `name  value` per line, or `name  ! <error>` for a line gpascii refused. Every name is checked against the allowlist before connecting. At least one name or `--group` is required. [Options](cli.md#ck3m-read).

### watch

```
uv run janus-motus ck3m watch examples/ck3m.toml --group passthrough
uv run janus-motus ck3m watch examples/ck3m.toml --group passthrough --hz 2
```

Like `read`, but polls over one open session and redraws the block in place until Ctrl-C. `--hz` overrides `poll_hz`. Useful for watching the pass-through outputs while a run plays. [Options](cli.md#ck3m-watch).

### gui

```
uv run --extra gui janus-motus ck3m gui examples/ck3m.toml
uv run --extra gui janus-motus ck3m gui examples/ck3m.toml --group passthrough
```

A desktop window (needs the `gui` extra, see [installation.md](installation.md)) with a table of element values and a rolling plot of the ones whose "Plot" box is ticked. With no names or group on the command line, a drop-down chooses `(all)` or any `[watch]` group. The poll rate is adjustable (0.1 to 50 Hz, starting at `poll_hz`), and there are Pause and Clear plot buttons. Up to 3000 points per element are kept. If the session drops, the window shows the error and reconnects every 2 s. Queries only. [Options](cli.md#ck3m-gui).

### survey

```
uv run janus-motus ck3m survey examples/ck3m.toml --out build/ck3m-survey.md
```

A read-only inventory of the controller, written as Markdown to `--out` or printed. It runs the fixed shell reads (kernel, the project directory and files, the servo kernel module and its md5, loaded modules, `pp_proj.ini`, the startup and disable scripts, the global include files, the project load log, mounts and free space, available tools, SSH and `sshd_config` settings, boot scripts, processes, flash storage, the `powerpmac` boot script, kernel headers and the root shell history), then reads the clock, motor, encoder table and serial encoder elements for each configured motor (motors 1 to 3 if none are configured). Each section shows the command and its output, with the exit code if it failed.

Use it to understand an unfamiliar or changed controller before deploying anything. The output can contain the controller's shell history, so review it before sharing. [Options](cli.md#ck3m-survey).

### verify

```
uv run janus-motus ck3m verify examples/ck3m.toml
uv run janus-motus ck3m verify examples/ck3m.toml --expected path/to/expected.toml
```

Checks that the CK3M runs the locked project: reads every element listed in the project's `expected.toml` (by default `ck3m/passthrough/expected.toml`) and compares each with the expected value. Prints `All <n> elements as <file> expects.` and exits 0, or lists each difference and exits 1. Queries only. See [expected.toml](#expectedtoml) for the comparison rules.

Run it after a deploy, after a power cycle, and whenever the rig behaves unexpectedly. `arm` and every `--arm` option run the same check. [Options](cli.md#ck3m-verify).

### arm

```
uv run janus-motus ck3m arm examples/ck3m.toml --rig examples/rig.toml --motor 1
uv run janus-motus ck3m arm examples/ck3m.toml --rig examples/rig.toml --all
```

Closes the loops of the named motors (`--motor`, repeatable) or of all configured motors (`--all`, exclusive with `--motor`). It asks for confirmation unless `--yes`. Then it checks, and sends nothing if any check fails:

1. **The locked project.** Every element in `expected.toml` (`--expected`) matches, as `verify` checks.
2. **No amplifier fault** on any motor (`Motor[n].AmpFault`).
3. **Kp is 1**, so the motor is the 1x pass-through.
4. **A small output on closing.** `|Servo.Kp * ActPos|` is at most `max_reclose_output`.
5. **The PandA side, per motor.** The motor must be tied to a rig axis in `axis_motors`. That axis must have a command output (`dac`) in the [rig file](rig.md) (`--rig`). That output's source selector on the PandA (a [mux](glossary.md#mux) field such as `OUTENC1.VAL`) must read `ZERO`, or name a source currently carrying no more than `max_reclose_output`. The axis's encoder block (for example an [INENC](glossary.md#inenc)) must report `HEALTH` `OK`.

If all pass it sends `#<n>j/` for each motor and reads them back, failing if any is not running. It prints each motor's status line, then `Armed: Motor ...`, or the list of problems and `Not armed: nothing was sent.` [Options](cli.md#ck3m-arm).

Commands that drive the stage (`profile`, `campaign`, `travel`, `drive`, `nn run`, `nn suite`) take `--arm` to do the same before driving, for the motors behind the axes they will drive that are not already running. `session` arms by default (`--no-arm` to require motors already armed). See [closed-loop.md](closed-loop.md) and [safety.md](safety.md).

### kill

```
uv run janus-motus ck3m kill examples/ck3m.toml
uv run janus-motus ck3m kill examples/ck3m.toml --motor 2
```

Sends `#<n>k` to every configured motor (or each `--motor`), then reads each back and fails if any still reads closed or enabled. It is never refused and does not ask. Use it after a run, before touching the PandA's output wiring, and whenever something looks wrong. [Options](cli.md#ck3m-kill).

The same kill runs automatically during guarded runs. Commands that run under a [watchdog](glossary.md#watchdog) (`session`, `tune hw`, `nn run`, `nn suite`, and `drive --lqr`) hold a gpascii session open through the run, so a [trip](glossary.md#trip) kills every configured motor with one write, independently of the PandA. `session` also kills the motors when it ends, however it ends, unless `--leave-armed`. If that final kill fails it prints the `ck3m kill` command to run by hand.

### servo-rate

```
uv run janus-motus ck3m servo-rate examples/ck3m.toml 20000 --dry-run
uv run janus-motus ck3m servo-rate examples/ck3m.toml 20000
uv run janus-motus ck3m servo-rate examples/ck3m.toml 20000 --save
```

Sets the servo rate the pass-through runs at. The servo rate is the phase clock divided by a whole number: `servo = PhaseFreq / (ServoClockDiv + 1)`. The command:

1. reads the clocks, the servo overrun counters, five samples of the measured servo interval (`Sys.ServoDeltaTime`) and each configured motor's state;
2. plans the change, and refuses (sending nothing) if the requested rate is not within 0.5 % of the phase clock divided by a whole number (listing the rates that are possible), if no `motors` are configured, or if any running motor would output more than `max_reclose_output` the moment it restarts;
3. prints the plan (current and new servo and real-time interrupt rates, what happens to each motor, the exact statements) and asks to confirm unless `--yes` (with `--dry-run` it prints and stops, though it still connects to read the current state);
4. sends, one at a time: `#<n>k` for each running motor, the real-time interrupt divider (first when it is increasing, last when it is decreasing, so the interrupt never exceeds `rti_max_hz`), `ServoClockDiv` and `Sys.ServoPeriod`, `#<n>j/` for each motor that was running, and `save` only with `--save`;
5. waits 0.5 s, reads everything again and checks the divider, period and interrupt divider are as planned, the measured servo interval is within 5 % of the planned one, the overrun counters have not grown, and each restarted motor is running. Problems are printed and the exit code is 1.

If a statement is refused, the error lists what was sent before it and which motors were left stopped. If the rate is already as requested, nothing is sent (except `save` with `--save`). Without `--save` a CK3M reset restores the saved rate. The locked project already sets the servo rate in its own files, so `--save` is rarely needed. [Options](cli.md#ck3m-servo-rate).

The commands that drive the stage check the servo rate first: it must be at least the open-loop command rate, and each driven axis's motor must be running with `Servo.Kp = 1`.

### deploy

```
uv run janus-motus ck3m deploy examples/ck3m.toml --dry-run
uv run janus-motus ck3m deploy examples/ck3m.toml
```

Deploys a Power PMAC project to the CK3M and locks it on flash. By default it deploys `ck3m/passthrough/Project` and checks it against `ck3m/passthrough/expected.toml` (`--project`, `--expected`). See [The locked project](#the-locked-project). `--dry-run` prints the shell command of every step without connecting. `--yes` copies to flash without asking, once every check has passed. [Options](cli.md#ck3m-deploy).

### pair

```
uv run janus-motus ck3m pair examples/ck3m.toml
```

Sets up key login when the key is missing or new:

1. If the file named by `key` does not exist, makes a new 3072-bit RSA key there (no passphrase, comment `janus-motus`). An existing key is used as it is.
2. Installs the public key on the CK3M over a password login. ssh prompts for the password on the terminal, so janus never sees it. The install script removes any earlier line whose comment is `janus-motus`, keeps every other key, and sets `/root/.ssh` to 700, `authorized_keys` to 600 and `/root` to 755.
3. Checks key login works by reading `Sys.ServoPeriod`.
4. Writes the public key (only) into the project's `Configuration/janus_authorized_keys` (default project `ck3m/passthrough`, `--project`).

Until the project is deployed again, a CK3M reboot loses the key. `pair` ends by printing the `ck3m deploy` command to run. [Options](cli.md#ck3m-pair).

## The locked project

### What "locked" means

The CK3M's behaviour is set by its Power PMAC project: a directory of script, configuration and compiled C files that the firmware loads at boot. The project janus uses lives in the repository at `ck3m/passthrough/Project`. It configures:

- the clocks (20 kHz phase and servo, real-time interrupt divider 1),
- the serial encoder channels that read OUTENC1 to OUTENC3,
- motors 1, 2 and 3 for axes x, y and z, each using `user_p_ctrl` with `Kp = 1` and no other gains, `MaxDac` 3932, an encoder table with scale factor 1, and `PowerOnMode = 0` so the motors stay killed after power-on,
- the boot script that restores janus's SSH key.

"Locked" means the CK3M runs exactly this project, from flash, after every boot, and every element the project sets reads back as expected. `ck3m verify` is the test of that.

### expected.toml

`ck3m/passthrough/expected.toml` lists, under `[elements]`, every element the project sets and the value the CK3M must report for it. Each entry is either a plain value or a table:

| Form | Meaning |
|---|---|
| `"Motor[1].Servo.Kp" = 1` | Must equal this number exactly. |
| `"Motor[1].pEnc" = "EncTable[1].a"` | Text (addresses), compared ignoring case. A `$`-prefixed hex string compares as a number. |
| `{ value = 20000, tolerance = 1.0 }` | A number within `tolerance` (default 0). |
| `{ not = "$0" }` | Anything except this value (used to check that a custom servo routine address is loaded). |
| `{ value = "$2110A0", ignore_bits = "$400" }` | Compared after clearing these bits from the value read (for status bits the hardware toggles). |

A value that cannot be read is reported as a problem, as is a missing answer. To deploy a different project, give it its own `expected.toml` and pass both `--project` and `--expected`.

### How the CK3M keeps a project

The CK3M runs its project from `/var/ftp/usrflash` (RAM), which is copied at boot from `/opt/ppmac/usrflash` (flash, mounted read-only). The loader (`projpp`) loads `pp_save.cfg` and then every file `pp_proj.ini` lists, so the project's own include files decide the state after every boot.

janus does not use the gpascii `save` command to persist the project, because `save` would rewrite `pp_save.cfg` from the live state, including leftovers of the previous project. Instead it copies the project to flash itself.

One more detail matters. At boot the firmware compares the hardware it detects with the `[PMAC_HARDWARE]` section of the project's last load log (`Project/Log/pp_proj.log`). If that section is missing, the firmware treats it as a hardware change, loads factory defaults and deletes the RAM copy's `pp_save.cfg`. A log written only by `projpp` has no such section. So deploy copies the section from the running project's log before replacing it, and writes it at the head of the log on flash.

### Deploy steps

Each step stops the deploy if it fails, with `Deploy stopped: <reason>`.

1. **Backup.** Archives the flash copy (`/opt/ppmac/usrflash`) to a local tar file in `build/ck3m/backups/usrflash-<YYYYmmdd-HHMMSS>.tar`, and checks it reads back.
2. **Kill.** Sends `#1k`, `#2k`, `#3k` and checks `Motor[1..3].ClosedLoop` all read 0.
3. **Upload and md5.** Sends the project as a tar archive to `/var/ftp/usrflash/Project.janus-new` and checks every file's md5 there against the local files.
4. **Swap (RAM only).** Saves the running project's `[PMAC_HARDWARE]` record (refusing to continue if it has none), then replaces `/var/ftp/usrflash/Project` with the upload.
5. **Load.** Runs `projpp -l` and checks `pp_proj.log` reports a successful load and no errors.
6. **Verify.** Checks every element in `expected.toml`, as `ck3m verify` does.
7. **Save to flash (after confirmation).** Remounts `/opt` read-write, keeps a copy of the pre-janus flash project at `/opt/ppmac/usrflash.janus-prev` (made once, never replaced), copies the project to flash with the hardware record at the head of its log, remounts read-only, and checks the md5s and the hardware record on flash.

Until step 7 nothing on flash changes: if anything fails earlier, a reboot brings the old project back. If step 7 is declined, the project runs until the next reboot only.

After a successful deploy janus prints the command to prove the lock (power-cycle the CK3M, then `ck3m verify`) and the shell command that restores the pre-janus project from `usrflash.janus-prev` (run on the CK3M, then reboot).

### Motors stay killed

Deploy kills the motors in step 2 and does not re-arm them. The project sets `PowerOnMode = 0`, so after a boot the motors also start killed. Nothing reaches the amplifiers until someone arms the motors with [`ck3m arm`](#arm) or a run's `--arm`, which only happens after the PandA's command outputs are confirmed idle.

## A typical sequence

Once per machine (or after a lost key), then deploy and prove the lock:

```
uv run janus-motus ck3m pair   examples/ck3m.toml
uv run janus-motus ck3m deploy examples/ck3m.toml --dry-run    # review the commands
uv run janus-motus ck3m deploy examples/ck3m.toml
# power-cycle the CK3M
uv run janus-motus ck3m verify examples/ck3m.toml
```

Before and after each run:

```
uv run janus-motus ck3m status examples/ck3m.toml
uv run janus-motus ck3m arm    examples/ck3m.toml --rig examples/rig.toml --all
# ... run (or let the run arm with --arm) ...
uv run janus-motus ck3m kill   examples/ck3m.toml
```

While a run plays, `ck3m watch --group passthrough` or `ck3m gui` shows what each OUTENC carries and what goes out to each amplifier.
