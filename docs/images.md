# PandA images: build, flash and check

This page explains how janus builds the [image](glossary.md#image) that runs on the [PandA](glossary.md#panda), how it puts that image on the board, how it checks the result, and how the board files that describe each image are kept. The option tables for every command are in [cli.md](cli.md#image-steps). The rig file that points at a board file is described in [rig.md](rig.md).

## What a PandA image is

The PandA is a box built around a Xilinx Zynq chip: an [FPGA](glossary.md#fpga) (programmable logic) next to an ARM processor that runs Linux. An image is everything the PandA needs to run one particular design:

- the [bitstream](glossary.md#bitstream) (`panda_top.bin`): the compiled FPGA configuration, which defines the hardware logic, including janus's controllers,
- `config_d`: three text files written by the build that tell the PandA server (the program on the ARM side that answers TCP queries) what the bitstream contains,
- the [rootfs](glossary.md#rootfs) (`rootfs.squashfs`): the compressed Linux root filesystem the PandA boots. It contains the server, the kernel module and the FPGA app package (bitstream and `config_d`). The bitstream is loaded when the server starts.

Inside the FPGA the design is made of [blocks](glossary.md#block). Each block has [fields](glossary.md#field): parameters you write (such as gains), [mux](glossary.md#mux) inputs that select which signal feeds the block, and outputs other blocks can use. Every block type has a register base: a fixed number that addresses its registers. The server and other software find a block by its base, so a block that moves to a different base breaks anything that addresses it directly.

The three `config_d` files are:

| File | Content |
|---|---|
| `config` | Every block, how many instances it has, and each field with its type (and, for scaled values, the scale of one register step) |
| `registers` | The register base of every block |
| `description` | A one-line description of every block and field |

### The controller blocks in janus's image

janus's image, the app `pandabox-lqr`, adds three controller blocks to the standard PandA soft blocks ([PGEN](glossary.md#pgen), [PCAP](glossary.md#pcap), DIV, FILTER, LUT, PCOMP, PULSE, SEQ, SRGATE, and the encoder and I/O blocks):

| Block | Module | Base | What it is |
|---|---|---|---|
| `LQR` | `lqr` | 22 | A state-feedback [LQR](glossary.md#lqr) controller with a gain bridge to the server and an export of its state to processor memory |
| `SERVO_PID` | `servo_pid` | 23 | A three-axis [PID](glossary.md#pid) controller with [feedforward](glossary.md#feedforward) |
| `NN` | `nn` | 24 | The [NN controller](glossary.md#nn-controller): an [MLP](glossary.md#mlp) evaluated in [fixed point](glossary.md#fixed-point), with weights built into the bitstream |

The bases are recorded under `[bases]` in `fpga/build.toml`, and `image check` refuses an app that moves any of them.

The repository also keeps a fourth module, `brett_pid` (the reference PID, the PID the rewritten SERVO_PID is compared against). The current app leaves it out because the image did not meet timing with it. It is still staged and compiled by `image check`, and older images (the `0.1.x` series) carried it as block `PID` at base 23.

The controller logic itself is VHDL (the hardware description language the FPGA tools compile) from the sibling repository vhdl-panda-motion-controllers. The PandA framework that turns modules and an app into a bitstream is panda-fpga (PandABlocks-FPGA, as forked in the panda-bridge repository).

## Repository layout

| Path | In git | What it is |
|---|---|---|
| `fpga/build.toml` | yes | The build settings: app name, `version`, the framework pin, tool locations, Yocto caches, the PandA's address and ssh user, the expected block bases, Vivado directives |
| `fpga/apps/<app>.app.ini` | yes | The app: which blocks the image has and how many of each. Blocks get their bases in the order they appear |
| `fpga/modules/<module>/` | yes | janus's PandA modules (`lqr`, `servo_pid`, `nn`, `brett_pid`): each a `<module>.block.ini` (the block's fields) and an `hdl/` directory of VHDL |
| `fpga/sources.toml` | yes | Which upstream file each module file is copied from, and the edits ("overrides") applied to the copies |
| `fpga/SYNCED` | yes | The upstream commit the modules were last synced from, and whether that checkout had local changes |
| `fpga/sim/unisim/` | yes | Simulation models of Xilinx primitives, used only by the compile check in `image check` |
| `nn/controllers/<name>/` | yes | Trained networks that can be built into the NN block (see [Choosing the network](#choosing-the-network)) |
| `image/meta-janus/` | yes | janus's Yocto layer: the FPGA app package, the server and kernel module versions, kernel and real-time tweaks, `boot.bin` and the device tree |
| `image/kas-container` | yes | The kas container wrapper used to run the Yocto build |
| `boards/<image>/` | yes | One [board file](glossary.md#board-file) per flashed image: a copy of its `config_d` |
| `build/` | no (gitignored) | Everything built: see below |

Yocto is the build system that produces embedded Linux root filesystems, and kas is a tool that runs a Yocto build from a single YAML description, here inside a container.

### The build directory

`build/` is shared by the machine running janus's container and the build host (see [Where each step runs](#where-each-step-runs)). Both mount the same checkout, possibly at different paths, so janus keeps every path relative to the checkout.

| Path | Written by | Content |
|---|---|---|
| `build/framework/` | `image stage` | The framework repository at its pinned commit, with janus's modules, app and network laid over its `panda-fpga` subdirectory |
| `build/framework-venv-<host>-<uid>/` | `image check`, `image fpga`, `image rootfs` | The framework's own Python environment, one per machine and user (it never shares janus's environment) |
| `build/stage.toml` | `image stage` | What is staged: framework commit, network, app, version, modules |
| `build/check/app/` | `image check` | The generated app, including `config_d` |
| `build/check/ghdl/` | `image check` | The GHDL compile work directory |
| `build/vivado/` | `image fpga` | The Vivado project and its reports |
| `build/yocto/` | `image rootfs` | `kas.yml` and the Yocto work tree (with a copy of `meta-janus`) |
| `build/images/<version>/` | several | Everything kept for one version (below) |

Contents of `build/images/<version>/`:

| File | Written by |
|---|---|
| `panda_top.bin`, `config_d/` | `image fpga` (only if timing is met) |
| `fpga.toml` | `image fpga`: `version`, `wns_ns` (worst negative slack, see below) and `nn` (the network built in) |
| `fpga.log`, `fpga.prev.log` | `image fpga`: the Vivado build log, and the previous run's log |
| `timing.csv`, `timing.tcl`, `timing.log`, `utilisation.rpt` | `image timing` |
| `rootfs.squashfs`, `rootfs.squashfs.md5`, `rootfs.log` | `image rootfs` |

### The version and how it propagates

`version` in `fpga/build.toml` names the next image. Bump it for every new bitstream. It is used as:

- the bitstream's `GIT_VERSION`, passed to the framework's `make`. The PandA reports it in its `*IDN?` reply (`FPGA: <version> ...`), which is how `image verify` proves the new image is the one running,
- the output directory `build/images/<version>/` for `fpga`, `timing`, `rootfs`, and the default for `flash --version` and `verify --version`,
- the name `<app>-<version>` given to the generated board in `image check` and `image verify`, and the board name `image steps` suggests for `board import`,
- a line in `build/stage.toml`.

The app name (`app`, currently `pandabox-lqr`) selects `fpga/apps/<app>.app.ini` and names the FPGA app package in the rootfs.

## Where each step runs

| Step | Where | Needs |
|---|---|---|
| `steps`, `sync`, `stage`, `check` | Anywhere, normally janus's container | git, uv, network access for the first framework clone. `check` needs GHDL (installed in janus's container) |
| `fpga`, `timing` | The build host | Vivado (the settings script named in `[vivado] settings`), `make` |
| `rootfs` | The build host | podman or docker, the Yocto caches named in `[yocto]`, a bitstream from `fpga` |
| `flash` | Anywhere that reaches the board | Key-based ssh and scp as the `[panda] user` (root) to `[panda] address` |
| `verify` | Anywhere that reaches the board | TCP access to the PandA server |
| `board import`, `board check` | Anywhere. `board check --live` needs access to the PandA | |

The build host needs janus installed in the same checkout (`uv sync`). The build host steps check for their tools first and stop with a message naming what is missing if run in the wrong place.

## The commands, in order of use

`uv run janus-motus image steps` prints the whole procedure with the current version, app and network filled in. `--nn <name>` names the network to show, by default the one recorded in `build/stage.toml` (or `<name>` if nothing is staged).

```
uv run janus-motus image steps
```

### 1. sync: refresh the modules from upstream

```
uv run janus-motus image sync --check
uv run janus-motus image sync
```

`fpga/sources.toml` lists, per module, every file copied from the upstream VHDL repository (vhdl-panda-motion-controllers). A plain string entry `src/x/y.vhd` is copied to `fpga/modules/<module>/hdl/y.vhd`. A table entry `{ from = ..., to = ... }` sets both paths. The upstream checkout's location is `[upstream] path` (relative to the janus checkout), or `--from <path>` overrides it.

After copying, `sync` applies the module's `overrides`: each one is a regular expression `pattern` in a target `file` replaced by `replace`. These pin this image's settings (for example, the LQR's output width and the PID's feedforward kind). An override that matches zero times or more than once is refused, so an upstream change cannot drop a setting silently.

- `--check` changes nothing and lists every file that differs from what sync would write.
- Without `--check`, changed files are written and `fpga/SYNCED` records the upstream commit and whether the upstream checkout had uncommitted changes.
- Files that are listed but missing upstream are reported, and the command exits with an error (and does not update `fpga/SYNCED`).

Files in a module that `sources.toml` does not list are janus's own (the whole of `brett_pid`, for example). `sync` leaves them alone. The `sim` entry is not a module: its files go to `fpga/sim/`.

### 2. Bump the version

Edit `version` in `fpga/build.toml` (see [The version and how it propagates](#the-version-and-how-it-propagates)).

### 3. stage: lay janus over the framework

```
uv run janus-motus image stage --nn v13t-band200
```

`stage`:

1. Refuses a network that is not a directory under `nn/controllers/<name>/hdl`, listing the networks that exist.
2. Clones the framework (`[framework] url`) into `build/framework` on first use, fetches if the pinned commit is not present, then resets it hard to `[framework] commit` and removes untracked files in `[framework] subdir`. This removes the previous overlay.
3. Copies every module in `fpga/modules/` into the framework's `modules/`, and the app file into its `apps/`.
4. Copies the chosen network's `nn_consts.vhd` into the NN module's `hdl/`, and its `.mem` weight files into `hdl/mem/`.
5. Writes `nn_paths.vhd` with an empty weight directory (the build host fills in its own absolute path before Vivado runs).
6. Edits the framework's `common/scripts/build_top.tcl` to add the Vivado directives from `[implementation]` (see below).
7. Writes `build/stage.toml`.

If the upstream VHDL checkout exists, `stage` then runs the equivalent of `sync --check` and prints a warning if the modules are behind upstream, because the build would otherwise use the older code.

#### Vivado implementation directives

`[implementation]` in `fpga/build.toml` sets the Vivado directives for placement (`place`), physical optimisation (`phys_opt`), routing (`route`) and an extra physical optimisation after routing (`post_route_phys_opt`). An empty string keeps Vivado's default, and an empty `post_route_phys_opt` drops that extra step. When a post-route step is set, the route timing warning that the framework would otherwise treat as fatal is lowered to a warning so the post-route pass can run. The timing check after the build still refuses a design that misses timing. `stage` stops if `build_top.tcl` does not contain exactly one bare line for each step it edits, so a framework update cannot silently drop the directives.

#### Choosing the network

Each directory in `nn/controllers/<name>/` is one trained network, exported from the training repository nn-motion-control. The parts the build uses are in `hdl/`:

- `nn_consts.vhd`: the network's sizes and fixed-point formats as VHDL constants,
- `*.mem`: the weights, biases and activation tables, one file per memory (for example one weight file per hardware lane).

The directory also holds an `entry.toml` (what the network is, its axes, [servo rate](glossary.md#servo-rate), the command limits built into it, and its source), the training checkpoint, export records, and `vectors/` (test vectors that a [bit-exact](glossary.md#bit-exact) model must reproduce). The NN block's own code (`fpga/modules/nn`) is the same for every network of the same shape, so switching networks means staging with a different `--nn` and rebuilding. `fpga.toml` in each image directory records which network was built in. See [nn-controllers.md](nn-controllers.md) for adding a network to the library.

### 4. check: everything that can be checked before Vivado

```
uv run janus-motus image check --rig examples/rig.toml
```

A Vivado build takes tens of minutes. `check` finds the most common failures in about a minute, without Vivado:

1. **Generate the app.** It runs the framework's own generator (`common.python.generate_app`, in the framework's locked environment) to produce the app and its `config_d` in `build/check/app/`.
2. **Check the bases.** It reads the generated `registers` file and compares the base of every block in `[bases]` with the expected value. A moved or missing block is a problem.
3. **Compile the HDL.** It compiles every module's VHDL into one library with GHDL (an open-source VHDL simulator), as Vivado will, and elaborates each block's top entity: `lqr_top`, `brett_pid`, `servo_pid` and `nn_block`. (`lqr_block.vhd` is skipped because it uses VHDL-2019 features GHDL does not support here, so the LQR is checked down to `lqr_top`.) A shared package defined twice, or a missing one, shows up here. If GHDL is not installed, that is reported as a problem.
4. **Check the rig.** With `--rig`, it loads the rig file, substitutes the generated board for the rig's own, and lists every field the rig names that the new image lacks (see [board check](#board-check)).

It prints the bases, the compiled tops, and either every problem (exit code 1) or "Ready to build".

### 5. fpga: the bitstream (build host)

```
uv run janus-motus image fpga
uv run janus-motus image fpga --collect-only
```

`fpga` stops if Vivado's settings script or `make` is missing, or nothing has been staged. It then:

1. writes the framework's `CONFIG` file (build directory `build/vivado`, app name, Vivado version and settings script),
2. writes the absolute path of the staged weights into `nn_paths.vhd`,
3. moves any previous `fpga.log` to `fpga.prev.log`, so an old run's errors are never read as this one's,
4. runs `make GIT_VERSION=<version> APP_NAME=<app> carrier_fpga` in the framework tree, logging to `build/images/<version>/fpga.log`,
5. collects the result.

Collecting checks timing first. Timing closure means every signal path in the chip settles within one clock period. Vivado reports the worst negative slack (WNS): the margin, in nanoseconds, of the slowest path. A negative WNS means at least one path is too slow and the logic may compute wrong values. The collect step reads the post-route timing summary and accepts the build only if the summary says all timing constraints are met **and** WNS is zero or more. It also refuses a bitstream older than that timing report. On success it copies `panda_top.bin` and `config_d` into `build/images/<version>/` and writes `fpga.toml`.

`--collect-only` skips the build and collects the last Vivado run, with the same timing checks. It is useful if a run finished but the collect step was interrupted.

### 6. timing: investigate a failed build (build host)

```
uv run janus-motus image timing
uv run janus-motus image timing --depth 4
```

After `fpga` fails on timing, `timing` opens the newest Vivado checkpoint (post-route, otherwise post-place, otherwise post-synthesis) and writes:

- `timing.csv`: every failing path, one per endpoint, with slack, logic levels, start and end,
- `utilisation.rpt`: how much of the chip each block uses, by hierarchy.

It prints the failing endpoints grouped by the first `--depth` levels (default 6) of their hierarchy, worst first (at most 40 groups), with each group's worst slack, path count and maximum logic levels. This shows which module the failing paths are in.

### 7. rootfs: the Linux image (build host)

```
uv run janus-motus image rootfs
```

`rootfs` stops if neither podman nor docker is present, if there is no `panda_top.bin` for the current version, or if either Yocto cache directory (`[yocto] dl_dir`, `sstate_dir`) is missing. It then:

1. copies `image/meta-janus` into the Yocto work directory, and the version's `panda_top.bin` and `config_d` into the layer's FPGA app recipe,
2. writes `build/yocto/kas.yml`, which includes the upstream meta-panda layer at a pinned commit and adds janus's layer,
3. runs `image/kas-container build` with the cache directories and `[yocto] kas_image_version`, logging to `build/images/<version>/rootfs.log`,
4. copies `rootfs.squashfs` into `build/images/<version>/` and writes its md5 checksum to `rootfs.squashfs.md5`.

The first build takes hours. With the shared caches, later builds take minutes.

Only the rootfs changes between images. `boot.bin`, the kernel and the device tree stay on the board's boot partition as they are. `boot.bin` holds only the first-stage boot loader and U-Boot, not a bitstream: the FPGA is configured from the app's `panda_top.bin` in the rootfs when the server starts, which is why a rootfs swap alone changes the running FPGA version that `*IDN?` reports.

### 8. flash: put the image on the board

Flashing replaces the board's operating system and FPGA design. **It needs the operator's approval every time**, and it must not be run while anything is driving the stage.

Before flashing, [kill](glossary.md#kill) the [CK3M](glossary.md#ck3m) motors:

```
uv run janus-motus ck3m kill
```

Reloading the FPGA stops the PandA answering the CK3M's encoder reads, and the CK3M passes the PandA's command outputs to the amplifiers (see [ck3m.md](ck3m.md) and [safety.md](safety.md)).

Then:

```
uv run janus-motus image flash --dry-run
uv run janus-motus image flash
uv run janus-motus image flash --version 0.2.2
```

`--dry-run` prints the three commands without running them. `--version` flashes another built version from `build/images/` (default: `version` in `fpga/build.toml`).

`flash` first checks that `build/images/<version>/rootfs.squashfs` exists and that its md5 matches `rootfs.squashfs.md5`. Then it runs, over ssh and scp to `[panda] user@[panda] address`:

1. **Copy under a new name.** `scp` the image to `/boot/rootfs.squashfs.new`. The running rootfs is not touched.
2. **Check and swap.** One remote command that stops at the first failure:
   - check that the md5 of `/boot/rootfs.squashfs.new` on the board equals the built image's md5,
   - copy the running `/boot/rootfs.squashfs` to `/boot/rootfs.squashfs.prev`,
   - move the new file over `/boot/rootfs.squashfs`,
   - delete the app's directory (`/opt/share/panda-fpga-<app>`) from the board's persistent overlay (see below),
   - `sync` the filesystem.
3. **Reboot.** `ssh ... reboot`. A failure here is ignored, because the connection drops as the board goes down.

If the copy or the swap fails, `flash` stops and reports that the board still runs its old rootfs. At no point is the running rootfs removed before a verified copy of the new one is in place, so a failed transfer cannot leave the board without a bootable image. Do not do the swap by hand in any other order.

**The persistent overlay.** The PandA's root filesystem is the read-only image with a writable overlay on top, and the overlay's upper layer (`/boot/changes.ext4`, mounted at `/tmp/.changes/upper`) survives reboots and flashes. A file edited on the board hides the same file in every later image. `flash` therefore clears the app's directory from the upper layer, so the server reads the new image's `config_d`. To clear a file by hand, delete it under `/tmp/.changes/upper`, never under the merged path (`/opt/...`), because deleting there creates a marker that also hides the image's own file.

### 9. verify: the board runs the image just built

About a minute after the reboot:

```
uv run janus-motus image verify --rig examples/rig.toml
```

`verify` is read-only. It connects to the PandA at `[panda] address` in `fpga/build.toml` and checks:

1. **The FPGA version.** `*IDN?` must report `FPGA: <version>`. Any other version means the flash did not take.
2. **Every block and field.** It loads `build/images/<version>/config_d` and compares it with the live board (see [Live comparison](#live-comparison)).
3. **Idle outputs** (with `--rig`). For each axis with a command output (`dac` in the rig file, normally an [OUTENC](glossary.md#outenc) field), the output's source must be `ZERO`. On the axis the rig's PID loop controls, the PID's own output is also accepted. Anything else is reported, because the CK3M [pass-through](glossary.md#pass-through) would send that signal to the amplifier.

It prints the `*IDN?` reply and a summary, lists each problem, and exits with code 1 if there are any. `--version` checks against another built version.

### 10. Import the board file and point the rig at it

```
uv run janus-motus board import build/images/0.2.3/config_d pandabox-lqr-0.2.3
```

Then set `board = "../boards/pandabox-lqr-0.2.3"` in the rig file and check it against the live board:

```
uv run janus-motus board check examples/rig.toml --live
```

## Board files

A board file is a directory `boards/<name>/` holding a copy of one image's `config`, `registers` and `description`. janus loads it to know exactly which blocks and fields an image has, the base of each block, and the fixed-point format of each scaled field. This lets janus:

- check a rig against an image before anything is driven,
- take gain formats from the image instead of a hand-kept table,
- offer a simulated board with exactly the fields of the real one.

A rig file names its board with `board = "<path>"`, relative to the rig file's own directory (for example `board = "../boards/pandabox-lqr-0.2.2"` in `examples/rig.toml`). See [rig.md](rig.md).

### board import

```
uv run janus-motus board import <config_d> <name> [--boards <dir>]
```

- `<config_d>`: a built `config_d` directory, normally `build/images/<version>/config_d`.
- `<name>`: the board's name, by convention `<app>-<version>`, for example `pandabox-lqr-0.2.3`.
- `--boards`: where board files live (default: `boards/` in the checkout).

It parses the directory first and refuses one without a `config` file. It refuses a name that already exists, so an existing board is never overwritten. It copies `config`, `registers` and `description` and prints the number of blocks and the base of each block that has one.

### board check

```
uv run janus-motus board check examples/rig.toml
uv run janus-motus board check examples/rig.toml --live
```

Offline, `board check` lists every field the rig names that its board lacks. The fields a rig names are: each axis's encoder field and its block's `HEALTH`, each command output, each encoder output's `VAL`, the command source, the PGEN tables, the clocks' `PERIOD`, the clock sync input, and for each PID loop and the LQR their inputs, outputs, gains, `INIT` and wiring fields. The constants `ZERO` and `ONE` are not fields and are skipped. A rig file without `board` is an error.

With `--live` it also connects to the PandA named by the rig's `panda_address` and compares the board file with the live board. It prints each problem and exits with code 1 if there are any, or confirms that the rig (and with `--live`, the PandA) match the image.

### Live comparison

`board check --live` and `image verify` use the same read-only comparison. It sends `*BLOCKS?` (every block and its instance count) and `<BLOCK>.*?` for each block (every field and its type), and reports:

- a block on the board but not in the board file, or the other way round,
- a different instance count,
- a field on one side only,
- a field whose type differs.

## Rolling back to a previous image

There are two ways back, depending on how far back you need to go. Both reload the FPGA, so kill the CK3M motors first, and both need the operator's approval like any flash.

**The image that was running before the last flash.** `flash` keeps it on the board as `/boot/rootfs.squashfs.prev`. Put it back and reboot:

```
ssh root@<panda-address> "mv /boot/rootfs.squashfs.prev /boot/rootfs.squashfs && sync && reboot"
```

Only one previous image is kept: each flash replaces `.prev` with the image that was running.

**Any version still in `build/images/`.** Flash it by version, which goes through the same md5-checked procedure:

```
uv run janus-motus image flash --version 0.2.2
uv run janus-motus image verify --version 0.2.2 --rig examples/rig.toml
```

After either, point the rig's `board =` back at the matching board file (for example `../boards/pandabox-lqr-0.2.2`) and run `board check --live`.

If the board does not boot at all (usually a missing or corrupt rootfs), take out its SD card, mount the boot (FAT) partition on another computer, copy a known-good `rootfs.squashfs` onto it, compare its md5 with the image's `rootfs.squashfs.md5`, unmount, put the card back and power-cycle the board.

## Changing what goes into an image

| Change | What to do |
|---|---|
| Another network | Add it under `nn/controllers/`, then `image stage --nn <name>` and rebuild from `check` |
| New upstream VHDL | `image sync`, then `stage` and `check` |
| A new block | Add a module under `fpga/modules/`, add its section to the app **after** the existing ones (bases must not move), add its expected base to `[bases]`, and add its files to `sources.toml` if they come from upstream |
| A server or kernel module change | Update the source revision in the server's (and kernel module's) `.bbappend` under `image/meta-janus/recipes-panda/panda-server/`, then `rootfs` |

Keep generated `config_d` files as generated. The server reads `description` by its indentation, and re-indenting it can stop the server or its clients from loading table fields.

If a Yocto build keeps an old bitstream (a stale build cache), clean the FPGA package's cache and run `rootfs` again:

```
image/kas-container shell build/yocto/kas.yml -c 'bitbake -c cleansstate panda-fpga-pandabox-lqr'
```
