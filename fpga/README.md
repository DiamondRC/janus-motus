# Building and flashing PandA images with janus

janus builds the PandA's FPGA image from its own sources. `janus-motus image
steps` prints this procedure with the current version and network filled in.

## What janus holds

| Path | What it is |
|---|---|
| `fpga/build.toml` | The framework pin (PandABlocks-FPGA as forked in panda-bridge), the next `version`, tool locations, the block bases janus relies on |
| `fpga/apps/<app>.app.ini` | The app: which blocks the image has, in base order (LQR 22, SERVO_PID 23, NN 24) |
| `fpga/modules/<module>/` | janus's PandA modules: `<module>.block.ini` and `hdl/`. Each shared package lives once, in `lqr/hdl` |
| `fpga/sources.toml` | Where each module file came from upstream (vhdl-panda-motion-controllers) and the settings applied to the copies (servo_pid in the reference PID's configuration, the LQR's full-width outputs) |
| `fpga/SYNCED` | The upstream commit the modules were last synced from |
| `fpga/sim/unisim/` | Simulation models of the Xilinx primitives, for the compile check only |
| `nn/` | The network library: controllers to build in, plants to simulate with (`nn/README.md`) |
| `image/meta-janus/` | The Yocto layer: the server fork, the FPGA app package, kernel/RT tweaks, `boot.bin`/`system.dtb` |
| `image/kas-container` | kas's container wrapper (kas 4.7 script, image 4.8) |
| `boards/<image>/` | Each flashed image's config_d: what a rig's `board =` points at |
| `build/` | Everything built (gitignored): the framework checkout, its venv, the Vivado project, the Yocto tree, `images/<version>/` |

## Where things run

The build host has Vivado (`/dls_sw/...`) and podman; the devcontainer has
neither. Both see the same janus checkout (and so the same `build/`), mounted
at different paths, so janus keeps every path relative to the checkout.

- **Anywhere** (the devcontainer): `sync`, `stage`, `check`, `flash`,
  `verify`, `board import`/`check`.
- **Build host only**: `fpga` (Vivado) and `rootfs` (kas). Each checks its
  tools first and says what is missing if run in the wrong place.

The build host needs janus installed in the same checkout (`uv sync`). The
framework runs in its own environment (`build/framework-venv-<host>-<uid>`, one per
machine, as a venv links to its maker's Python); janus never
lets it share janus's venv.

## The procedure

1. `uv run janus-motus image sync --check`: are the modules current with the
   VHDL repo? `image sync` (without `--check`) brings them up to date and
   records the upstream commit in `fpga/SYNCED`.
2. Bump `version` in `fpga/build.toml`. It is the bitstream's GIT_VERSION,
   and the version `*IDN?` reports is the proof the flash took.
3. `uv run janus-motus image stage --nn <network>`: fetch the framework at its
   pin into `build/framework`, reset it, and lay janus's modules, the app and
   the network's `nn_consts.vhd` and weights over it.
4. `uv run janus-motus image check --rig examples/rig.toml`: generate the
   app's config_d (no Vivado), check the block bases, compile every module's
   HDL together in one library as Vivado will, and check every field the rig
   names is in the new image. Takes about a minute; a clash or a moved base
   found here saves a 40-minute Vivado run.
5. On the build host: `uv run janus-motus image fpga`. Vivado, about 40
   minutes; the log is `build/images/<version>/fpga.log`. It refuses the
   bitstream if timing fails (WNS < 0). Out: `panda_top.bin` and `config_d`.
6. On the build host: `uv run janus-motus image rootfs`. kas builds the image
   with that bitstream in janus's layer, reusing the Yocto caches named in
   `build.toml` (hours the first time, minutes after). Out:
   `rootfs.squashfs` and its md5.
7. Kill the CK3M motors (`#1..3k`): reloading the FPGA stops the PandA
   answering the CK3M's encoder reads.
8. `uv run janus-motus image flash`: copy the rootfs to the board under a new
   name, check its md5 there, keep the running one as `rootfs.squashfs.prev`,
   swap, sync and reboot. `--dry-run` prints the commands. Needs root ssh to
   the PandA.
9. About a minute later: `uv run janus-motus image verify --rig
   examples/rig.toml`: the FPGA version, every block and field against the
   built config_d, and every command output idle (OUTENC2/3 must be ZERO
   before the CK3M pass-through runs y and z).
10. `uv run janus-motus board import build/images/<version>/config_d
    <app>-<version>`, point the rig's `board =` at it, and
    `uv run janus-motus board check examples/rig.toml --live`.

Only the rootfs changes for an FPGA or server change: the bitstream and the
server live inside `rootfs.squashfs`, loaded when the server starts.
`boot.bin`, the kernel and the device tree stay as they are.

## Switching things out

- **Another network**: add it to `nn/controllers/` (`nn/README.md`), then
  `image stage --nn <it>` and rebuild. The NN block's code is the same for
  every network of the same shape.
- **New upstream RTL**: `image sync`, then `check`.
- **A new block**: a module under `fpga/modules/`, its section in the app
  *after* the existing ones (bases must not move), its expected base in
  `build.toml`, and its files in `sources.toml` if it comes from upstream.
- **A server change**: bump `SRCREV` in
  `image/meta-janus/recipes-panda/panda-server/panda-server_%.bbappend` (and
  the kernel module's), then `rootfs`.

## Recovery: the board does not come back

Flashing keeps the previous rootfs as `/boot/rootfs.squashfs.prev`. If the
board boots but the new image misbehaves:
`ssh root@<panda> "mv /boot/rootfs.squashfs.prev /boot/rootfs.squashfs && sync && reboot"`.

If it boot-loops (usually a missing or corrupt rootfs), recover via the SD
card:

1. Pull the SD card and mount its **boot** FAT partition on a workstation
   (`/dev/mmcblk0p1`, about 29.7 GB vfat). Make sure it is writable (the
   adapter's write-protect lock).
2. Copy a known-good `rootfs.squashfs` onto it and check its md5 before
   putting it back:
   `cp <good>/rootfs.squashfs /run/media/<user>/boot/ && sync && md5sum /run/media/<user>/boot/rootfs.squashfs`
3. Unmount (`udisksctl unmount -b /dev/mmcblk0p1`), reinsert, power-cycle.

## Gotchas

- **The board's overlay outlives a flash.** The PandA's root is the image
  under an overlay whose writable layer persists across reboots
  (`/boot/changes.ext4`, mounted at `/tmp/.changes/upper`). A file edited on
  the board hides the same file in every later image: a hand-edited 0.1.x
  `config_d/description` stopped 0.2.0's server ("No such block").
  `image flash` clears the app's directory from the overlay; to clear it by
  hand, delete under `/tmp/.changes/upper`, never the merged `/opt/...` path
  (that leaves a whiteout hiding the image's file too), then reboot.

- **Never remove the running rootfs before the new one is verified on the
  board**: a failed copy then leaves nothing to boot. `image flash` never
  does; do not do it by hand either.
- **Ship config_d as generated.** Do not re-indent `description`: the GAINS
  table's `K` sub-field must stay indented 8 spaces, or the server ignores it
  and pymalcolm/the web UI abort ("No description for table sub-field").
- **The board's login shell is BusyBox sh** (no `/dev/tcp`): wrap probes in
  `bash -c`. Long pasted commands get mangled; send scripts as files.
- **A Yocto build that ignores a new bitstream** (stale sstate):
  `image/kas-container shell build/yocto/kas.yml -c 'bitbake -c cleansstate panda-fpga-pandabox-lqr'`, then `rootfs` again.
