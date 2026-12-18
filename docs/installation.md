# Installation and setup

janus is a Python package managed with [uv](https://docs.astral.sh/uv/). It runs on Linux and needs Python 3.11 or later. The commands that do not touch hardware (previews, analysis, reports, simulation, tuning in simulation, documentation) work on any machine with the repository. The hardware commands also need network access to the PandA and the CK3M.

## Install

```
git clone <repository-url> janus-motus
cd janus-motus
uv sync                       # the command-line tool, analysis and the development tools
```

`uv sync` creates a virtual environment in `.venv` and installs janus in editable mode, along with the default dependency groups (`dev` for tests and linting, `hdl` for the controller test benches). Run every command through uv:

```
uv run janus-motus --help
uv run janus-motus <command> --help
```

### Optional extras

| extra | install | needed for |
|---|---|---|
| `gui` | `uv sync --extra gui` | the desktop app (`gui`, `ck3m gui`, `plot`). It needs the system Qt libraries (`libgl1`, `libegl1` and the xcb set). |
| `tune` | `uv sync --extra tune` | [Bayesian-optimisation tuning](tuning.md) (`tune`). It installs the CPU build of PyTorch, BoTorch and GPyTorch. |

Extras combine: `uv sync --extra gui --extra tune`.

### Development container

The repository includes a development container (`.devcontainer/`, `Dockerfile`) with the system packages preinstalled: Qt libraries for the GUI, and GHDL (with the GCC back end) for the VHDL test benches. Opening the repository in VS Code with the Dev Containers extension builds it and runs `uv sync --extra gui`.

### Tools outside janus

| tool | where | used by |
|---|---|---|
| Xilinx Vivado and kas (Yocto) | a build host | building PandA images (`image fpga`, `image rootfs`). janus prints and wraps the commands, but the tools are not in the container. See [PandA images](images.md). |
| GHDL with VPI support | the container | the controller test benches (`hdl` group, cocotb) |
| nn-motion-control | a training machine | training NN controllers. See [NN controllers](nn-controllers.md). |

## Network access

| device | protocol | how janus reaches it |
|---|---|---|
| PandA | TCP, the PandA control and data ports (8888 and 8889) | `panda_address` in the [rig file](rig.md) |
| CK3M | SSH (port 22 by default), key-based login only | `address`, `port`, `user` and `key` in the [CK3M file](ck3m.md) |

## First-time setup

1. **Describe your rig.** Copy `examples/rig.toml` and edit it: the PandA address, the axes and their encoder and output fields, the limits and the controller blocks. Every field is explained in [the rig file](rig.md).
2. **Import the board file** for the image your PandA runs, and check the rig against it (no hardware needed):

   ```
   uv run janus-motus board import <autogen/config_d> <image-name>
   uv run janus-motus board check examples/rig.toml
   ```

3. **Pair with the CK3M** (once, with the operator's approval). This makes janus's SSH key and installs it:

   ```
   uv run janus-motus ck3m pair examples/ck3m.toml
   ```

4. **Check the CK3M** runs the expected project, and read its motors:

   ```
   uv run janus-motus ck3m verify examples/ck3m.toml
   uv run janus-motus ck3m status examples/ck3m.toml
   ```

5. **Check the PandA** runs the image the rig expects:

   ```
   uv run janus-motus image verify --rig examples/rig.toml
   ```

6. **Record a noise floor** to confirm the encoders read sensibly with nothing driven:

   ```
   uv run janus-motus noise examples/noise.json
   ```

From here, the [walkthrough](walkthrough.md) takes a new stage from first measurement to a tuned controller.

## Where output goes

Every command that records data writes a new **[run record](glossary.md#run-record)** directory under the config's `out_dir` (by default `examples/runs/<name>/`). Each directory is named by its start time (`20261217-145824`), so no run overwrites another, and `latest` links to the newest. See [capture and data formats](capture.md).
