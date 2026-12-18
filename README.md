# janus-motus

janus is a command-line tool for measuring, controlling and tuning a nanometre-precision motion stage driven by a [PandA](https://github.com/PandABlocks) FPGA box. It:

- **Measures the stage** in open loop: noise floors, travel limits and frequency responses across every axis.
- **Builds models** from those measurements, for simulation and for training controllers.
- **Runs controllers** on the stage (PID, neural network, LQR) under a safety watchdog, and compares them in repeatable sessions with reports, figures and animations.
- **Tunes PID gains** by Bayesian optimisation, in simulation and then on the stage.
- **Builds, flashes and checks** the FPGA images that carry the controllers, and manages the CK3M motion controller that passes commands to the amplifiers.

## Install

janus needs Linux, Python 3.11 or later and [uv](https://docs.astral.sh/uv/).

```
uv sync                       # the command-line tool and development tools
uv sync --extra tune          # also Bayesian-optimisation tuning (CPU PyTorch)
uv sync --extra gui           # also the desktop app (needs system Qt libraries)
uv run janus-motus --help
```

A development container with every system dependency is included (`.devcontainer/`).

## Quick start

```
uv run janus-motus board check examples/rig.toml            # the rig against its image, offline
uv run janus-motus preview examples/recon.json               # an excitation, rendered, no hardware
uv run janus-motus session examples/session_lines.json --dry-run
```

Most commands that drive the stage offer `--dry-run`, and the guides mark every command that moves it. Read [safety](docs/safety.md) before running them.

## Documentation

The full documentation is in [`docs/`](docs/README.md):

- [Control primer](docs/control-primer.md) and [glossary](docs/glossary.md), for readers new to control engineering.
- [Architecture](docs/architecture.md), [installation](docs/installation.md) and a [walkthrough](docs/walkthrough.md).
- Guides to the [rig file](docs/rig.md), [config files](docs/configs.md), [the CK3M](docs/ck3m.md), [PandA images](docs/images.md), [capture](docs/capture.md), [plant models](docs/plant-models.md), [closed-loop runs](docs/closed-loop.md), [safety](docs/safety.md), [analysis](docs/analysis.md), [NN controllers](docs/nn-controllers.md) and [tuning](docs/tuning.md).
- The [command-line reference](docs/cli.md), generated from the code.
- [Development](docs/development.md): tests, checks and conventions.

## Licence

Apache License 2.0. See [LICENSE](LICENSE).
