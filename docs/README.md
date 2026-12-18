# janus documentation

janus (`janus-motus`) is a command-line tool for measuring, controlling and tuning a nanometre-precision motion stage driven by a PandA FPGA box. It records how the stage responds, builds models from those measurements, runs controllers (PID, neural network, LQR) on the stage under a safety watchdog, compares them, tunes their gains automatically, and builds and flashes the FPGA images that carry them.

## Start here

| page | read it for |
|---|---|
| [Control primer](control-primer.md) | the control ideas janus is built on, for readers new to control engineering |
| [Glossary](glossary.md) | every term used in these pages |
| [Architecture](architecture.md) | the hardware, the signal path and how the source is organised |
| [Installation and setup](installation.md) | installing janus and connecting it to a rig |
| [Walkthrough](walkthrough.md) | a new stage from first measurement to a tuned controller |

## Guides

| page | covers |
|---|---|
| [The rig file](rig.md) | describing the hardware to janus, and board files |
| [Config files](configs.md) | every JSON config format |
| [The CK3M](ck3m.md) | the motion controller between the PandA and the amplifiers: connection, checks, arming, deployment |
| [PandA images](images.md) | building, flashing and verifying FPGA images |
| [Capture and data formats](capture.md) | open-loop measurements, run records and data files |
| [Plant models](plant-models.md) | from measurements to a model of the stage (system identification) |
| [Closed-loop runs](closed-loop.md) | driving the stage under a controller, and comparison sessions |
| [Safety](safety.md) | every check janus makes before, during and after a run |
| [Analysis](analysis.md) | metrics, reports, figures and comparisons |
| [NN controllers](nn-controllers.md) | importing, checking and running neural-network controllers |
| [Tuning](tuning.md) | Bayesian-optimisation tuning of the PID gains |
| [Development](development.md) | testing without hardware, checks and conventions |

## Reference

- [Command-line reference](cli.md): every command and option, generated from the code.

## Conventions in these pages

- Commands are shown as `uv run janus-motus <command> ...`, run from the repository root.
- Positions are in micrometres (µm) or nanometres (nm) from the stage's rest position unless stated. Encoder positions are in counts of 0.256 nm, and commands in DAC counts.
- Commands that move the stage are marked as such. Read [safety](safety.md) before running them.
