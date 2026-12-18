# Architecture

This page describes the hardware janus drives, how signals flow through it, and how janus's source code is organised. Terms are defined in the [glossary](glossary.md).

## The rig

```
                 +----------------------------- PandA (FPGA) -----------------------------+
 janus  --TCP--> | PGEN1-3 --setpoints--> controller block --command--> OUTENC1-3 -------+-------> CK3M
 (this           |   ^                    (SERVO_PID, NN, LQR)   ^                        |        |
  repository)    | CLOCK1                         ^              |                        |   pass-through
     ^           |                                |              |                        |   (gain 1)
     |           | INENC1-3 <------- encoders ----+--------------+--------------------+   |        |
     +--HDF5-----| PCAP (records chosen fields at CLOCK2)                             |   |   amplifiers
                 +--------------------------------------------------------------------+---+        |
                                                                                      |            v
                                                        interferometer encoders <-- stage <-- actuators
 janus --SSH (gpascii)--> CK3M: arm, kill, verify, deploy
```

The **[stage](glossary.md#stage)** is a three-axis **[flexure](glossary.md#flexure)** stage. Each **[axis](glossary.md#axis)** (x, y, z) has an actuator driven by an **[amplifier](glossary.md#amplifier)** and an **[interferometer](glossary.md#interferometer)** **[encoder](glossary.md#encoder)** that reads its position in counts of 0.256 nm. The axes are mechanically coupled, so moving one moves the others slightly.

The **[PandA](glossary.md#panda)** (PandABox) is an FPGA-based box with a Linux server, controlled over TCP. Its **[image](glossary.md#image)** contains, among the standard blocks:

| block | role in this rig |
|---|---|
| INENC1-3 | read the x, y and z encoders |
| PGEN1-3 | play tables of values, one per clock tick: setpoints in closed loop, commands in open loop |
| CLOCK1, CLOCK2 | tick the generators and controllers (CLOCK1), and trigger captures (CLOCK2) |
| SERVO_PID1 | a PID with feedforward, on one axis at a time |
| NN1 | a neural-network controller driving all three axes at once |
| LQR1 | a linear-quadratic regulator on all three axes |
| OUTENC1-3 | output the x, y and z commands, in encoder format |
| PCAP | capture chosen fields at each trigger and stream them to janus |
| BITS, COUNTER, CALC | small helpers: constant bits, start synchronisation, held values, an adder |

Blocks are wired together through **[muxes](glossary.md#mux)**: each block input selects a signal on the **[position bus](glossary.md#position-bus)** or the **[bit bus](glossary.md#bit-bus)**. janus changes the wiring at run time, for example connecting a controller's output to an OUTENC for the duration of a run and restoring the idle wiring afterwards.

The **[CK3M](glossary.md#ck3m)** is a [Power PMAC](glossary.md#power-pmac) motion controller. It reads the OUTENC outputs as serial encoder inputs and, through a small custom servo algorithm (the **[pass-through](glossary.md#pass-through)**), writes each one unchanged to its axis's amplifier **[DAC](glossary.md#dac)** once per servo cycle. The CK3M does no control of its own in this rig. janus reaches it over SSH to **[arm](glossary.md#arm)** and **[kill](glossary.md#kill)** its motors and to check its configuration. See [the CK3M](ck3m.md).

## Timing

| what | rate | set by |
|---|---|---|
| controller loop (PID, NN, LQR) | 10 kHz | the controller's clock, `rate_hz` in the [rig file](rig.md) |
| setpoint tables (PGEN) in closed loop | one value per loop tick | the same clock |
| open-loop command tables | 20 kHz | `open_loop_rate_hz` |
| captures (PCAP) | 20 kHz by default | `sample_rate_hz`, or `--capture-rate` |
| CK3M servo cycle (command to amplifier) | 20 kHz | the CK3M project, see `ck3m servo-rate` |

Everything inside the PandA is clocked by the FPGA and runs at fixed, deterministic timing. janus itself is not in the control loop. It sets up a run, uploads tables, starts the clocks, watches the run over the network and downloads the capture.

## A closed-loop run, step by step

1. janus checks the run's limits against the [rig file](rig.md) and the stage's measured travel, before touching anything.
2. It measures where the stage is at **[rest](glossary.md#rest)** and builds the **[reference](glossary.md#reference)** around it.
3. It uploads the reference into PGEN tables, loads the controller's gains, and wires the controller's inputs (encoders, setpoints) and outputs (OUTENCs).
4. It starts the clock, so the controller and generators step together at the loop rate, and starts the capture.
5. The **[watchdog](glossary.md#watchdog)** polls the board while the run plays, and **[trips](glossary.md#trip)** the run if any limit is crossed.
6. At the end (or on a trip) janus hands the outputs back to their idle sources, resets the controller and, if anything went wrong, kills the CK3M motors.
7. It writes the capture, the metrics and a report into the **[run record](glossary.md#run-record)**.

See [closed-loop runs](closed-loop.md) and [safety](safety.md) for the details.

## Software layout

janus is a Python package with a command-line interface (`janus-motus`, built with Typer). The source is in `src/janus_motus/`:

| area | modules |
|---|---|
| command line | `__main__.py` (every command), `clidoc.py` (generates [cli.md](cli.md)) |
| rig description | `rig/` (`core.py` the rig file, `board.py` board files, `controllers.py` PID kinds, `plant.py` plant models), `config.py` |
| PandA access | `panda.py` (connection, fields, muxes, captures), `loops.py` (controller wiring), `closed_run.py` (one guarded run), `guard.py` (the watchdog), `bypass.py` |
| CK3M access | `ck3m.py` (SSH and gpascii), `ck3m_motors.py`, `ck3m_verify.py`, `ck3m_deploy.py`, `ck3m_pair.py`, `ck3m_rate.py`, `ck3m_survey.py` |
| open-loop measurement | `excitation.py`, `preview.py`, `experiment.py`, `profile.py`, `campaign.py`, `signals.py`, `travel.py`, `noise.py` |
| frequency analysis | `spectral.py`, `frf.py` |
| references | `trajectory.py`, `shapes.py` |
| closed-loop runs | `session.py`, `nn_run.py`, `nn_shadow.py`, `nn_suite.py`, `injection.py` |
| models and simulation | `stage_sim.py` (fitted stage model and closed-loop simulation), `pid_model.py` and `pid_sim.py` (bit-exact PID), `nn_model.py` (bit-exact NN), `nn_linear.py` |
| tuning | `tune/` (search space, objective, screening, optimiser, simulated and hardware phases, mode identification) |
| reporting | `following.py`, `run_report.py`, `report.py`, `figures.py`, `plotting.py`, `plotdata.py`, `tables.py`, `nn_compare.py` |
| images | `image.py` (build and flash steps) |
| data transfer | `export.py`, `export_unpack.py` |
| desktop app | `gui/` (optional, needs the `gui` extra) |

Other top-level directories:

| directory | contents |
|---|---|
| `examples/` | the rig file, the CK3M file and example configs for every command; run records are written under `examples/runs/` by default |
| `boards/` | [board files](glossary.md#board-file): each image's blocks and fields |
| `fpga/` | the FPGA build inputs: modules, app definition, version (`build.toml`), upstream sources (`sources.toml`) |
| `image/` | the Yocto layer for the PandA root filesystem |
| `ck3m/` | the CK3M project janus deploys, with its `expected.toml` |
| `nn/` | neural-network controllers (`nn/controllers/`), training plants (`nn/plants/`) and tools |
| `tests/` | the test suite, including simulated boards that stand in for the hardware |
| `docs/` | this documentation |

## Related repositories

| repository | relation |
|---|---|
| PandA (panda-fpga and its server) | the open-source framework the images are built on |
| vhdl-panda-motion-controllers | VHDL source and test benches of the controller blocks (PID, SERVO_PID, NN, LQR) that janus's image includes |
| nn-motion-control | trains the NN controllers, using plants exported by janus, and exports them for the FPGA |
| bayesian_pid / panda_bo | the origin of the tuner's optimiser, now part of janus |
| lqr-bridge | an earlier build tree for the LQR image |
