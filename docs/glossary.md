# Glossary

Terms used throughout this documentation, in alphabetical order. Each term has its own heading, so other pages link to it directly (for example `glossary.md#following-error`). The [control primer](control-primer.md) explains the control ideas in a connected way.

### Allowed window

The range of positions, measured from [rest](#rest), that any reference or predicted motion may reach: a fraction (`usable_fraction`) of each measured [end stop](#end-stop), less a margin (`stop_margin_um`). See [safety](safety.md).

### Amplifier

The electronics that turn a small command signal into the current that drives an actuator. In this rig each [axis](#axis) has its own amplifier, fed by the [CK3M](#ck3m).

### Anti-windup

Stopping a controller's [integral](#integral) from accumulating while its output is at its limit, so it does not build up a large value that later causes overshoot.

### Arm

To close a [CK3M](#ck3m) [motor](#motor-ck3m) loop and enable its amplifier, so that commands from the [PandA](#panda) reach the stage. The opposite is [kill](#kill).

### Axis

One direction of motion of the [stage](#stage): x, y or z. Each axis has its own [encoder](#encoder), [amplifier](#amplifier) and command output.

### Bandwidth

The range of frequencies a system responds to (or a controller can follow) before its response falls off. A loop with higher bandwidth follows faster changes in the [reference](#reference).

### Bayesian optimisation

A method for finding good settings of an expensive function (here, a controller's [gains](#gain) scored on the stage or in simulation) with few evaluations. It fits a statistical model, usually a [Gaussian process](#gaussian-process), to the results so far and uses it to choose the next settings to try. See [tuning](tuning.md).

### Best linear approximation

The linear model that best fits a possibly nonlinear system for a given type of input. janus estimates it by averaging the [FRF](#frf) over several [phase sets](#phase-set) of a [multisine](#multisine), and the spread between them shows [nonlinear distortion](#nonlinear-distortion).

### BiSS

A serial encoder protocol. The [PandA](#panda)'s [OUTENC](#outenc) outputs use it to send each command to the [CK3M](#ck3m), which reads it as an encoder.

### Bit bus

The [PandA](#panda)'s set of 1-bit signals (logic levels such as a clock tick or an enable) that blocks share. Block inputs choose a bit bus signal through a [mux](#mux).

### Bit-exact

Two implementations that produce identical numbers, bit for bit, for the same inputs. janus has a Python model of the [NN controller](#nn-controller)'s [fixed-point](#fixed-point) arithmetic that is bit-exact with the [FPGA](#fpga) implementation, so the hardware can be checked against it.

### Bitstream

The file that configures an [FPGA](#fpga)'s logic. It is built by the FPGA vendor's tools (here Xilinx Vivado) from the hardware description (VHDL) and loaded at boot.

### Block

A functional unit inside the [PandA](#panda) [image](#image), such as a pattern generator ([PGEN](#pgen)), a capture unit ([PCAP](#pcap)) or a controller (SERVO_PID, NN, LQR). Blocks are numbered when there are several (PGEN1, PGEN2). Each block has [fields](#field).

### Block base

The fixed number that addresses a [block](#block)'s registers in the [FPGA](#fpga). Blocks get theirs from their order in the image's app definition, and janus refuses an image that moves the controller blocks' bases.

### Board file

A copy of an [image](#image)'s description of its [blocks](#block) and [fields](#field), kept in `boards/<name>/`. janus checks a [rig file](#rig-file) against it without needing the hardware. See [rig file](rig.md).

### Chirp

A sine wave whose frequency sweeps over time. janus's chirps are logarithmic, spending equal time in each octave.

### CK3M

An Omron CK3M motion controller, a member of the [Power PMAC](#power-pmac) family. In this rig it sits between the [PandA](#panda) and the amplifiers: it reads each command from the PandA and passes it to that axis's amplifier. See [the CK3M](ck3m.md).

### CLOCK

A [PandA](#panda) [block](#block) that produces regular ticks on the [bit bus](#bit-bus). janus uses clocks to step the pattern generators and to trigger captures.

### Closed loop

Operation in which a [controller](#controller) continuously measures the [stage](#stage)'s position and adjusts its [command](#command) to reduce the [following error](#following-error). Compare [open loop](#open-loop).

### Coherence

A measure from 0 to 1 of how much of the output, at a given frequency, is linearly explained by the input. Low coherence means noise or nonlinearity at that frequency.

### Command

The value sent to an [amplifier](#amplifier), in [DAC](#dac) [counts](#count). In [open loop](#open-loop) janus sets the command directly. In [closed loop](#closed-loop) the [controller](#controller) computes it.

### config_d

The three files (`config`, `registers`, `description`) a PandA build writes to describe the [blocks](#block) and [fields](#field) in its [bitstream](#bitstream). A [board file](#board-file) is a copy of them.

### Controller

The algorithm that computes the [command](#command) from the [reference](#reference) and the measured position. The controllers in this project are [PID](#pid) variants, an [LQR](#lqr) and [NN controllers](#nn-controller), all running in the [FPGA](#fpga).

### Count

The smallest step an [encoder](#encoder) reports, or the smallest step of a [DAC](#dac) command. In this rig one encoder count is 0.256 nm (256 picometres), and the [rig file](#rig-file) records it as `pm_per_count`.

### Crest factor

A waveform's peak divided by its [RMS](#rms). A low crest factor puts more signal power into the stage for the same peak command.

### DAC

Digital-to-analogue converter: the part that turns a digital [command](#command) into the analogue signal an [amplifier](#amplifier) takes. Commands are in DAC counts, limited here to ±3932.

### Damping

How quickly an oscillation dies away. It is often given as the damping ratio ζ (zeta): 1 means no overshoot, 0.01 means a ringing that decays very slowly. A lightly damped [mode](#mode) is one with a small ζ.

### Derivative

The [PID](#pid) term proportional to the rate of change of the error (or of the position). It reacts to how fast things are changing and adds [damping](#damping).

### Element

A named setting or status value on a [Power PMAC](#power-pmac) controller, such as `Motor[1].Servo.Kp`, read or written through [gpascii](#gpascii).

### Encoder

The sensor that measures an [axis](#axis)'s position as an integer number of [counts](#count). The encoders in this rig are [interferometers](#interferometer), read by the [PandA](#panda)'s [INENC](#inenc) blocks.

### End stop

The mechanical limit of an [axis](#axis)'s travel. janus measures the end stops (`travel`) and keeps every motion inside a fraction of them.

### Excitation

A signal deliberately applied to a system to measure its response, for example a [multisine](#multisine) command in [open loop](#open-loop).

### Feedback

Using a measurement of the output (here the [stage](#stage) position) to correct the [command](#command). The core of [closed-loop](#closed-loop) control.

### Feedforward

Adding a [command](#command) computed from the [reference](#reference) alone (for example its velocity or acceleration), before any error appears. It lets a [controller](#controller) anticipate motion instead of reacting to it.

### Field

A named parameter or signal of a [PandA](#panda) [block](#block), such as `PGEN1.OUT` or `SERVO_PID1.KP_I`. Fields are read and written over the PandA's network protocol.

### Fixed point

A way of representing fractional numbers as integers with an implied scale (for example, value = integer / 2^25). The [FPGA](#fpga) controllers use fixed-point arithmetic, so gains are rounded to the nearest representable value.

### Flexure

A mechanism that guides motion by bending thin elastic elements instead of using sliding or rolling bearings. The stage here is flexure-guided, so it behaves like a spring: a constant [command](#command) holds a constant position, and the stage returns to [rest](#rest) when the command is zero.

### Following error

The difference between where the stage should be and where it is: [reference](#reference) minus measured position. janus reports it in nanometres. It is the main measure of how well a [controller](#controller) performs.

### FPGA

Field-programmable gate array: a chip whose logic is configured by a [bitstream](#bitstream). The [PandA](#panda)'s FPGA runs the capture and control [blocks](#block) at fixed, deterministic timing.

### Frequency response

How a system responds to sinusoidal inputs at each frequency: how much the output is amplified or reduced (gain) and how much it is delayed (phase). It is measured as an [FRF](#frf).

### FRF

Frequency response function. For each frequency, the measured ratio (gain and phase) between an input, such as the command to one axis, and an output, such as the position of the same or another axis. See [frequency response](#frequency-response).

### Gain

(1) A multiplier in a [controller](#controller), such as the proportional gain of a [PID](#pid). (2) The amplitude ratio of a [frequency response](#frequency-response) at a given frequency.

### Gaussian process

A statistical model that predicts the value of an unknown function at untested points, together with its uncertainty. [Bayesian optimisation](#bayesian-optimisation) uses it to decide where to evaluate next.

### GHDL

An open-source [VHDL](#vhdl) compiler and simulator. janus uses it to compile the image's modules before a [Vivado](#vivado) build, and the controller test benches run on it.

### gpascii

The [Power PMAC](#power-pmac)'s text command interpreter. janus sends it statements over SSH to read or set the [CK3M](#ck3m)'s state.

### Handover

Switching an axis's command output from its idle source to a [controller](#controller)'s output at the start of a run. The hand-back restores the saved sources at the end. janus refuses a handover that would make the command jump by more than 2000 counts (the [switch step](#switch-step) check).

### Image

The complete software for the [PandA](#panda): the FPGA [bitstream](#bitstream) together with the Linux root filesystem ([rootfs](#rootfs)) that runs the PandA's server. Each image has a version. See [PandA images](images.md).

### Incumbent

In [tuning](tuning.md), the best set of gains found so far.

### INENC

A [PandA](#panda) [block](#block) that reads an [encoder](#encoder). INENC1 to INENC3 read the x, y and z encoders here.

### Integral

The [PID](#pid) term proportional to the accumulated error over time. It removes steady offsets that the other terms leave behind.

### Interferometer

A position sensor that measures displacement by interfering laser light. It gives very fine resolution, here 0.256 nm per [count](#count).

### kas

A tool that runs a [Yocto](#yocto) build from one configuration file, here inside a container. It builds the PandA's [rootfs](#rootfs).

### Kill

To open a [CK3M](#ck3m) [motor](#motor-ck3m) loop and disable its [amplifier](#amplifier), so that no command reaches the stage. The opposite is [arm](#arm).

### Latency

The delay between a measurement and the command that responds to it. Latency limits how fast a loop can be made to respond without becoming unstable.

### Line

One sine component of a [multisine](#multisine), at a frequency that is a whole multiple of one over the multisine's period.

### Loop rate

How often a [controller](#controller) computes a new [command](#command), in Hz. The [FPGA](#fpga) controllers here run at 10 kHz (every 100 µs).

### LQR

Linear-quadratic regulator: a [controller](#controller) whose gains come from a model of the [plant](#plant), by minimising a weighted sum of error and effort. The [image](#image) carries an LQR block. janus can run it alongside or instead of the PID.

### Minimum-jerk profile

A smooth way to move between two positions that starts and ends with zero velocity and zero acceleration, so the stage is not kicked.

### MLP

Multilayer perceptron: a neural network made of layers of weighted sums, each followed by a simple non-linear function. The [NN controllers](#nn-controller) here are small MLPs.

### Mode

A natural way a structure vibrates, with its own frequency, [damping](#damping) and shape (which axes move, and by how much). A [resonance](#resonance) is the peak a mode produces in the [frequency response](#frequency-response).

### Motor (CK3M)

The [CK3M](#ck3m)'s name for one servo channel. Motors 1, 2 and 3 carry the x, y and z commands from the [PandA](#panda) to the amplifiers.

### Multisine

An [excitation](#excitation) signal made of many sine waves at chosen frequencies, played together. A [frequency response](#frequency-response) can be measured at all of those frequencies in one capture.

### Mux

Multiplexer: a [block](#block) input that selects which signal feeds it, for example which [position bus](#position-bus) value a controller reads as its position. janus wires [controllers](#controller) in and out by setting muxes.

### NN controller

A [controller](#controller) implemented as a neural network (an [MLP](#mlp)), trained offline and run in the [FPGA](#fpga) in [fixed point](#fixed-point). See [NN controllers](nn-controllers.md).

### Noise floor

The [following error](#following-error) or position variation present when nothing is moving: measurement noise, vibration from the environment and the controller's own jitter. It is the best accuracy a controller can show.

### Nonlinear distortion

The part of a system's response that a linear model cannot explain. In a [multisine](#multisine) measurement it shows as spread between [phase sets](#phase-set) beyond the noise.

### Nyquist frequency

Half the [sample rate](#sample-rate): the highest frequency a sampled signal can represent.

### Objective

The single number an optimiser tries to minimise, here a score built from the [following error](#following-error) on chosen [references](#reference). See [tuning](tuning.md).

### Open loop

Operation in which the [command](#command) is set directly and nothing corrects it from measurements. janus uses open loop to measure the [plant](#plant). Compare [closed loop](#closed-loop).

### OUTENC

A [PandA](#panda) [block](#block) that outputs a value in encoder format. OUTENC1 to OUTENC3 carry the x, y and z [commands](#command) to the [CK3M](#ck3m).

### PandA

PandABox, an open-source [FPGA](#fpga)-based platform for triggering, position capture and real-time processing, developed for synchrotron facilities. It is the hardware janus drives. It is controlled over a TCP text protocol.

### Pass-through

The small servo algorithm loaded on the [CK3M](#ck3m) that copies each [command](#command) from the [PandA](#panda) to its [amplifier](#amplifier) unchanged (gain 1), once per [servo](#servo-rate) cycle.

### PCAP

The [PandA](#panda)'s position-capture [block](#block). It records chosen [fields](#field) at each trigger and streams them to janus, which writes them to HDF5 files.

### Percentile

The value below which a given share of samples fall. The 95th percentile (p95) of the absolute following error is the error exceeded only 5% of the time.

### PGEN

A [PandA](#panda) pattern generator [block](#block): it plays a table of values, one per tick. janus uploads a [trajectory](#trajectory) or an [excitation](#excitation) into a PGEN and clocks it out.

### Phase set

One version of a [multisine](#multisine) with the same [lines](#line) and amplitudes but different random phases. Measuring several separates [nonlinear distortion](#nonlinear-distortion) from noise.

### PID

Proportional-integral-derivative controller: the classic [feedback](#feedback) controller, whose command is a weighted sum of the error ([proportional](#proportional)), its accumulation ([integral](#integral)) and its rate of change ([derivative](#derivative)). The PID blocks here also have [feedforward](#feedforward) terms. See the [control primer](control-primer.md).

### Plant

The system being controlled: here the [amplifiers](#amplifier), the [stage](#stage) mechanics and the [encoders](#encoder), seen from command to measured position. A plant model predicts its behaviour. See [plant models](plant-models.md).

### Pole

A complex number that describes one [mode](#mode) of a linear model: its frequency, and how fast it decays (or grows). A closed loop with a pole that grows is unstable.

### Position bus

The [PandA](#panda)'s set of 32-bit signals that blocks share (encoder values, generator outputs, controller outputs). Block inputs choose one through a [mux](#mux).

### Power PMAC

Delta Tau's (now Omron's) family of motion controllers, programmed through [gpascii](#gpascii). The [CK3M](#ck3m) is one of them.

### Project (Power PMAC)

The set of scripts, configuration and compiled code a [Power PMAC](#power-pmac) loads at boot to configure itself. janus deploys and checks the [CK3M](#ck3m)'s project. See [the CK3M](ck3m.md).

### Proportional

The [PID](#pid) term proportional to the current error. A larger proportional gain corrects errors harder but can cause oscillation.

### Reference

The position the stage should follow, as a function of time. In [closed loop](#closed-loop), janus plays the reference from a [PGEN](#pgen) as the controller's [setpoint](#setpoint).

### Report

The Markdown summary (with figures) that janus writes into a [run record](#run-record) after a run or session.

### Residue

In a modal model, how strongly one [mode](#mode) links a given command to a given position, with its sign and phase.

### Resonance

A frequency at which a structure responds much more strongly than at neighbouring frequencies, because of a lightly damped [mode](#mode). Resonances limit how aggressive a controller can be.

### Rest

The position an [axis](#axis) settles at with a zero [command](#command). On a [flexure](#flexure) stage it is set by the springs. janus measures rest before each closed-loop run and plays references relative to it.

### Rig

The whole physical setup that janus drives: the [stage](#stage), [encoders](#encoder), [amplifiers](#amplifier), [CK3M](#ck3m) and [PandA](#panda).

### Rig file

The TOML file that describes the [rig](#rig) to janus: addresses, axes, wiring, limits, the controller blocks and their gains. See [rig file](rig.md).

### RMS

Root mean square: the square root of the mean of the squared values. For [following error](#following-error) it is the typical error size over a run, weighted towards large errors.

### Rootfs

The root filesystem of the [PandA](#panda)'s embedded Linux, flashed as one file. It contains the [bitstream](#bitstream) and the PandA server.

### Run record

The directory a janus command writes for one run or session: configuration, captures, metrics and [report](#report). Each is named by its start time, so no run overwrites another.

### Safe travel

The largest position excursion janus allows in a [closed-loop](#closed-loop) run, derived from the measured [end stops](#end-stop). See [safety](safety.md).

### Sample rate

How often a capture records data, in Hz. It is set separately from the [loop rate](#loop-rate).

### Saturation

A signal reaching its limit, such as a command at the [DAC](#dac)'s maximum. A saturated controller can no longer correct errors in that direction.

### Sensitivity function

S = 1 / (1 + L), where L is the loop's frequency response. It gives how much a disturbance at each frequency appears in the [following error](#following-error) once the loop is closed. A high peak means a lightly damped closed loop.

### Servo rate

How often the [CK3M](#ck3m) runs its servo cycle, which is how often a new command reaches each [amplifier](#amplifier). It is 20 kHz here.

### Session

A janus comparison run: a set of references played under one or more [controllers](#controller), interleaved and repeated, each run guarded by the [watchdog](#watchdog), with [noise floors](#noise-floor) at the start and end. See [closed-loop runs](closed-loop.md).

### Setpoint

The value a [controller](#controller) is asked to reach at a given tick: the current sample of the [reference](#reference).

### Setpoint unit

The PID block's own unit of position, set by the rig file's `setpoint_pm` (1 nm when `setpoint_pm = 1000`). Drive trajectories are written in it.

### Shadow run

A run in which a [controller](#controller) computes its outputs from live signals, but its outputs are recorded instead of driving the stage. It checks a new controller safely.

### Stage

The moving platform being positioned: here a three-axis [flexure](#flexure) stage with nanometre-resolution [encoders](#encoder).

### Static gain

The displacement per command count for a held command, in µm per count (`um_per_count` in the [rig file](rig.md)). On a [flexure](#flexure) stage it is set by the springs.

### Still error

The largest [following error](#following-error) while a controller holds the stage still, just before a reference plays. A session uses it to detect a stage still ringing from the previous run.

### Stitching

Combining frequency responses measured in several bands into one, taking each frequency from the band that measured it best.

### Switch step

The jump in an amplifier command when its source changes, for example at a [handover](#handover). janus refuses a switch that would step a command by more than 2000 counts.

### System identification

Building a model of a system from measurements of its inputs and outputs, for example measuring [FRFs](#frf) and fitting a [plant](#plant) model to them. See [plant models](plant-models.md).

### Timing closure

An FPGA design meeting its timing: every signal path settles within one clock period. Vivado reports the margin as worst negative slack (WNS), and janus refuses a [bitstream](#bitstream) with negative WNS.

### Trajectory

A [reference](#reference) defined as a path over time, such as a line at constant speed, a spiral or a sequence of moves.

### Transfer function

A mathematical description of how a linear system maps input to output at each frequency. An [FRF](#frf) is its measured counterpart.

### Trip

The [watchdog](#watchdog) stopping a run because a limit was crossed. The controller is disconnected and the motors are [killed](#kill).

### Trust region

The box around the best point so far within which [TuRBO](#turbo) looks for the next candidate. It grows after successes and shrinks after failures.

### TuRBO

Trust-region Bayesian optimisation: a form of [Bayesian optimisation](#bayesian-optimisation) that searches within a region around the best result so far, growing or shrinking the region as results improve or not.

### Vector fitting

An iterative least-squares method that fits a model made of [poles](#pole) and [residues](#residue) to measured [frequency responses](#frequency-response). `sim fit` uses it to build the stage model.

### Velocity feedback

A [feedback](#feedback) term proportional to the stage's measured velocity (`KV` in the PID blocks). It damps the stage's motion without reacting to changes in the reference.

### VHDL

A hardware description language. The PandA [blocks](#block), including janus's controllers, are written in it.

### Vivado

Xilinx's toolchain that compiles [VHDL](#vhdl) into an FPGA [bitstream](#bitstream). It runs on a build host, not in the janus container.

### Watchdog

janus's monitor during a [closed-loop](#closed-loop) run. It polls position, error, output and status, and [trips](#trip) the run if any limit is crossed. See [safety](safety.md).

### Yocto

The build system that produces the PandA's embedded Linux [rootfs](#rootfs).
