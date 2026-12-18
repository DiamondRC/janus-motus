# Control primer

This page explains the control ideas janus is built around, for readers who know software but not control engineering. Terms in bold are defined in the [glossary](glossary.md).

## The problem

A **[stage](glossary.md#stage)** must follow a **[reference](glossary.md#reference)**, a position that changes over time, with nanometre accuracy. On each **[axis](glossary.md#axis)** we can do two things:

- Set a **[command](glossary.md#command)**, a number that the amplifier turns into force on the stage.
- Read the **[encoder](glossary.md#encoder)**, which reports where the stage actually is, in counts of 0.256 nm.

The **[plant](glossary.md#plant)** is everything between those two numbers: amplifier, actuator, mechanics and sensor. Control is the job of choosing the command, tick by tick, so that the measured position follows the reference.

## Open loop and closed loop

In **[open loop](glossary.md#open-loop)** the command is chosen in advance and played without looking at the result. This stage sits on springs (a **[flexure](glossary.md#flexure)**), so a constant command holds a roughly constant position, and open loop can move it. The result is imprecise, though: the spring constant is not exactly known, it drifts, and vibration is never corrected. janus uses open loop to *measure* the plant, not to position the stage.

In **[closed loop](glossary.md#closed-loop)** a **[controller](glossary.md#controller)** compares the reference with the measured position on every tick and adjusts the command to shrink the difference. That difference is the **[following error](glossary.md#following-error)**:

```
e(k) = r(k) - x(k)
```

Here `r(k)` is the reference and `x(k)` the measured position at tick `k`. Following error is the main quantity janus reports, in nanometres.

## Feedback: the PID

The classic feedback controller is the **[PID](glossary.md#pid)**. Its command is a sum of terms, each multiplied by a **[gain](glossary.md#gain)** that the user chooses:

- **[Proportional](glossary.md#proportional)** (`KP · e`): push in proportion to the current error. More gain gives a stiffer, faster response, but too much makes the loop oscillate.
- **[Integral](glossary.md#integral)** (`KI · Σe`): push in proportion to the error accumulated over time. It removes a steady offset that the proportional term alone would leave, for example against a spring.
- **[Derivative](glossary.md#derivative)** (`KD · Δe`): push in proportion to how fast the error is changing. It adds **[damping](glossary.md#damping)**, which calms oscillation.

The PID blocks in this project measure the stage velocity `v` directly and use it as damping (`-KV · v`), in place of the derivative of the error. Damping on the measured velocity does not jump when the reference jumps.

## Feedforward

Feedback only acts once an error exists. **[Feedforward](glossary.md#feedforward)** adds command computed from the reference alone, so the controller anticipates motion:

- Velocity feedforward (`KVFF · v_ref`), in proportion to the reference's velocity.
- Acceleration feedforward (`KAFF · a_ref`), in proportion to its acceleration, which supplies the force needed to accelerate the moving mass.
- Position feedforward (`KPFF1 · r`, plus a small quadratic term `KPFF0 · |r| · r`), the command a spring needs to hold the stage at position `r`.

When the feedforward is right, feedback only has to correct what the model got wrong.

## The PID law in this project

The PID blocks (SERVO_PID, and the reference PID it was derived from) compute, every 100 µs:

```
u(k) = KP·e(k) − KV·v(k) + i(k) + KD·Δe(k)
       + KVFF·v_ref(k) + KAFF·Δv_ref(k) + KPFF1·r(k) + KPFF0·|r(k)|·r(k)
```

| symbol | meaning | units in the block |
|---|---|---|
| `e(k)` | following error, reference minus position | nm |
| `v(k)` | measured velocity, position change since the last tick | nm per tick |
| `i(k)` | integral: the sum of `KI·e` over ticks, clamped to ±`MAX_INTEGRAL`, and only accumulated while the reference is moving | output counts |
| `Δe(k)` | change in error since the last tick | nm |
| `v_ref(k)` | reference velocity | nm per tick |
| `Δv_ref(k)` | change in reference velocity (an acceleration) | nm per tick² |
| `r(k)` | the reference itself, absolute | nm |
| `u(k)` | the command, clamped to ±`MAX_OUTPUT` | DAC counts |

Two terms work on a finer internal scale: per unit of gain, `KD` and `KPFF0` act 1024 times more strongly than the formula suggests, because the block applies them to positions in units of 1/1024 nm. [Tuning](tuning.md) gives the exact definition of every term.

The gains are registers on the block (`KP_I`, `KV_I` and so on) and are stored in **[fixed point](glossary.md#fixed-point)**, so each value is rounded to the nearest step the register can hold. See [the rig file](rig.md) for where gains are set, and [tuning](tuning.md) for how janus searches for good ones.

## Why loops oscillate: resonance and delay

Real structures have **[modes](glossary.md#mode)**, natural frequencies at which they ring. A lightly damped mode produces a sharp **[resonance](glossary.md#resonance)**: near that frequency a small push gives a large motion. Every loop also has **[latency](glossary.md#latency)**: the encoder is read, the command computed and the amplifier updated, each with a delay.

A feedback loop becomes unstable when, at some frequency, the signal travelling round the loop comes back as large as it went out and delayed by half a cycle. It then reinforces itself instead of cancelling. Resonances and delay both push loops towards that point, which is why gains cannot simply be raised until the error disappears. The practical consequences are:

- Each stage has gains above which it rings or runs away.
- The fastest motion a loop can follow (its **[bandwidth](glossary.md#bandwidth)**) is limited by its resonances and delay.
- A controller tuned for one stage may be unstable on another.

## Measuring the plant: frequency response

A **[frequency response](glossary.md#frequency-response)** describes, for each frequency, how much a sinusoidal command is amplified and delayed on its way to the measured position. It is measured as an **[FRF](glossary.md#frf)** by playing an **[excitation](glossary.md#excitation)** (here a **[multisine](glossary.md#multisine)**, many sine waves at once) in open loop and comparing input and output. Resonances appear as peaks, and the phase shows the delay.

Because the axes are mechanically coupled, a command to one axis also moves the others a little. janus therefore measures the response from each axis's command into every axis. Fitting a mathematical model to those measurements is **[system identification](glossary.md#system-identification)**. The model can then predict closed-loop behaviour in simulation before anything is tried on the hardware. See [plant models](plant-models.md).

## Other controllers

- An **[LQR](glossary.md#lqr)** computes its gains from a plant model, trading error against effort. It uses every axis's state at once, so it can handle coupling between axes.
- An **[NN controller](glossary.md#nn-controller)** is a small neural network trained, in simulation or on recorded data, to choose commands. It runs in the FPGA like the others. See [NN controllers](nn-controllers.md).
- **[Bayesian optimisation](glossary.md#bayesian-optimisation)** is a way of searching for good PID gains automatically, scoring candidates in simulation and then on the stage. See [tuning](tuning.md).

## Judging a controller

janus scores a run by its following error over the part of the run that matters (the "scored" window), per axis and as a total across axes:

- **[RMS](glossary.md#rms)** error: the typical size of the error.
- **[Percentiles](glossary.md#percentile)** of the absolute error, such as p95 and p99, and the worst value.
- The **[noise floor](glossary.md#noise-floor)**: the error while holding still, the best a controller can do on this stage.

Comparisons are made in **[sessions](glossary.md#session)**, which play the same references under each controller, interleaved and repeated, so that slow drifts in the stage affect all controllers alike. See [closed-loop runs](closed-loop.md) and [analysis](analysis.md).
