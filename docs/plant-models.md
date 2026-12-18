# From measurements to a plant model

A [plant](glossary.md#plant) model describes what the [stage](glossary.md#stage) does with a [command](glossary.md#command): for every axis's command, how every axis's position responds. Building one from measurements is called [system identification](glossary.md#system-identification). janus uses plant models to check that a command stays inside the stage's travel before it is played, to tune [PID](glossary.md#pid) gains in simulation, to predict how an [NN controller](glossary.md#nn-controller) will behave in [closed loop](glossary.md#closed-loop), and as the training plant for nn-motion-control.

This page first gives the whole workflow as numbered steps, then explains each piece. The capture commands themselves, their safety checks and their file formats are described in [capture.md](capture.md). If terms such as frequency response or resonance are new, read [control-primer.md](control-primer.md) first.

## The workflow

Every command below that drives the stage runs its own pre-flight checks and refuses to start if one fails. Read [safety.md](safety.md) before the first run on real hardware. The example configs live in `examples/`.

1. **Check the CK3M.** The CK3M must pass each axis's command to its amplifier unchanged, at a servo rate at least the open-loop command rate. See [ck3m.md](ck3m.md).

   ```
   uv run janus-motus ck3m status examples/ck3m.toml
   ```

2. **Measure the noise floor**, so later responses can be judged against it.

   ```
   uv run janus-motus noise examples/noise.json --label "amp on"
   ```

3. **Find the travel and the static gains.** This sets the limits every later command is checked against.

   ```
   uv run janus-motus travel examples/travel.json --dry-run
   uv run janus-motus travel examples/travel.json
   ```

   Copy the results from its `report.md` into the rig file (see [rig.md](rig.md)): each axis's static gain into `um_per_count`, the measured ends into `stops_um`, and the suggested `safe_offset`. See [Travel and static gains](#travel-and-static-gains).

4. **Take a first look** at one axis's frequency response.

   ```
   uv run janus-motus preview examples/recon.json
   uv run janus-motus recon examples/recon.json
   ```

5. **Profile every axis** across the whole frequency range, in bands, and stitch the bands.

   ```
   uv run janus-motus profile examples/profile.json --axes x,y,z --dry-run
   uv run janus-motus profile examples/profile.json --axes x,y,z
   ```

   The run directory's `<axis>_stitched.npz` files are the measured plant. See [Frequency response estimation](#frequency-response-estimation) and [Stitching bands](#stitching-bands).

6. **Check for nonlinearity.** Profile again with phase sets, and optionally at another level.

   ```
   uv run janus-motus profile examples/profile_bla.json --axes x,y,z
   uv run janus-motus profile examples/profile.json --axes x,y,z --level 0.5
   ```

   See [Nonlinearity check: phase sets](#nonlinearity-check-phase-sets).

7. **Point the rig at the profile.** In the rig file, set the plant section to the measured response (see [The rig's plant section](#the-rigs-plant-section)):

   ```toml
   [plant]
   kind = "frf"
   baseline = "runs/profile/<run>"
   ```

8. **Record a campaign** of varied open-loop data, with the profile run as its `baseline`.

   ```
   uv run janus-motus campaign examples/campaign.json --dry-run
   uv run janus-motus campaign examples/campaign.json
   ```

   See [The campaign as training data](#the-campaign-as-training-data).

9. **Fit a modal model** to the profile's stitched responses.

   ```
   uv run janus-motus sim fit examples/runs/profile/<run> --out examples/runs/stage_sim/model.npz
   ```

   See [sim fit](#sim-fit-vector-fitting-a-modal-model).

10. **Export it as a training plant** for nn-motion-control.

    ```
    uv run janus-motus sim export-plant --model examples/runs/stage_sim/model.npz --out nn/plants/modal-<date>
    ```

    See [sim export-plant](#sim-export-plant-the-training-plant).

11. **Check the model against the stage**, by replaying a hardware session's injection items in simulation and comparing the two analyses.

    ```
    uv run janus-motus sim replay examples/session_inject.json --model examples/runs/stage_sim/model.npz
    ```

    See [sim replay](#sim-replay).

12. **Use the model**: point a tuning config's `plant` at it ([tuning.md](tuning.md)), predict an NN's closed loop from the profile ([nn-controllers.md](nn-controllers.md)), and move the data to the training machine with `export` ([capture.md](capture.md#moving-runs-between-machines)).

## Frequency response estimation

A [frequency response](glossary.md#frequency-response) ([FRF](glossary.md#frf)) says, for each frequency, how large the output motion is per unit of input (the gain, here nm of position per DAC [count](glossary.md#count) of command) and how far it lags (the phase). With three axes there are nine responses: each command into each position. The diagonal ones (x command to x position) are the driven responses, the others are cross-coupling.

`recon` and `profile` estimate the response from the [excitation](glossary.md#excitation) they played and the positions they captured. Both estimators read the command actually played (the captured PGEN output), not the design, so anything lost on the way from the table to the amplifier is accounted for.

**Multisine (the measurement).** A [multisine](glossary.md#multisine) is periodic and every line sits exactly on a DFT bin of one period, so the response can be measured line by line without leakage (`periodic_frf` in `src/janus_motus/frf.py`):

1. The position is high-passed at half the lowest line frequency over the whole record, with no phase lag. Open loop, the stage wanders slowly, and a period that ends away from where it began would leak a step into every bin. Nothing was excited below that frequency, so nothing is lost.
2. The record after the settle periods is cut into whole periods (at most `periods` of them, so the fade-out is left out). Each period is Fourier transformed.
3. The cross-spectrum and the command's auto-spectrum are averaged over the periods, and H = S_xy / S_xx is taken at the excited lines only.
4. Each line's SNR compares the period-averaged response with its standard error (how much it scatters from period to period). A line counts as seen at 20 dB or more. A line the stage did not visibly answer shows up as low SNR, whatever the other lines did.
5. Coherence across periods (a measure of repeatability, 1 for a perfectly repeatable line) and the noise floor (the median output power at the bins that were not driven) are also kept.

The report also checks that every line reached the amplifier: the captured command's amplitude at each line must be within 5 % of its design after allowing for PGEN's hold between steps (see [capture.md](capture.md#command-rate-and-capture-rate)).

**Chirp (the quick look).** A logarithmic sine sweep is analysed with a Welch estimator: 4,096-sample Hann-windowed segments with 50 % overlap, the averaged cross-spectrum over the input's auto-spectrum, kept only over the swept band. The report gives the share of bins with coherence of 0.9 or more in each 1-2-5 frequency band, and lists [resonance](glossary.md#resonance) peaks only where the estimate is coherent.

The estimates are saved as `<axis>_<kind>_frf.npz` with `freqs` and complex `H_<out>` in nm per count. The full file layout is in [capture.md](capture.md#frequency-response-files).

## Stitching bands

One multisine cannot cover the whole range well. The stage moves microns per count at a few hertz and picometres per count at several kilohertz, and a single excitation strong enough for the top of the range would drive the bottom past its limits. A profile therefore plays several bands, each with its own amplitude, pre-emphasis and, at high frequencies, a raised envelope (see [capture.md](capture.md#recon)), and stitches them.

Bands that use `lines_per_octave` share one logarithmic grid anchored at 1 Hz (2^(k/lines_per_octave) Hz, snapped to the DFT grid), so two bands of the same density hit exactly the same frequencies where they overlap. Stitching (`stitch` in `src/janus_motus/profile.py`) then works line by line:

- For every output and every line, the response is taken from the band that saw that line with the highest SNR. Which band was used is recorded per line.
- Every pair of bands is compared on the lines they share and both saw: the median gain ratio and median phase difference. The report says they agree when the gain ratio is within 10 % of 1 and the phase within 5 degrees, and DISAGREE otherwise. Disagreement points at a problem in the measurement (for example the command and capture clocks not started together).

The stitched response of each driven axis is written to the profile run directory:

| File | Content |
|---|---|
| `<axis>_stitched.npz` | `freqs`, `bands` (band names), and per output `H_<out>` (complex, nm per count), `snr_db_<out>`, `band_<out>` (index into `bands` for each line). With phase sets also `noise_db_<out>`, `distortion_db_<out>`, `distortion_detected_<out>` |
| `<axis>_stitched.csv` | `freq_hz`, then per output `<out>_band`, `<out>_nm_per_count`, `<out>_phase_deg`, `<out>_snr_db` (and the three distortion columns when present) |
| `<axis>_stitched_<out>.svg` | Bode plot coloured by source band, with each line's SNR |
| `<axis>_nonlinear_<out>.svg` | Noise and distortion levels per line, when any band had phase sets |

A profile run that drove all three axes, so that it holds `x_stitched.npz`, `y_stitched.npz` and `z_stitched.npz`, is the complete measured 3x3 plant. It is what the rest of this page calls the baseline.

## Nonlinearity check: phase sets

A linear plant answers each frequency independently and in proportion to the input. Real stages are only approximately linear. The best linear approximation (BLA) is the linear model that fits a nonlinear system best for a given class of input, and the question is how much of the response it leaves unexplained.

Playing the same multisine with several independent sets of random phases separates the two things that make an estimate scatter (`best_linear_approximation` in `src/janus_motus/frf.py`):

- **Noise** changes from period to period. It is measured within each phase set from its period-to-period scatter (its SNR).
- **Nonlinear distortion** stays the same from period to period (the input is periodic) but changes when the phases change. It shows as spread between the phase sets beyond what their noise explains.

Set `phase_sets` (and optionally `phase_seed`) in a band's `multisine` section, as in `examples/bla_low.json`, `bla_mid.json` and `bla_high.json` (used by `examples/profile_bla.json`). Every set has exactly the same lines and amplitudes, differs only in phase, and is crest-optimised from its own random start. Each set is one capture (`<axis>_multisine_p<n>.h5`).

For each line and output, the BLA is the mean of the sets' complex estimates. The noise variance comes from each set's SNR, the total variance from the spread across sets, and the distortion is their difference. Distortion counts as detected on a line when the spread exceeds what noise explains at 95 % confidence (a chi-squared test with 2(M-1) degrees of freedom for M sets). Both levels are reported in dB relative to the response, scaled to one set's estimate, so a distortion level of -30 dB says a linear model leaves about 3 % of a multisine's response unexplained on that line. With one phase set, distortion cannot be told from noise and the report says so.

The BLA is written where a single multisine's estimate would be (`<axis>_multisine_frf.npz`), so stitching reads either alike, and the distortion levels are carried into the stitched files.

Two further checks are available:

- **Level.** `profile --level` scales every band's amplitude. For a linear plant, the response in nm per count is the same at every level, so comparing two profiles at different levels (for example the `<axis>_stitched.csv` files) shows amplitude-dependent behaviour. `examples/level_500.json` and `examples/level_2000.json` compare two envelopes for one high band with `recon`.
- **Random-odd multisines.** A campaign multisine segment with `odd_group` > 1 excites only odd bins, with one in every `odd_group` left out at random. Even-order distortion appears on the even bins and odd-order distortion on the left-out bins. janus's own record check evaluates only the excited lines, and the empty bins are in the raw capture for later analysis.

## Travel and static gains

The stage is a [flexure](glossary.md#flexure) on springs: a held command holds the stage at a proportional offset. The frequency response at its lowest line is not a clean static gain (the lowest lines sit on the rise of the suspension resonance), so the static gain is measured separately with slow ramps by `travel` ([capture.md](capture.md#travel)).

The first level of every end search plays a small command (`start_counts`) well inside the travel. Its held displacement over its command is that axis's static gain, kept as `k_um_per_count` in `result.json` and shown in the report as nm per count. It also gives the cross-axis terms (how far the other axes moved). The searches then find each end stop and every corner.

Four rig file fields per axis record the outcome (see [rig.md](rig.md)):

| Field | Meaning | Used by |
|---|---|---|
| `um_per_count` | Static gain near rest, µm of stage per count | The `linear` plant kind |
| `stops_um` | The end stops, µm from rest, `[negative, positive]` | Campaign motion prediction, the `linear` plant's clipping |
| `safe_offset` | The largest constant command a campaign may hold the axis at, one number or `[negative, positive]` | Campaign offsets, `moves` and `sweep` ranges |
| `travel_search` | The most the travel search may ever command | `travel` |

## The campaign as training data

A frequency response describes a linear plant at small amplitude around rest. A data-driven plant model (for example a neural network trained in nn-motion-control) also needs to see the stage held at different positions, under several axes at once, under steps and noise, at several levels, and over time. The `campaign` command records exactly that ([capture.md](capture.md#campaign)):

- multisine records at several levels, realisations and held offsets across the travel,
- multi-axis (`mimo`) records, band-limited noise, point-to-point moves and slow sweeps,
- quiet records (the noise floor with the amplifiers on),
- PID drives, so the data includes the stage under feedback,
- reference bands repeated through the session, so the report can show drift.

Every record's command is reproducible from its seed and stored exactly (`<stem>_lines.npz` or `<stem>_signal.npz`, plus a SHA-256 of the table played), and `records.csv` indexes every capture with what was played, when, and whether anything went wrong (stopped, dropped samples, encoder links lost, scaled down). The campaign checks each multisine record against the baseline profile (`vs_baseline` in each record's JSON: gain ratio and phase difference per frequency region), which shows whether the stage behaves differently at that offset or level.

janus does not train data-driven plant models itself. It records and indexes the data, and `export` moves it to the training machine.

## The rig's plant section

The rig file's optional `[plant]` section names the model janus predicts and simulates the stage with (`PlantSpec` in `src/janus_motus/rig/plant.py`). Every plant answers one question: given each axis's command (DAC counts at a sample rate), what is each axis's displacement in µm from rest. There are two kinds.

**`kind = "frf"`: the measured response.**

| Field | Meaning |
|---|---|
| `baseline` | A profile run directory holding `<axis>_stitched.npz` for every rig axis. Relative paths resolve from the rig file's directory |

The plant plays commands through all nine measured responses by FFT, with zero padding so the end of a record does not wrap onto its start. Between lines the gain and unwrapped phase are interpolated. Below the lowest line the gain is held at its value there and the phase runs linearly to zero at DC, which overstates the static gain a little (a conservative choice). Above the highest line the gain is zero.

**`kind = "linear"`: a static gain with one mode.**

| Field | Default | Meaning |
|---|---|---|
| `coupling` | none | A full µm-per-count matrix, rows the moved axis. Without it the gain matrix is diagonal, from each axis's `um_per_count` (which every axis must then have) |
| `mode_hz` | 0 | A second-order low-pass [mode](glossary.md#mode) with unit static gain applied to each command before the gain matrix. 0 means static |
| `zeta` | 0.1 | The mode's [damping](glossary.md#damping) ratio |
| `stops` | true | Clip each axis's position to its `stops_um` |
| `noise_um` | 0 | RMS of Gaussian sensor noise added to the output |

The linear kind is meant for tests and quick checks: the simulated board in the test suite plays the rig's plant, so tests derive their expectations from the rig's own measured figures. Any other `kind` is refused when the rig file is loaded.

The campaign does not use `[plant]`. It predicts its records' motion through its own `baseline` profile, with the same measured-response model as the `frf` kind.

## sim fit: vector fitting a modal model

The stitched FRFs are a table of numbers at discrete frequencies. A simulation that steps through time needs a model with state. `sim fit` turns the table into a modal model: a sum of resonant modes, each a complex [pole](glossary.md#pole) (frequency and damping) with a residue (how strongly each command excites it and each position shows it).

```
uv run janus-motus sim fit examples/runs/profile/<run> --out examples/runs/stage_sim/model.npz --pairs 40 --f-hi 6000 --min-damping 0.01
```

What it does (`fit_stage` in `src/janus_motus/stage_sim.py`):

1. Reads the 3x3 response from the profile run's `x_stitched.npz`, `y_stitched.npz` and `z_stitched.npz`. The profile must have driven all three axes.
2. Keeps the lines from 5 Hz to `--f-hi` (default 6,000 Hz).
3. Removes two timing effects that the measured FRF contains but the closed-loop simulation models itself: the command's offset against the capture samples (12.5 µs with a 20 kHz command captured at 40 kHz) and the encoder's average staleness at that capture rate (33 µs). The delay removed is recorded in the model.
4. Fits all nine elements with common poles by vector fitting (the Gustavsen and Semlyen method, numpy only): `--pairs` complex pole pairs (default 40), started log-spaced across the band and relocated over 12 iterations, with no pole damped less than `--min-damping` (default 0.01). Each element is weighted by the geometric mean of the two diagonal responses it couples, so every element is fitted to the same relative accuracy.
5. Solves the residues and a direct (frequency-independent) term, and measures the fit.

It prints the number of poles, the median and 95th percentile relative error over all elements and lines, and the worst diagonal error in dB over 40 to 400 Hz. A pole left at the damping floor means its damping was bounded, not identified (a peak sharper than the measurement's line spacing fits as the floor). The `tune mode-id` command measures such a mode's true damping on the stage, and a tuning config can apply that correction to the model ([tuning.md](tuning.md)).

When `BASELINE` is omitted, the command falls back to a profile run path hard-wired in the source (`examples/runs/profile/20261015-141040`), so name the run explicitly.

**The model file** (`model.npz`), command in DAC counts to position in nm:

| Array | Shape | Meaning |
|---|---|---|
| `poles` | [N] | Upper-half-plane poles, rad/s |
| `residues` | [out, in, N] | Residue of each pole for each command-to-position path |
| `direct` | [out, in] | Direct term |
| `info` | JSON string | `baseline`, `f_lo`, `f_hi`, `pairs`, `delay_removed_s`, `min_damping`, `rel_error_median`, `rel_error_p95`, `diag_error_db_max_40_400` |

The response is H(s) = Σ r/(s − p) + Σ r*/(s − p*) + direct. In time, each mode's state obeys z' = p z + u and the position is 2 Re(Σ r z) + direct · u, so the state can be advanced exactly over any interval in which the command is held. The simulation uses this to step event by event on a 1 µs grid.

## sim export-plant: the training plant

```
uv run janus-motus sim export-plant --model examples/runs/stage_sim/model.npz --out nn/plants/modal-<date>
```

Writes the fitted model together with the timing of the NN loop as deployed, in the form nn-motion-control's modal plant reads. The output directory gets:

| File | Content |
|---|---|
| `model.npz` | A copy of the fitted model |
| `timing.toml` | `servo_rate_hz` (10,000), `compute_s` (13 µs from a tick to its command reaching the stage, held to the next), `encoder_update_hz` (15,150), `encoder_phase` (0.3 of an update period after t = 0), `count_nm` (0.256), `poll_s` (PandA's 1 µs encoder poll) |
| `vector.npz` | A reference vector any implementation must reproduce: `command` (4,000 ticks of random whole-count steps, each held 1 to 7 ticks, standard deviation 200 counts per axis), `sampled_nm` (the position at the latest encoder update at or before each tick, before rounding to counts) and `at_tick_nm` (the position at each tick) |
| `entry.toml` | The `nn/plants` record: `kind = "plant"`, `name`, `description`, `rate_hz`, `axes`, `units`, and a `[source]` table with the model path, baseline, pole count, median relative error, damping floor and `made_with` |

The default `--out` is `nn/plants/modal-20261210`, an existing plant, so give a new directory name rather than overwriting it. In nn-motion-control, point a controller training config's `modal_plant` at the directory to train on the loop as deployed.

`nn/plants/` holds two kinds of entry, each described by its `entry.toml`: modal plants written by this command (`modal-<date>/`), and learned plants imported from nn-motion-control (for example `tcn-linskip-fp32-e2/`, a checkpoint with its training config and system description). janus's own commands read the modal `model.npz` files.

## sim replay

```
uv run janus-motus sim replay examples/session_inject.json --model examples/runs/stage_sim/model.npz
uv run janus-motus sim replay examples/session_inject.json --select rest --ideal-encoder --out examples/runs/stage_sim/ideal
```

Runs every inject item of a [session](glossary.md#session) config through the simulated closed loop and records it the way the hardware session would, then runs the same injection analysis as [`nn injection`](cli.md#nn-injection). The two analyses can then be compared line for line, which is the most direct check that the model, the NN and the loop timing together behave like the stage.

The simulated loop is the [bit-exact](glossary.md#bit-exact) NN (from `nn/controllers/<name>`, or any directory holding an `export.json`) stepping at 10 kHz on the encoder's latest report in whole counts, its command reaching the stage 13 µs later and held to the next, and the encoder reporting at 15.15 kHz on PandA's 1 µs poll.

| Option | Meaning |
|---|---|
| `CONFIG` | A session config with inject items |
| `--model` | The fitted model (default `examples/runs/stage_sim/model.npz`) |
| `--controller` | The NN controller (default: the session config's) |
| `--out` | Output directory (default `examples/runs/stage_sim/<session name>`) |
| `--select` | Only items whose names contain this text |
| `--ideal-encoder` | An idealised encoder: a fresh position every 1 µs and counts of 0.001 nm, to separate the encoder's effect from the rest |

The output directory holds `session.json` (marked `simulated`) and, per item, `<item>/nn_run.h5` (reference, position and NN output datasets named as the hardware capture names them) and `<item>/result.json`. Items run in parallel, one process each. Nothing touches hardware. Sessions and the injection analysis are described in [closed-loop.md](closed-loop.md) and [analysis.md](analysis.md).

## How the plant is used later

| Use | Model | Where |
|---|---|---|
| Keeping campaign records inside the travel | The campaign's `baseline` profile (measured FRF) | [capture.md](capture.md#campaign) |
| Simulated board in the test suite | The rig's `[plant]` | [development.md](development.md) |
| Tuning SERVO_PID gains in simulation (`tune sim`, `tune check-sim`, and every candidate in `tune hw` vetted in simulation first) | A fitted `model.npz`, named by the tuning config's `plant` (default `../nn/plants/modal-20261210/model.npz`), optionally with measured mode corrections | [tuning.md](tuning.md) |
| Predicting where an NN's closed loop rings (`nn linearize`) and analysing injection runs (`nn injection`) | The profile's stitched FRFs, given with `--baseline` | [nn-controllers.md](nn-controllers.md) |
| Replaying sessions in simulation (`sim replay`) | A fitted `model.npz` | [sim replay](#sim-replay) |
| Training NN controllers on the loop as deployed | An exported plant directory in `nn/plants/` | nn-motion-control |
