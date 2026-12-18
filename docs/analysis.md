# Analysis: reports, figures and comparisons

This page explains how janus turns the files a run leaves on disk into
numbers and figures. Every command here reads [run records](glossary.md#run-record)
that already exist. None of them contacts the PandA or the CK3M, with one
exception: the desktop app's **Run recon** button, described under
[`gui`](#gui-the-desktop-app), drives the stage.

| Command | Reads | Writes |
|---|---|---|
| [`analyse`](#analyse-re-analyse-one-capture) | a drive, injection or recon capture | `reanalysis.md` and a plot beside the capture (recon: rewrites the run's analysis) |
| [`plot`](#plot-the-interactive-viewer) | one capture | nothing but remembered line styles (an interactive window) |
| [`gui`](#gui-the-desktop-app) | an experiment config | preview files, or a recon run if asked |
| [`report`](#report-the-session-following-error-report) | a [session](glossary.md#session) | `<session>/report/` |
| [`figures`](#figures-presentation-figures-for-a-comparison-session) | a session | `<session>/figures/` |
| [`nn compare`](#nn-compare-an-nn-drive-run-against-pid-drive-runs) | an NN run made from a drive config, and drive runs | `comparison.md` and a plot in the NN run |
| [`nn linearize`](#nn-linearize-predicted-closed-loop-sensitivity) | an [NN controller](glossary.md#nn-controller) export and a profile run | `prediction.json`, `prediction.md`, `sensitivity.png/.svg` |
| [`nn injection`](#nn-injection-measured-against-predicted-response) | a session with inject items | `<session>/injection/` |

The full option lists are in the [command-line reference](cli.md). How the
runs themselves are recorded is covered in [capture.md](capture.md) (open-loop
captures) and [closed-loop.md](closed-loop.md) (drive, sessions and NN runs).
The NN-specific background is in [nn-controllers.md](nn-controllers.md).

## Conventions shared by every analysis

### The error and its sign

The [following error](glossary.md#following-error) is how far the stage is
from where it was asked to be. Everywhere in janus it is

```
error = reference − position        (nanometres)
```

where the [reference](glossary.md#reference) (or
[setpoint](glossary.md#setpoint)) is what the [controller](glossary.md#controller)
was asked to follow and the position is what the [encoder](glossary.md#encoder)
measured. A positive error means the stage is below the reference (behind
it, on a positive move). A negative error means it is above (ahead of) it.

### Units

- Raw positions are encoder [counts](glossary.md#count). The rig file's
  `pm_per_count` converts them (256 pm, so 0.256 nm per count, on the rig in
  the examples). The session report and the presentation figures use a fixed
  0.256 nm per count and a fixed 10 kHz sample rate rather than reading the
  rig file. The drive analysis, the session's own scores and the viewer read
  the rig file.
- The PID's setpoint is in its own units. The rig file's `[pid]` section
  says how many picometres one setpoint unit is, and the drive analysis
  converts each signal with its own scale before subtracting (see
  [the scale check](#the-scale-check)).
- Closed-loop records (sessions, `nn run`, `nn suite`) express positions as
  micrometres or nanometres from the [rest](glossary.md#rest): the encoder
  reading measured just before the run, subtracted from both reference and
  position.
- Commands and controller outputs are [DAC](glossary.md#dac) counts.

### Which samples are compared

In a closed-loop record (`nn_run.h5`), capture sample `s` holds the
reference and the position the controller acted on in the same tick, so the
error is formed sample by sample with no shift. The reference table's row
`r` appears in capture sample `r + 1`. A run's *scored rows* (the `scored`
field of its `result.json`, written by a session) are given as table rows
`[a, b]`, or as a list of such spans for a path in several pieces, and are
scored as capture samples `a + 1` to `b` inclusive. Samples beyond the end
of the capture (which can end one sample short) are dropped. The scored rows
are the path itself: the holds at rest, lead-ins and fades around it are not
scored.

In a drive capture (`<axis>_trajectory.h5`), the first sample is dropped
(PCAP's opening row carries the arming state, not a trajectory point) and
the setpoint and encoder are compared over their common length.

### Statistics used throughout

All statistics are computed with numpy over the selected samples:

| Name | Definition |
|---|---|
| mean | arithmetic mean of the signed error |
| std | standard deviation of the signed error, population form (divides by N) |
| [RMS](glossary.md#rms) | `sqrt(mean(e²))`. It includes the mean, so RMS² = mean² + std² |
| min, max | smallest and largest signed error |
| peak-to-peak | max − min |
| \|e\| percentile pN | the Nth [percentile](glossary.md#percentile) of the absolute error (numpy's default linear interpolation) |
| worst | the largest \|e\| |
| signed band N % | the central N % of the signed error: from its (100 − N)/2 to its (100 + N)/2 percentile. Its width is upper − lower |
| percentile range N (one-sided) | p_N − p_0 of the signed error: from the minimum to the Nth percentile. Not a central band. Used by the drive analysis and the viewer, matching the window statistics of an earlier rig GUI so numbers compare with existing benchmarks |
| max range | max − min, the same as peak-to-peak |

## analyse: re-analyse one capture

```
uv run janus-motus analyse examples/drive.json
uv run janus-motus analyse examples/drive.json examples/runs/drive_x/<run>
uv run janus-motus analyse examples/drive.json path/to/x_trajectory.h5 --axis x --window 4:10
```

`analyse` repeats the analysis of a run already on disk, without hardware,
so a changed metric or plot can be applied to an old run. Options:
[cli.md#analyse](cli.md#analyse).

The second argument may be a capture file, a run directory holding exactly
one `.h5` file, or `latest` (the default), which follows the `latest` link
in the config's run folder. A run directory with several captures must be
named down to the file.

What it does depends on the capture:

| Capture | Recognised by | Written |
|---|---|---|
| recon run directory | it holds `<axis>_chirp.h5`, `<axis>_multisine.h5` or `<axis>_multisine_p<n>.h5` | the run's plots, data and `report.md` are rewritten in place. The first report is kept once as `report_original.md`. Each excitation is rebuilt from the config and must equal the waveform the run saved, so an edited config is refused. See [capture.md](capture.md) |
| drive capture | file name ends `_trajectory.h5` | `<axis>_following_reanalysed.svg` and `reanalysis.md` beside the capture |
| injection capture | file name ends `_injection.h5` | `<axis>_injection_reanalysed.svg` and `reanalysis.md` beside the capture |

The run's own `report.md` is never touched by a drive or injection
re-analysis. Any other file name is refused, because the kind of run cannot
be told from the datasets (PCAP keeps its capture settings between runs).
`--axis` picks the axis (default: the config's first). `--window` applies to
drive captures only.

### Drive capture metrics

For a drive run (see [closed-loop.md](closed-loop.md)) the setpoint (PID
units × nm per setpoint unit) and the position (counts × nm per count,
divided by the encoder's capture SCALE when it was captured scaled) are both
converted to nanometres, then `error = setpoint − position`. The report
section for the axis contains:

- **Samples**, duration and the capture rate (measured from `PCAP.TS_START`).
- **RMS following error** over the whole capture, in nm and in counts.
- **Settled RMS**: the RMS with the first and last 10 % of the samples
  removed (the middle 80 %), since the ramps dominate the whole-run figure.
- **Peak** (the largest \|e\|) and **peak-to-peak**.
- The [scale check](#the-scale-check).
- **Output at its cap**: the fraction of samples where \|loop output\| is at
  or above the output limit (the PID's `MAX_OUTPUT_I`, or the LQR watchdog's
  `abort_output` for an LQR-driven run). Above 50 % the report warns that the
  error measures [saturation](glossary.md#saturation), not tracking.
- **Feedback link** lines: for each encoder the rig uses, whether its
  `INENC<n>.CONN` bit dropped during the capture (how often, for how long,
  the first and the longest dropout), and how often its clock line was
  caught mid-read (informational only). A dropout freezes the PandA's
  reading, so motion across one is not a tracking measurement. Dropouts are
  shaded on the plot.
- A **window statistics** block: N, the window, mean, std, the one-sided
  80, 90 and 95 % percentile ranges (each also quoted as ± half) and the max
  range. The window is `--window START:END` in seconds if given, else the
  config's `window` field, else the middle 80 % of the run.
- **CK3M-report-style lines**: mean, min, max and span over the same window
  at the capture rate, and again decimated to 10 kHz and 5 kHz (every 2nd or
  4th sample, for example) where the capture rate is a whole multiple of
  them.
- A table of the headline metrics in nm and counts: `rms`, `settled_rms`,
  `peak`, `mean`, `std`, `peak_to_peak`, `p80_range`, `p90_range`,
  `p95_range` (the one-sided ranges over the whole run).

If the capture recorded an LQR shadow, its section is appended. The plot
shows the setpoint and the measured position, the error with ± RMS lines
and, when the loop output was captured, the output with its cap.

#### The scale check

Setpoint and encoder are in different raw units, and a wrong scale makes
good tracking look like a large error. When the setpoint moved, janus fits
the encoder counts moved per setpoint unit (a least-squares slope) and the
correlation between the two. If the correlation is at least 0.99 and the
fitted ratio differs from the rig file's by more than 2 %, the report warns
that the nm figures are wrong and to check `pm_per_count` and the `[pid]`
`setpoint_pm`. Below 0.99 the check says the stage did not track cleanly
enough to judge. The SCALE the encoder was captured with is read from the
capture (janus records it), or inferred from the data for older captures.

### Injection capture metrics

An injection test (`inject`, see [closed-loop.md](closed-loop.md)) adds a
known offset to the position the PID sees. Its report gives the injected
range and a **response slope**: the least-squares slope of the stage
position against the injected offset, fitted on 0.5 s block means (raw
samples are far from independent), with its standard error. A slope of −1
means the stage followed the whole injection, 0 means it did not respond.

## plot: the interactive viewer

```
uv sync --extra gui
uv run janus-motus plot examples/drive.json
uv run janus-motus plot examples/drive.json path/to/x_trajectory.h5 --axis x
```

Opens one capture in a window (PySide6 and pyqtgraph, installed by the `gui`
extra). The capture argument resolves as for `analyse`. Options:
[cli.md#plot](cli.md#plot).

**Series.** Every one-dimensional dataset in the file except the time base
and the packed bit words is listed under *Raw, as captured*, in its captured
units. Where the config's rig has a PID setpoint and an encoder for the
axis, janus also offers *Physical (nm)* series:

- drive captures: `setpoint (nm)`, `measured (nm)` and
  `following error (nm)` (setpoint − measured). These appear only if the
  scale check passes (fitted counts per setpoint unit within 2 % of the rig
  file). Otherwise the status bar says why and only raw series are offered,
  rather than mislabelled ones.
- injection captures: `injected (nm)` and `stage (nm)`, each relative to its
  first sample.

On opening, the nm setpoint and measured series are shown, or for a raw-only
file the PGEN output and the first encoder. If nm and raw series share the
axes, the status bar warns that their numbers are not comparable.

**Mouse.** The wheel zooms, dragging pans, right-dragging stretches an axis,
and right-click offers view options. *Fit view* resets the view.

**Bounds.** The metrics and the spectrum cover a time window. It starts as
the *hold*: the longest span of at least 0.5 s where the setpoint sits still
away from its starting value (the plateau of a move out and back), or
failing that the longest still span of any kind. Type the bounds, press
*Hold* to reset them, or *Use view* to take them from the visible time range.

**Metrics.** With *Metrics* ticked, for each visible series of recorded
motion (the measured position, the following error, the stage, or a raw
`INENC` encoder) the panel shows N, mean, std, the one-sided 80, 90 and 95 %
percentile ranges and the max range over the bounds. Commands are not
summarised.

**FFT view.** Shows the single-sided amplitude spectrum of each visible
series over the bounds: mean removed, Hann-windowed (a taper that reduces
spectral leakage), and scaled so a sine of amplitude A reads A at its
frequency. *Log axes* switches both axes to log scale. With metrics on, the
panel gives each series' strongest line (frequency and amplitude).

**Line styles.** Colour, width and style per series are remembered by series
label in `plot_styles.json` in the config's run folder (`out_dir`), saved on
every change. An unreadable file is renamed to `plot_styles.unreadable.json`
and the viewer opens with defaults.

## gui: the desktop app

```
uv sync --extra gui
uv run janus-motus gui examples/recon.json
```

A window for an open-loop experiment config ([cli.md#gui](cli.md#gui)):

- choose the axis, the [excitation](glossary.md#excitation) (chirp or
  [multisine](glossary.md#multisine)) and the amplitude fraction
- a live preview of the command in counts against time, with the envelope
  dashed, and its line spectrum (the multisine's lines marked). The status
  line gives the peak against the envelope and the crest factor, or why the
  excitation cannot be built
- **Save preview record** writes the same preview files as the `preview`
  command
- **Run recon (drives the stage)** asks for confirmation, then runs a full
  recon with the chosen amplitude fraction. This routes PGEN into the DAC
  and moves the stage. Read [capture.md](capture.md) and
  [safety.md](safety.md) before using it.

The CK3M live view is a separate command, `ck3m gui`, described in
[ck3m.md](ck3m.md).

## report: the session following-error report

```
uv run janus-motus report examples/runs/session_compare/<run>
uv run janus-motus report <session> --no-gifs
uv run janus-motus report <session> --all-cases
```

Writes a following-error report for every item, case and controller of a
session ([cli.md#report](cli.md#report)). `session` runs it automatically at
the end unless given `--no-report`. If it fails there, the runs are kept and
the command can be run again on the session directory.

Run it from the same working directory the session ran from: `session.json`
stores each run's record path as it was written, which is relative when the
config's `out_dir` is.

### Signals

For each run (`nn_run.h5` and `result.json` in the run's record directory),
janus loads, for every axis the controller drives (`axes` in `result.json`):

- reference: that axis's PGEN output times `counts_per_unit` (1 for the NN,
  whose table is in counts, and the setpoint-to-count ratio for the PID), in
  counts
- position: the axis's `INENC<n>.VAL`, in counts
- both minus `rest_counts`, times 0.256 nm per count, giving µm from rest
- error: reference − position, in nm
- output: the controller's outputs (`NN1.OUT<i>` for the NN, `<loop>.OUTPUT`
  for the PID), in DAC counts

Only the scored samples are used. An axis counts as *moved* if its
reference spans more than 0.001 µm over those samples. An axis that is
driven but not moved is *held at rest* (the NN holding y and z on an x-only
path, for example). Tripped runs are left out.

### Metrics per run

For each driven axis (signed error, nm):

| Key in `metrics.json` | Meaning |
|---|---|
| `mean`, `std`, `rms`, `min`, `max`, `peak_to_peak` | as defined [above](#statistics-used-throughout) |
| `mean_abs` | the mean of \|e\| |
| `abs_p50`, `abs_p68`, `abs_p90`, `abs_p95`, `abs_p99`, `abs_p99.9` | percentiles of \|e\| |
| `abs_worst` | the largest \|e\| |
| `band68_lo`, `band68_hi`, `band68_width` (and the same for 90, 95, 99) | central signed bands |
| `power_0_50hz_share`, `power_50_150hz_share`, `power_150_300hz_share`, `power_300_5000hz_share` | the share of the error's power in each frequency band |
| `peak_hz` | the frequency of the error's strongest spectral line |
| `output_rms`, `output_max_abs` | RMS and largest \|output\| of that axis's controller output, DAC counts |

The spectrum terms need at least 64 samples. The error has its mean removed
and is Hann-windowed, the squared magnitude of its FFT gives the power at
each frequency, and each band's share is its power divided by the total
power excluding the zero-frequency bin (each band includes its lower edge
and excludes its upper).

For the **total**, the error norm across the driven axes at each sample,
`sqrt(e_x² + e_y² + e_z²)` (for one axis, \|e\|), which is never negative:
`mean`, `std`, `rms`, `p50`, `p68`, `p90`, `p95`, `p99`, `p99.9` and
`worst`. When some driven axes are only held, a second norm,
**total_moved**, is computed over the moved axes alone, so it compares like
with like against a controller that drives only those axes.

### Aggregation over repeats

Runs are grouped by (item, case, controller). For each metric the report
gives the mean over the repeats and the sample standard deviation (divides
by n − 1), shown as `mean ± std`. With one repeat only the value is shown.
For the bands the table shows the mean lower and upper edges.

### Files written

```
<session>/report/
  report.md
  line_matrix.png/.svg, drift_matrix.png/.svg, arcs_matrix.png/.svg   (where such items exist)
  <item>/<case>_<controller>/
    rep1/metrics.json, rep1/metrics.csv
    rep2/...
    run.svg, run.png        (repeat 1's figure)
    run.gif                 (repeat 1's animation)
```

Spaces in item and case names become underscores (the noise-floor runs are
under `floor_start` and `floor_end`). `metrics.json` holds the label, the
controller, the driven and moved axes, the scored duration in seconds and
the metrics above, keyed by signal (`x`, `y`, `z`, `total`, `total_moved`).
`metrics.csv` has one row per signal and one column per metric.

`report.md` starts with a header explaining the conventions, then has one
section per (item, case, controller) with `n` (the number of repeats), the
per-axis table (mean, std, RMS, mean \|e\|, the \|e\| percentiles, worst,
95 % and 99 % bands), the total table, and links to the figure and
animation.

**Figures and animations.** Repeat 1 of each group is drawn when the item
has at most 4 cases, or for every case with `--all-cases`. Animations are
skipped with `--no-gifs`, and always for noise-floor and inject items. Each
figure has:

- a path view: for one moved axis, reference and stage against time. For
  two, the plane at equal scale. For three, an equal-scale cube (drawn with y
  vertical). In the plane and cube views the stage is drawn at its error
  magnified by a labelled factor k (a 1-2-5 step chosen so the largest error
  shows at about 12 % of the path's span), because errors of nanometres are
  invisible on paths of hundreds of micrometres
- the reference's and the stage's speed (the stage's averaged over 2 ms)
- each driven axis's error with its 95 % band dashed and labelled
- the total error norm

Long runs are drawn as a min/max envelope per pixel bin, so no peak is lost.
The animation (150 frames at 15 frames per second) draws the same panels on
progressively and labels its playback speed against real time.

The groups are rendered in parallel, at most one process per core.

**Direction matrix.** Items named `<kind>_<direction>_<speed>mm_s`, where
kind is `line`, `drift` or `arcs`, direction is one or two signed axes
(`+x`, `-z`, `+x-z`) and speed is a number (for example `line_+x_0.5mm_s`),
are also gathered into a table per kind: for each controller and direction,
at each speed, the mean over repeats of the RMS and p99 \|e\| of the moved
axis (or of the moved axes' norm for a two-axis direction), and the share of
the error's power in 50 to 150 Hz and in 150 to 300 Hz over all driven axes
(each axis's share weighted by its error power). A figure per kind plots the
NN's values against speed. These sections are placed after the header.

**Injection section.** If the session has items whose names start with
`inject`, the [injection analysis](#nn-injection-measured-against-predicted-response)
runs too and the report links to it.

### What the session itself already wrote

The `session` command writes its own scores as it goes, before any report:
`session.json` (metadata and every run with its scores), `runs.csv` (one row
per run, one column per score) and `summary.md` (mean ± std per item, case
and controller, the [noise floors](glossary.md#noise-floor) and the
[trips](glossary.md#trip)). Those scores use the same scored samples and the
rig file's nm per count:

| Score | Meaning |
|---|---|
| `<axis> rms_error_nm` | RMS of the signed error |
| `<axis> p50_error_nm`, `p95_error_nm`, `p99_error_nm` | percentiles of \|e\| |
| `<axis> max_error_nm` | the largest \|e\| |
| `<axis> min_output`, `max_output` | the output's range, DAC counts |
| `3D rms_nm`, `3D p50_nm`, `3D p95_nm`, `3D p99_nm`, `3D max_nm` | the same over the norm across the moved axes, for items moving more than one axis |
| `drive ...` | for drive items, the [`nn compare` metrics](#metrics) prefixed with `drive` |

An axis the item does not move is tagged `<axis> (held)`. Sessions
themselves are described in [closed-loop.md](closed-loop.md).

## figures: presentation figures for a comparison session

```
uv run janus-motus figures <session>
uv run janus-motus figures <session> --no-gifs
```

Writes figures into `<session>/figures/` ([cli.md#figures](cli.md#figures)).
Each static figure is saved as PNG and SVG. Which figures are made depends
on the session's item names, as used in `examples/session_compare.json`:

| Condition | Files | Content |
|---|---|---|
| item `suite_x` | `pid_resonance_spiral_07.png/.svg` | case `spiral_07` under each controller (x, true scale), and for every repeat-1 `suite_x` case the stage/reference amplitude ratio at the reference's strongest frequency, against that frequency (cases under 0.2 µm peak-to-peak or below 1 Hz skipped), with the PID's largest ratio labelled |
| item `drive` | `drive_error.png/.svg` | the reference and each controller's x error over the run (repeat 3), the 4 to 10 s window shaded |
| item `drive` | `nn_drive_ramp.png/.svg` | the NN's x error over samples 24,000 to 36,000 for repeats 1 and 3 |
| item `drive` | `percentile_sweep.png/.svg` | p50, p95, p99 and worst \|e\| on x per item, for a fixed list (the start noise floor, `moves_10`, `moves_50`, `trapezoid_a`, the drive window and the whole drive run): the mean over repeats with the sample standard deviation as error bars, log scale |
| `suite_x`, GIFs on | `nn_vs_pid_spiral_07.gif` | both controllers on that case side by side, slowed down (labelled) |
| `suite_3d`, GIFs on | `nn_3d_spiral_04.gif`, `nn_3d_helix_01.gif`, `nn_3d_arc_01.gif` | the NN on those 3D cases, error magnified |
| any other item (not a floor) run by both controllers | `x_compare_<item>.png/.svg` | the x reference and both controllers' x error over the scored path, repeat 1 |
| any other item run by the NN alone and moving two or more axes, GIFs on | `nn_xy_<item>.gif` or `nn_3d_<item>.gif` | the NN's path (plane or cube) with the error magnified, beside the error norm |

The item names, cases and repeat numbers in the first six rows are fixed in
the code to match the comparison session in the examples. A session with
other item names gets only the last two kinds. The fixed figures' titles
were written for that session and quote its results, so check them before
reusing a figure. The legend labels the NN with the session's
`nn_controller`.

## nn compare: an NN drive run against PID drive runs

```
uv run janus-motus nn compare examples/nn_drive_x.json examples/runs/nn_drive_x/<run> \
    --against examples/runs/drive_x/<run>
```

An NN run made from a drive config (`"drive": "drive.json"` in the NN run
config, see [nn-controllers.md](nn-controllers.md)) plays that config's own
setpoint table at the same 10 kHz, so it follows the same trajectory as a
`drive` run of the PID. `nn compare` scores the NN run and each `--against`
drive run the same way, for each axis the drive config drives
([cli.md#nn-compare](cli.md#nn-compare)). `nn run` does the same
automatically at the end of an untripped run of such a config.

For the NN run, the error is the PGEN reference minus the encoder, both in
counts, times nm per count (the first sample dropped). For a drive run it is
the drive analysis's error ([above](#drive-capture-metrics)). Each drive run
must hold `<axis>_trajectory.h5`. Its column is labelled with the PID block
named in its `manifest.json` and its directory name.

### Metrics

| Metric | Definition |
|---|---|
| `window mean`, `window std` | over the drive config's `window`, else the middle 80 % |
| `window 80% range`, `window 90% range`, `window 95% range` | one-sided ranges p_N − p_0 over the window |
| `window max range` | max − min over the window |
| `window \|e\| p50`, `p95`, `p99`, `worst` | percentiles and maximum of \|e\| over the window |
| `run RMS`, `run peak` | RMS and largest \|e\| over the whole capture |
| `run \|e\| p50`, `p95`, `p99`, `worst` | over the whole capture |
| `lead moving +`, `lead moving -` | the mean signed error over the samples where the setpoint's speed is at least 90 % of its peak, moving in that direction: the error at constant velocity. A positive value means the stage trails a positive move |
| `end hold mean` | the mean signed error over the last 1 s |

Velocity is the numerical gradient of the setpoint times the sample rate.
The two captures may be at different rates (the NN's at its 10 kHz tick, a
drive capture at the rig's capture rate). The window statistics are
distributions over the same seconds and the lead and end hold are means, so
the rates do not bias them.

**Files.** `comparison.md` (a markdown table per axis, one column per run,
nm) and `<axis>_following.svg` (the NN run's following plot), in the NN run's
directory.

## nn linearize: predicted closed-loop sensitivity

```
uv run janus-motus nn linearize --controller v13t-band200 \
    --baseline examples/runs/profile/<run> --out examples/runs/nn_linear
```

An offline prediction of where the NN's [closed loop](glossary.md#closed-loop)
amplifies disturbances, from the [bit-exact](glossary.md#bit-exact) model of
the network and the stage's measured
[frequency response](glossary.md#frequency-response)
([cli.md#nn-linearize](cli.md#nn-linearize)). No hardware. It uses every
core and takes minutes.

The NN is nonlinear, so its behaviour depends on what it is doing. It is
*linearised* (approximated by a linear response valid for small signals) at
19 *operating points*: rest, and moving at constant speed along +x, −x, +y,
−y, +z and −z at 0.5, 1.5 and 3 mm/s.

1. **Controller response.** For each operating point the fixed-point model
   runs along the constant-speed reference with the stage assumed exactly on
   it: 0.3 s to let its internal averages settle, then 1 s analysed. It is
   run again with a small (20 nm RMS) random-phase multisine added to one
   axis's position at a time, at the stage FRF's whole-hertz lines up to
   450 Hz. The change in the command at each line, divided by the
   perturbation, is the local controller C(f): a 3×3 matrix (command axis by
   position axis) in DAC counts per nm. The same is done with the
   perturbation on the reference, to get the reference (feedforward) path.
   With `--encoder` (the default) the position the model sees is what the
   encoder reports: updated at 15.15 kHz, in whole counts of 0.256 nm.
   `--no-encoder` feeds it a smooth position.
2. **Plant.** The stage response P(f), a 3×3 matrix in nm per DAC count, is
   read from the baseline profile run's `x_stitched.npz`, `y_stitched.npz`
   and `z_stitched.npz` (see [plant-models.md](plant-models.md)).
3. **Closed loop.** With the controller acting on the error (K = −C) and an
   extra loop delay τ, the *sensitivity* S = (I + P K e^(−j2πfτ))^(−1) is the
   factor by which the loop scales a disturbance at frequency f. Its largest
   *singular value* (the largest gain of a matrix over all input directions)
   is computed per line for τ = 13 µs (the network's compute time) and
   100 µs (one tick, a pessimistic bound). A peak above 0 dB marks a
   frequency the loop amplifies: a lightly damped [mode](glossary.md#mode).
   The error's response to a reference injection, e/r, is computed as well.

**Files** in `--out`:

- `prediction.json`: per operating point, its direction and speed, the
  frequencies, the sensitivity's largest singular value per delay, and e/r
  (real and imaginary parts) per delay
- `prediction.md`: per operating point and delay, the sensitivity peak (dB
  and Hz) in 50 to 150 Hz, in 150 to 300 Hz and overall (30 to 450 Hz). The
  same lines are printed
- `sensitivity.svg`, `sensitivity.png`: the 13 µs sensitivity against
  frequency, one panel per axis and speed, + solid, − dashed, rest grey

It does not model the stage's own nonlinearity or the network's response to
large signals: it is a small-signal prediction. The defaults of
`--controller` and `--baseline` name one particular network and one profile
run, so give both explicitly.

## nn injection: measured against predicted response

```
uv run janus-motus nn injection <session>
uv run janus-motus nn injection <session> --controller v13t-band200 --baseline <profile-run>
```

Analyses a session's *inject* items: runs that add a periodic multisine of
known content to one axis's reference while the stage holds at rest or moves
at constant speed ([cli.md#nn-injection](cli.md#nn-injection)). It measures
the error's response to that injection and sets it beside the
`nn linearize` prediction for the same operating point. `report` runs it too
when the session has inject items. `--controller` defaults to the session's
`nn_controller`, `--baseline` to the same profile run as `nn linearize`. The
command exits with status 1 if the session has no inject runs.

**Measurement.** For each untripped run whose `result.json` has an `inject`
record, each constant-speed window (tagged rest, + or −) is cut into whole
periods of the multisine. In each period the error `reference − position`
(nm) on every axis has its linear trend removed (the lag of a ramp would
otherwise leak into the spectrum), both it and the known injection r are
Fourier transformed, and at each injected line

```
G[i, j] = Σ E_i · conj(R_j) / Σ |R_j|²
```

summed over every period of every window of that operating point with the
injection on axis j. Runs injecting x, y and z give the full 3×3 response,
and its largest singular value is the quantity compared. If not every axis
was injected, the largest injected diagonal term is used instead. The spread
of the per-period estimates gives a standard error per line. Runs are
grouped by injection level (RMS in nm) as well as by operating point.

**Prediction.** For each level, the NN is linearised (the `nn linearize`
method, with the encoder as the NN reads it) with a multisine of that RMS,
and e/r at τ = 13 µs is evaluated at the same lines.

**Files** in `<session>/injection/`:

- `injection.md`: per level, a table of each operating point's periods
  injected per axis, and the measured and predicted peak (dB and Hz) in 50
  to 150 Hz and in 150 to 300 Hz
- `injection.json`: per level and operating point, the lines, period
  counts, measured singular values, the measured response (real and
  imaginary parts), the diagonal standard errors and the peaks
- `error_response.png/.svg` (one level) or `error_response_<level>nm.png/.svg`
  (several): predicted e/r as lines and measured as markers, per axis and
  speed
- `amplitude.png/.svg` (several levels only): each operating point, measured
  and predicted, at every level

`sim replay` produces a simulated session that this analysis reads the same
way, so simulation and hardware can be compared line for line (see
[plant-models.md](plant-models.md)).

## Comparing two runs or two sessions

janus has no single command that diffs two sessions. The comparisons it
supports, in order of preference:

1. **Within one session.** List every controller to compare in the
   session's `controllers` (the NN, the rig's PID, and any named PID gain
   sets in `pid_gains`). The session interleaves them, reversing the order
   on alternate repeats, so slow drift of the stage falls on all of them
   alike, and the report puts them side by side with mean ± std over the
   repeats. The tools are designed around this comparison. See
   [closed-loop.md](closed-loop.md).
2. **An NN drive run against PID drive runs**: `nn compare`, above.
3. **Two sessions.** Run `report` on each, then compare the same item, case
   and controller in the two reports, or load their `metrics.json` files.
   For the comparison to mean anything, both sessions should come from the
   same session config (the same items, so the same references and scored
   samples), and each session's noise floors in its `summary.md` should be
   checked first. For example:

   ```python
   import json
   from pathlib import Path

   def load(session: str, item: str, case: str, ctrl: str, rep: int = 1) -> dict:
       p = Path(session) / "report" / item / f"{case}_{ctrl}" / f"rep{rep}" / "metrics.json"
       return json.loads(p.read_text())["metrics"]

   a = load("examples/runs/session_lines/<run-a>", "line_+x_0.5mm_s", "line_+x_0.5mm_s", "nn")
   b = load("examples/runs/session_lines/<run-b>", "line_+x_0.5mm_s", "line_+x_0.5mm_s", "nn")
   for key in ("rms", "abs_p99", "abs_worst"):
       print(key, a["x"][key], b["x"][key])
   ```

   For drive, moves, hold and shape items the case name equals the item
   name. For suite items it is `<family>_<row>`, for example `spiral_07`.
   Each session's `runs.csv` holds its scores in one table, and two of them
   can be joined on item, case, controller and repeat.

Whatever the route, compare like with like. The total over all driven axes
for one controller against the total over the moved axes for another is not
a fair pair, which is why `total_moved` exists.
