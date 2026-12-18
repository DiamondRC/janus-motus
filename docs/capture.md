# Open-loop capture and data formats

This page covers the commands that drive the [stage](glossary.md#stage) [open loop](glossary.md#open-loop) and record what it does, and the files they leave behind. Open loop means no [controller](glossary.md#controller) is watching the position: janus plays a prepared [command](glossary.md#command) waveform straight to each axis's [amplifier](glossary.md#amplifier) and records every [encoder](glossary.md#encoder) while it plays. These recordings are the raw material for [system identification](glossary.md#system-identification), described in [plant-models.md](plant-models.md).

Closed-loop runs (drive, session, NN runs) are covered in [closed-loop.md](closed-loop.md). Reports and figures in general are covered in [analysis.md](analysis.md). The JSON formats of the configs named here are specified in [configs.md](configs.md), and the rig file fields in [rig.md](rig.md).

## The commands at a glance

| Command | What it drives | Touches hardware | Main output |
|---|---|---|---|
| [`preview`](cli.md#preview) | Nothing. Builds the excitations of a recon config | No | A run directory with previews and waveforms |
| [`recon`](cli.md#recon) | Each axis in turn, an optional chirp then a multisine | PandA | Per-axis captures, [FRFs](glossary.md#frf) and `report.md` |
| [`profile`](cli.md#profile) | Each axis through several multisine bands | PandA, CK3M (read only) | Per-band recon directories plus a stitched FRF per axis |
| [`campaign`](cli.md#campaign) | A sequence of segments: dense multisines, references, multi-axis signals, PID drives | PandA, CK3M (read only) | Raw captures indexed in `records.csv` |
| [`travel`](cli.md#travel) | Slow ramps out to the [end stops](glossary.md#end-stop), then the corners | PandA, CK3M (read only) | End positions, spans and a suggested `safe_offset` |
| [`noise`](cli.md#noise) | Nothing (a zero setpoint) | PandA | One capture of every encoder and a [noise floor](glossary.md#noise-floor) report |
| [`analyse`](cli.md#analyse) | Nothing. Re-analyses a capture or a recon run | No | Rewritten plots and report |
| [`plot`](cli.md#plot) | Nothing. Opens a capture in a viewer | No | Interactive window |
| [`export`](cli.md#export) / [`unpack`](cli.md#unpack) | Nothing. Moves runs between machines | No | Numbered tar parts and a checksum manifest |

Every hardware command above accepts `--dry-run` (except `noise`), and the long ones (`profile`, `campaign`, `travel`) also accept `--resume` and `--reanalyse`. Read [safety.md](safety.md) before driving a real stage.

## How an open-loop capture works

All of the driving commands share one capture path on the [PandA](glossary.md#panda) (`run_axis_capture` and `run_multi_capture` in `src/janus_motus/panda.py`).

1. **Clocks.** A [CLOCK](glossary.md#clock) block (`clock_block` in the rig file) steps the [PGEN](glossary.md#pgen) table at the command rate. A second CLOCK (`capture_clock`, or the same block when it is not set) triggers [PCAP](glossary.md#pcap) at the capture rate. When the rig names a `clock_sync` BITS block, both clocks are parked on its output while they are configured and then started by one write, so they start on the same FPGA tick. Without it, each run has a different, random offset between the command steps and the samples, which shows up as a phase jump at high frequencies between otherwise identical runs.
2. **Table load.** PGEN is first made to play a one-line zero table, so its output is 0 before it is connected (PGEN holds its last value when it stops). The waveform is then loaded as a table of signed 32-bit integers in [DAC](glossary.md#dac) [counts](glossary.md#count). One table holds at most 2^20 (1,048,576) rows. janus does not use PGEN's streaming mode, so `recon`, `profile`, `campaign` and `noise` check their tables against this limit before driving.
3. **Routing.** The driven axis's command output (its `dac`, an [OUTENC](glossary.md#outenc) value that the [CK3M](glossary.md#ck3m) passes to the amplifier) is pointed at the PGEN output with its [mux](glossary.md#mux). Every other axis's command output is pointed at `ZERO`. The [PID](glossary.md#pid) block, if the rig has one, is held in reset so its output plays no part.
4. **Capture.** PCAP is armed to record every axis's encoder, the command source, `PCAP.TS_START` (the sample timestamp) and the PCAP bit words that carry each encoder's link-health bits. PCAP's `ENABLE` follows `PGEN.ACTIVE`, so the capture is framed by the table playing. The data streams to an HDF5 file as it arrives.
5. **Restore.** Afterwards, every command output gets back the source it had before the run, driven axis first, then PGEN and the clocks are stopped and PCAP is disarmed. These steps run even when the run fails, and each one runs whatever happened to the others.

Two checks guard the routing step. An output that is not configured like the first axis's (its `PROTOCOL`, `BITS` and `ENCODING`) is refused, because the CK3M could not read it as a command. A switch that would step an amplifier command by more than 2,000 counts (the value it carries now against the value it would carry) is refused before anything is switched.

Every excitation table starts and ends at zero. Chirps and multisines fade in and out with raised-cosine ramps and end on a final zero row, so the stage is never left pushed when a table ends.

### Command rate and capture rate

Two rates matter, and they are set separately.

| Rate | Where it comes from |
|---|---|
| Command rate (how often PGEN steps) | `open_loop_rate_hz` in the rig file for open-loop runs. When that is 0, the PID `rate_hz` if the rig has a `[pid]` section, otherwise `sample_rate_hz` |
| Capture rate (how often PCAP samples) | `sample_rate_hz` in the rig file, unless overridden |

The capture rate can be overridden per run:

- `recon` and `noise` take `--capture-rate <Hz>`.
- `profile`, `campaign` and `travel` configs take a `capture_rate_hz` field.

The [sample rate](glossary.md#sample-rate) of each capture is also recoverable from the file itself: analysis takes the median step of `PCAP.TS_START`, and `recon` re-analysis uses that measured rate rather than the rig's. A step between samples longer than 1.5 sample periods counts as dropped samples, and every report says how many samples were dropped.

Because PGEN holds each value until its next step, a line at frequency f reaches the amplifier as a staircase. Seen by a capture that runs at a whole multiple of the command rate, each line is scaled by sin(πf/f_cmd) / (k sin(πf/f_cap)), where k is the ratio of the two rates. This is a real loss at the amplifier, not a capture artefact. The recon report compares each line's captured command against its design after this correction (`held_counts` in the lines CSV).

## Run records

Every command that writes data creates a [run record](glossary.md#run-record): a directory named by local start time, inside a directory owned by the config.

```
<out_dir>/<name>/
    20261015-141040/       one run
    20261015-152210/       the next run
    20261015-152210-2/     a second run started in the same second
    latest -> 20261015-152210-2
```

- `<out_dir>` is the config's `out_dir` (default `runs`, relative to the config file) and `<name>` is its `name`.
- The stamp format is `YYYYMMDD-HHMMSS`. A second run inside the same second gets a `-2`, `-3` suffix, so no run can overwrite another.
- `latest` is a symlink to the newest run. It is replaced atomically, so it is never briefly missing. Wherever a command takes a run directory (`analyse`, `plot`, `--resume`, `--reanalyse`) you can pass `latest` instead.
- A config that cannot run is refused before its directory is created, so a failed start does not leave an empty run with `latest` pointing at it.

`preview` also creates a run directory and moves `latest`. Deleting a run means deleting its timestamped directory by name.

### manifest.json

Written by `preview`, `recon` and each band of a `profile`. It records what was built, before anything was driven:

| Key | Meaning |
|---|---|
| `experiment`, `rig`, `panda_address` | Which config, rig and board |
| `drive_rate_hz`, `capture_rate_hz` | The command and capture rates |
| `created` | UTC time the manifest was written |
| `axes.<axis>.<kind>` | One entry per excitation (`chirp`, `multisine`, or `multisine_p<n>` for each phase set) |

Each excitation entry holds `kind`, `axis`, `sample_rate_hz` (the command rate it was built at), `table_length`, `repeats`, `phase_set`, `phase_sets`, `duration_s`, `peak_counts`, `envelope_counts`, `headroom_fraction` (peak over envelope), `crest_factor` (peak over [RMS](glossary.md#rms)), `num_lines`, `line_counts_min` and `line_counts_max`.

Beside the manifest, each excitation leaves `<stem>_preview.svg` (the waveform and its spectrum against the envelope) and `<stem>_waveform.npy` (the scaled waveform: one period of a multisine, or the whole chirp). The `.npy` file matters later: re-analysis and `--resume` rebuild the excitation from the config and refuse to continue if it no longer matches the saved waveform, so a config edited after the run cannot be analysed as if it had produced it.

### HDF5 captures

Each capture is one HDF5 file written by the `pandablocks` client's HDF pipeline, unscaled. Each captured PandA field is one 1-D dataset named `<BLOCK><n>.<FIELD>.Value`, all of the same length (one row per PCAP sample).

| Dataset | Content |
|---|---|
| `INENC1.VAL.Value`, `INENC2.VAL.Value`, ... | Each axis's encoder position (the rig's `encoder` field) |
| `PGEN1.OUT.Value` | The command source (the rig's `command_source`): the command actually played |
| `PGEN2.OUT.Value`, `PGEN3.OUT.Value` | The extra PGENs' outputs, in multi-axis captures (`travel` corners, campaign signal segments) |
| `PCAP.TS_START.Value` | Sample timestamps in seconds |
| `PCAP.BITS<n>.Value` | PCAP bit words (uint32) that carry each encoder's `CONN` bit and, where configured, each `OUTENC<n>.CLK` |

A block with a single instance drops its number in dataset names (for example `PID.REAL_OUTPUT.Value` for `PID1`). Because PCAP's capture settings persist on the board between runs, a file may also hold other fields that an earlier run enabled. The analysis looks fields up by name and ignores the rest. The analysis also skips the first sample of every dataset.

File attributes:

| Attribute | Written by | Meaning |
|---|---|---|
| `arm_time`, `start_time` | `pandablocks` | When PCAP was armed and started |
| `pcap_bits<n>_names` | janus, every capture | JSON list naming the signal on each bit of `PCAP.BITS<n>`, read from the board (bit positions depend on the FPGA [image](glossary.md#image)) |
| `janus_capture_scales`, `janus_capture_scales_before` | janus, `noise` and closed-loop runs | The encoder `SCALE` the capture was taken with, and what it was before |

**Units.** Open-loop captures (`recon`, `profile`, `campaign`, `travel`) leave the encoder `SCALE` alone and are read as raw counts. Position in nanometres is counts × `pm_per_count` / 1000 (0.256 nm per count with the default 256 pm). `noise` and closed-loop captures set the encoder `SCALE` so that position is recorded in the PID's setpoint units, and stamp that scale in the file so it can be read correctly later. Command values are DAC counts.

The link-health bits are how janus notices an encoder that stopped answering: `INENC<n>.CONN` low anywhere in a capture means that axis's position froze. The campaign and travel commands check this after every capture and stop when a driven axis lost its link.

### report.md

Every run ends with a Markdown `report.md` in its directory: a header (rig, rates, axes, time, whether the run was stopped early), then one section per capture or result, with notes, fixed-width tables and the SVG plots embedded by relative path so the report renders in place. When a run is re-analysed, the report as first written is kept once as `report_original.md`.

### Frequency-response files

`recon` and `profile` analyse each capture as soon as it lands and write, beside the capture:

| File | Content |
|---|---|
| `<axis>_<kind>_<out>_frf.svg` | Bode plot (gain and phase against frequency) and coherence of command `<axis>` to position `<out>`, for every output axis |
| `<axis>_<kind>_frf.npz` | The complex responses (see below) |
| `<axis>_multisine_lines.svg` | (single phase set) Per-line check: designed against captured command amplitude, and the response's SNR on every axis |
| `<axis>_multisine_lines.csv` | Every line: `freq_hz`, `designed_counts`, `held_counts`, `command_counts`, then per output `<out>_nm`, `<out>_snr_db`, `<out>_nm_per_count`, `<out>_phase_deg`, `<out>_coherence` |

The `.npz` holds `freqs` (Hz), `H_<out>` (complex response in nm per command count), `coherence_<out>`, and for multisines `snr_db_<out>` and `command_counts`. When the multisine was played as several phase sets, it also holds `phase_sets`, `noise_db_<out>`, `distortion_db_<out>` and `distortion_detected_<out>`, each set's own estimate is kept as `<axis>_multisine_p<n>_frf.npz`, a `<axis>_multisine_<out>_nonlinear.svg` plot shows noise and distortion levels per line, and the lines CSV columns become `<out>_nm_per_count`, `<out>_phase_deg`, `<out>_snr_db`, `<out>_noise_db`, `<out>_distortion_db`, `<out>_distortion_detected`. How these numbers are computed is described in [plant-models.md](plant-models.md#frequency-response-estimation).

## preview

```
uv run janus-motus preview examples/recon.json
```

Builds every axis's excitations from a recon config exactly as `recon` would and writes them to a new run directory: `manifest.json`, a `<stem>_preview.svg` and a `<stem>_waveform.npy` per excitation. Nothing is sent to the PandA. Use it to check peak, crest factor, duration and table length before driving. It refuses a config whose excitations cannot be built (for example a raised envelope the rig does not allow).

## recon

```
uv run janus-motus recon examples/recon.json
uv run janus-motus recon examples/recon.json --capture-rate 40000
uv run janus-motus recon examples/recon.json --dry-run
```

`recon` drives each axis named in the config's `axes`, one at a time, and estimates the [frequency response](glossary.md#frequency-response) from that axis's command to the position of every axis. The responses into the axes that were not driven show cross-coupling.

For each axis it plays, in order:

1. **The chirp**, if the config has a `chirp` section. A logarithmic sine sweep from `f_start` to `f_end` over `duration` seconds, its peak at `amplitude_fraction` of the axis's `safe_amplitude`, faded in and out over 0.1 s. It is a quick look, analysed with a Welch estimator, and only resonance peaks where the estimate is coherent are reported.
2. **The multisine** (the `multisine` section is required). A [multisine](glossary.md#multisine) is a sum of sine waves ("lines") at chosen frequencies, repeated as an exact period. It is the measurement proper. Its lines are either `lines` log-spaced frequencies or `lines_per_octave` on a shared log grid, snapped to whole multiples of 1/`period`. Line amplitudes may rise above `pre_emphasis_pivot` by `pre_emphasis_db_oct`, and the phases are chosen to keep the crest factor low. The table plays `settle_periods` periods (the first fading in), then `periods` measured periods, then one fade-out period. Only the measured periods are analysed. If that is too long for one table, PGEN instead repeats one period `settle_periods + periods` times, rotated to start at its quietest zero crossing. With `phase_sets` greater than 1, the multisine is played that many times, one capture each, with the same lines and amplitudes but independent random phases (seeded from `phase_seed`), for the nonlinearity check described in [plant-models.md](plant-models.md#nonlinearity-check-phase-sets).

The peak of each excitation is `amplitude_fraction` of the envelope. The envelope is the axis's `safe_amplitude`, unless the multisine sets `envelope_counts`: a raised envelope is allowed only when the rig sets `max_command_counts` and `raised_command_min_hz`, every line is at or above `raised_command_min_hz`, and `envelope_counts` is at most `max_command_counts`. The idea is that `safe_amplitude` bounds displacement, which is dominated by low frequencies, while at high frequencies a count moves the stage very little.

**Checks before driving.** Every driven axis must have a `dac` in the rig file, and every table must fit in one PGEN table. The capture path checks the output configuration and the 2,000-count switch step. `recon` does not read the CK3M, so check its servo rate and pass-through yourself (see [ck3m.md](ck3m.md)) or use `profile`, which does.

**Options.**

- `--dry-run` builds and previews (the same files as `preview`, in a new run directory) and does not contact the PandA.
- `--capture-rate` captures at that rate instead of `sample_rate_hz`.

**Stopping.** The first Ctrl-C takes the drive off at once (the driven output to `ZERO`), ends the capture normally so the data is kept, drives nothing more and writes the report marked as stopped. A second Ctrl-C abandons the run. The outputs are still put back, but the data and report may be lost.

**Run directory.** `manifest.json`, previews and waveforms, then per axis `<axis>_chirp.h5` and `<axis>_multisine.h5` (or `<axis>_multisine_p<n>.h5` per phase set), the FRF files listed above, and `report.md`.

## profile

```
uv run janus-motus profile examples/profile.json
uv run janus-motus profile examples/profile.json --axes x,y,z --level 0.5
uv run janus-motus profile examples/profile.json --dry-run
uv run janus-motus profile examples/profile.json --resume latest
uv run janus-motus profile examples/profile.json --reanalyse latest
```

A profile drives every axis through every band and stitches the bands into one response per driven axis. A band is a recon config whose `multisine` covers part of the frequency range (for example `examples/band_low.json`, `band_mid.json`, `band_high.json`). Each band is driven as in `recon`, multisine only: a band's own `axes` and any `chirp` are ignored, and the profile's `axes` are driven instead. All bands must use the same rig.

The profile config (see [configs.md](configs.md)) names `name`, `out_dir`, `axes`, the list of `bands` (paths to band configs), optionally `capture_rate_hz`, `level` and `ck3m` (a CK3M config). `examples/profile_bla.json` uses bands with `phase_sets` for a nonlinearity check, and `examples/profile_low.json` uses one band on all three axes.

**Checks before driving.** Every check runs before anything moves, and the command exits listing every problem it found ("Not ready; nothing was driven").

- Every (axis, band) multisine is built and every table checked against the PGEN limit.
- With `--arm`, the driven axes' CK3M loops are closed first, and every check that [`ck3m arm`](cli.md#ck3m-arm) makes must pass. Without `--arm`, a motor that is killed stops the run.
- The CK3M is read (queries only): its servo rate must be at least the command rate, and each driven axis's motor must be running (closed loop and amplifier enabled) with `Servo.Kp` exactly 1, so that its [pass-through](glossary.md#pass-through) carries the command unchanged. A profile without a `ck3m` entry skips this and says so.
- The PandA is read: every command output must be configured like the first, none may carry a value more than 2,000 counts from where switching would put it, and every axis's encoder (driven or not) must report `HEALTH` OK.

**Options.**

- `--axes x,y,z` drives these axes instead of the config's.
- `--level 0.5` scales every band's `amplitude_fraction` by this factor. It is refused if any band would go above 1 (its full envelope). The level is recorded in `profile.json` and the report header.
- `--arm` closes the CK3M loops first, as above.
- `--dry-run` runs the CK3M check (a read) and writes the setup files to a new run directory, and drives nothing. With `--resume` it only prints the plan and the checks.
- `--resume <dir|latest>` carries on a stopped run (see [Resuming](#resuming-a-stopped-run)).
- `--reanalyse <dir|latest>` redoes the analysis without hardware (see [Re-analysing](#re-analysing-without-hardware)).

**Stopping.** The first Ctrl-C ends the current capture, keeps it (not counted as done), writes the band reports and the stitched results so far, and marks the report as stopped. Carry on with `--resume`.

**Run directory.**

```
<run>/
  profile.json          the profile config and every band config, as run
  progress.json         captures completed, and what each session checked
  report.md             checks, stitched responses, band agreement
  <band>/               a recon run directory per band (manifest, captures,
                        FRF files, report.md), re-analysable on its own with
                        `analyse <band config> <run>/<band>`
  <axis>_stitched.npz   the stitched response of each driven axis
  <axis>_stitched.csv
  <axis>_stitched_<out>.svg
  <axis>_nonlinear_<out>.svg   when any band had phase sets
```

`progress.json` holds `done` (a list of `{axis, band}` completed), `captures` (`<band>/<stem>` for each capture completed, so a band with several phase sets resumes at the set it stopped in) and `sessions` (one entry per invocation, with its start time, axes and the check lines it printed).

The stitched files are described in [plant-models.md](plant-models.md#stitching-bands).

## campaign

```
uv run janus-motus campaign examples/campaign.json --dry-run
uv run janus-motus campaign examples/campaign.json --arm
uv run janus-motus campaign examples/campaign.json --resume latest
uv run janus-motus campaign examples/campaign.json --seed-offset 100
uv run janus-motus campaign examples/campaign.json --reanalyse latest
```

A campaign records a large, varied set of raw open-loop data for fitting or training a plant model. It runs its `segments` in order, and each segment runs on every campaign axis in turn (or on the axis groups it names). Raw captures are kept and indexed, and reference measurements are repeated through the session so that drift of the stage over time shows. The campaign config is specified in [configs.md](configs.md). Its top-level fields are `name`, `rig`, `out_dir`, `axes`, `capture_rate_hz`, `ck3m`, `baseline` (a profile run directory whose stitched FRFs are used for prediction and comparison), `reference_bands` (band configs, each a single phase set), `segments`, `travel_runs`, `usable_fraction` and `stop_margin_um`.

**Segment kinds.**

| `kind` | What each record plays |
|---|---|
| `multisine` (the default) | A dense random-phase multisine on one axis: every DFT bin of a `period`-long period from `f_start` to `f_end`, or with `odd_group` > 1 only odd bins with one in every `odd_group` dropped at random (a random-odd multisine, whose empty bins expose nonlinear distortion). One record per level × offset × realisation. Each record plays `settle_periods` + `periods` + a fade-out period, so its noise can be measured from the period-to-period scatter. `offsets` (counts) or `offset_fractions` (fractions of each side's room, -1 to 1) hold the axis away from rest under the excitation. `inverse_gain` shapes line amplitudes by the baseline's gain, capped by `max_boost_db` |
| `reference` | Every `reference_bands` band on every axis, the same fixed-phase multisine each time, so the report can show drift between repeats |
| `mimo` | Random-phase multisines on several axes at once, with the band's lines dealt out so no two axes share a line. Every output's response to every input comes from one record |
| `noise` | Band-limited Gaussian noise, one of the `bands` (`[f_lo, f_hi, dB/octave]`) per record in turn. Not periodic |
| `moves` | `count` point-to-point moves (steps, S-curves, trapezoids) between random targets within `target_fraction` of the axis's `safe_offset` range, with random move times (`move_s`) and dwells (`dwell_s`) |
| `sweep` | A slow sine through `sweep_fraction` of the `safe_offset` range over `sweep_period_s`, `cycles` times, with band noise (`ride_fraction` of `safe_amplitude`) riding on it |
| `quiet` | No command for `seconds`, amplifiers on: the noise floor |
| `closed_loop` | Each config in `drives` run through the PID as the [`drive`](cli.md#drive) command would, so the dataset includes the stage under [feedback](glossary.md#feedback) |

Signal segments (`mimo`, `noise`, `moves`, `sweep`, `quiet`) play each record through as many PGENs as it drives axes at once, set by `groups` (by default every axis together for `mimo`, each alone otherwise). They need the rig's `extra_pgens`.

**Seeds.** Every random record is reproducible from its seed. A multisine record's seed is the segment's `seed` plus its place in the segment, counted over the rig's axes, and a signal record's seed depends on its group's axes, so a run with fewer `--axes` plays exactly the same records for the axes it keeps. `--seed-offset N` adds N to every multisine and signal segment's seed (not the references') for new realisations of the same design. It is recorded in `campaign.json`, so pass it again with `--resume`.

**Checks before driving.** These all run first, and a run with any problem stops before moving the stage.

- Multisine segments: `f_end` below the Nyquist frequency of the command rate, the table within the PGEN limit, every driven axis has a `dac`, the envelope rules as for recon, and `amplitude_fraction` × each level within (0, 1]. A held offset needs the axis's `safe_offset`, and the offset plus the excitation's peak must stay within that side's limit. `inverse_gain` needs `<axis>_stitched.npz` in the baseline.
- Signal segments other than `quiet` need a `baseline` and `stops_um` for every axis. Each record's motion is predicted through the baseline's measured response (all nine command-to-position paths) and must stay within the allowed range: `usable_fraction` of each end stop less `stop_margin_um`. A `moves`, `noise` or `sweep` record that would leave it is scaled down to fit (to 0.98 of the largest factor that fits) and the factor is recorded as `scaled_by`. A `mimo` record that would leave it is refused. No command may exceed 3,900 counts (32 counts inside the CK3M's 3,932-count clamp). A group may not need more PGENs than the rig has.
- `closed_loop` segments: each drive config must build on the campaign's rig.
- `--arm`, the CK3M read and the PandA read, as for `profile`.

**While driving.** After every capture, the link-health bits are checked. If a driven axis's encoder dropped, the campaign stops, writes the index and report, and exits with an error.

**Stopping.** Ctrl-C ends the current multisine or reference capture early, keeps it marked `stopped` (not counted as done) and writes the report. A signal record always plays to its end (its tables all end at zero, so the stage is never stepped back from a large command).

**Dry run.** `--dry-run` runs every limit check and the CK3M read, writes `campaign.json` and a `plan.md` (the plan, the checks, and every problem marked `NOT READY`) to a new run directory, and drives nothing.

**Run directory.**

```
<run>/
  campaign.json        the campaign and reference band configs as run
  plan.md              (dry run only) what would be driven and the checks
  progress.json        captures completed, and each session's checks
  records.csv          the dataset index: one row per capture, in time order
  travel_index.csv     every level of every travel run named in travel_runs
  report.md            every record's checks and the drift between references
  <segment>/           multisine and signal records
  <segment>/<band>/    reference captures, as a profile band
  <segment>/<drive>/   closed-loop drive runs, each a drive run directory
```

Per record in a multisine segment (stem `<axis>_l<level>_o<offset>_r<realisation>`):

| File | Content |
|---|---|
| `<stem>.h5` | The capture |
| `<stem>.json` | What was played and when, and its checks |
| `<stem>_lines.npz` | `freqs`, `amplitudes` (peak counts) and `phases` of every line: the command exactly |
| `<stem>_frf.npz` | The period-averaged response into every axis, as for recon |

Per record in a signal segment (stem `<axes>_l<level>_r<n>`, for example `xyz_l0.5_r1`): `<stem>.h5`, `<stem>.json`, `<stem>_signal.npz` (for `mimo`, each axis's `freqs_<axis>`, `phases_<axis>` and `amplitude_<axis>`) and `<stem>_frf.npz`. Reference captures follow the recon layout (`<axis>_multisine.h5` and its FRF files) plus a `<axis>_multisine.json`.

A capture that a stopped session left behind is never written over: on resume it is moved, with its metadata, lines and response, to `<stem>.stopped-<n>.*` and the record is driven again.

**records.csv.** The dataset index, built from every record's JSON, one row per capture in the order driven. Columns: `file` (the `.h5`, relative to the run), `segment`, `kind`, `axis`, `axes`, `band`, `level`, `offset_counts`, `realisation`, `seed`, `f_start`, `f_end`, `period_s`, `settle_periods`, `periods`, `odd_group`, `lines`, `inverse_gain`, `peak_counts`, `command_peak_counts` (peak plus held offset), `drive_rate_hz`, `capture_rate_hz`, `duration_s`, `started`, `ended`, `stopped`, `dropped` (samples PCAP dropped), `links_lost` (axes whose encoder link dropped, joined by `+`), `scaled_by`. Fields that do not apply to a kind are empty.

The per-record JSON holds the same fields plus `stem`, `envelope_counts`, `table_rows`, `table_sha256` (a hash of the exact table played) and `analysis`: `samples`, `dropped`, and per output axis `lines_seen`, `lines`, `median_snr_db`, `time_snr_db` (one period's broadband SNR), `held_um` (where the offset held the axis, relative to rest), `rms_um` and `pp_um`, and `vs_baseline` (the driven response against the baseline's, as gain ratio and phase per frequency region).

**travel_index.csv.** When the config lists `travel_runs`, every level of every travel run is indexed with columns `file`, `run`, `search`, `level`, `commands`, `held_um` and `contact`, so the static map of the travel sits beside the dynamic data.

## travel

```
uv run janus-motus travel examples/travel.json --dry-run
uv run janus-motus travel examples/travel.json
uv run janus-motus travel examples/travel.json --resume latest
uv run janus-motus travel examples/travel.json --reanalyse latest
```

`travel` finds the end stops. The stage is a [flexure](glossary.md#flexure) on springs, so a held command is a held position: the stage moves in proportion to the command until it meets a stop. Each search pushes one way in slow, smooth ramps (rest, a raised-cosine ramp over `ramp_s`, a hold of `hold_s`, the ramp back, rest), one capture per level, each level further than the last, and stops at the first level that touches.

**End searches.** One per axis and direction (`x+`, `x-`, ...), or only those listed in `ends`.

1. The first level plays `start_counts`. Its held displacement per count is the axis's static gain (the spring constant, in µm per count, also shown in the report as nm/count). This is the figure to copy into the rig file's `um_per_count`.
2. The second level jumps to about `approach_um` (or the per-end value in `approach_um_by_end`).
3. Each level after steps `step_um` further, so a search overshoots a stop by at most about one step.
4. When a level touches, the gap between the furthest free level and the first touching one is halved `refine` times.

A level counts as touching when the driven axis gained less than `stall_ratio` of what its spring predicts since the furthest free level, or when its slope at the top of the ramp fell under `slope_ratio` of its mid-ramp slope. A search also ends at `max_um` of displacement or at the axis's `travel_search` ceiling.

**Corner searches.** With `corners` true (the default), every pair of axes is driven together, each from its own PGEN, along the line to the two ends just found. The fraction s of each end's command starts at `corner_start` and rises in `step_um` steps up to `corner_max` until either axis touches.

**Checks before driving.** Every axis must have a `travel_search` in the rig file (no search is allowed without one) at least `start_counts`, and a `dac`. Corners need a second PGEN (`extra_pgens`), and need every end searched. The ratios must lie between 0 and 1 and the distances must be positive. Then `--arm`, the CK3M read and the PandA read as for `profile`, plus, when corners are searched, a check that the first extra PGEN exists on the board. Every command is clamped to `travel_search`.

**While driving.** If a driven axis's encoder link drops during a level, the run stops (that search is not kept), the report is written and the command exits with an error. An undriven axis that loses its link is recorded with an unknown position.

**Stopping.** Ctrl-C lets the current level play out (it ramps back to zero), then writes the report. `--resume` keeps every search that finished.

**Dry run.** `--dry-run` runs the config checks and the CK3M read, prints the plan, and writes nothing.

**Run directory.**

```
<run>/
  travel.json          the config as run
  report.md            every end and corner, the span per axis, a suggested safe_offset
  <search>/            e.g. x+, x-, x+y-
    <search>_l01.h5    each level's capture
    <search>_l01.json  what was played and what the stage did
    result.json        the search's outcome, once finished
```

Each level's JSON holds `started`, `ended`, `pgens`, `ramp_s`, `hold_s`, `rest_s`, `drive_rate_hz`, `commands` (counts per driven axis), `held_um` (every axis's held displacement from rest), `predicted_um` (from the spring line), `slope_ratio`, `gain`, `contact` and `lost`. `result.json` holds `search`, `result` (`contact`, `max_um`, `ceiling` or `stopped`), `k_um_per_count` and `levels`.

The report's suggested `safe_offset` per axis is `usable_fraction` of the smaller of its two contact commands, rounded down to 10 counts, and is given only where both ends touched. The measured end positions are what the rig file's `stops_um` records. See [rig.md](rig.md) for how `safe_offset`, `stops_um`, `travel_search` and `um_per_count` are used.

## noise

```
uv run janus-motus noise examples/noise.json
uv run janus-motus noise examples/noise.json --duration 20 --label "amp off"
uv run janus-motus noise examples/noise.json --hold
```

Captures every encoder for `--duration` seconds (default 50) with nothing driven. PGEN plays a table of zeros only to time the capture. By default the PID stays in reset (the loop open, as janus leaves the board between runs). With `--hold`, the PID is released onto that constant zero setpoint, a closed-loop hold, and the gains it reports back are recorded. Whether the amplifiers are on is up to the operator: say so with `--label`, which is copied into the report.

The config needs only `name`, `rig` and `out_dir` (see `examples/noise.json`), but the rig must have a `[pid]` section. The duration must be longer than the 1 s settle time and fit in one PGEN table at the PID rate. `--capture-rate` overrides the capture rate.

The run directory holds `noise.h5`, `noise.svg` (each axis's position and amplitude spectrum) and `report.md`. Per axis, the report gives the mean position, then the standard deviation, minimum, maximum and span about the mean (at the capture rate and, when it divides evenly, decimated to 5 kHz), and the five strongest spectral lines above 1 Hz. These are set beside a reference table of noise measurements taken earlier with the CK3M alone (amplifier off, and amplifier on with zero command) that is built into `src/janus_motus/noise.py`. The report also warns if the PID output moved while it was held in reset.

## Resuming a stopped run

`--resume <dir|latest>` (on `profile`, `campaign` and `travel`) carries on a run in its own directory.

- Captures already completed are kept and skipped. The one a stop cut short is set aside as `<stem>.stopped-<n>.h5` (with its sidecar files for a campaign) and driven again, so nothing is ever written over.
- The pre-flight checks run again, and each invocation adds a `sessions` entry to `progress.json` with its own check lines.
- `profile` refuses to resume when the configs no longer rebuild the waveforms saved in the run (so changing `--level` or a band config means a new run). `campaign` refuses when `campaign.json` no longer matches the config, ignoring only `axes` (so `--seed-offset` must be the same). `travel` keeps every search with a `result.json` and reruns the rest.
- `--axes` may differ between sessions, so axes can be captured on different days into one run.

## Re-analysing without hardware

Analysis code improves, and a capture is worth more than its first report. These options redo the analysis from the files on disk and never contact the hardware.

| Command | What it redoes |
|---|---|
| `analyse <recon config> <run>` | For a recon run directory (one holding `*_chirp.h5`, `*_multisine.h5` or `*_multisine_p<n>.h5`): every plot, `.npz`, lines CSV and the report, in place. The first report is kept as `report_original.md`. The capture rate is taken from the captures' timestamps. Each excitation is rebuilt from the config and must match the saved `_waveform.npy` |
| `profile --reanalyse <run>` | Each band that holds `<axis>_multisine.h5` captures is re-analysed as above, then every axis is stitched again and the profile report rewritten |
| `campaign --reanalyse <run>` | Every multisine and signal record's `analysis` in its JSON and its `_frf.npz`, then `records.csv`, `travel_index.csv` and the report |
| `travel --reanalyse <run>` | Every finished end search judged again with this config's `stall_ratio` and `slope_ratio` (corners are kept as they are), `result.json` and the report rewritten |

`analyse` also reads closed-loop captures. Given a single `.h5` (or a run directory holding exactly one), it tells a drive capture (`*_trajectory.h5`) from an injection capture (`*_injection.h5`) by its name and writes a separate re-analysis beside it without touching the original report. `--axis` picks the axis and `--window START:END` the seconds summarised for a drive. That use is described in [analysis.md](analysis.md).

## Viewing a capture

```
uv sync --extra gui
uv run janus-motus plot examples/recon.json examples/runs/recon/latest/x_multisine.h5
```

`plot` opens a capture (a file, a run directory holding exactly one `.h5`, or `latest`) in an interactive viewer where you pick datasets and colours, zoom, and take an FFT. It needs the `gui` extra. Chosen styles are saved in `<out_dir>/plot_styles.json`.

## Moving runs between machines

Captures are large (a single multisine capture can be a few hundred MB, a campaign many GB), and the target machine may sit behind a filesystem with a 4 GB file limit, such as a FAT32 USB drive. `export` and `unpack` move runs safely across such a link.

```
uv run janus-motus export examples/runs/profile/20261015-141040 examples/runs/campaign/latest --to /media/usb
```

`export` packs the given run directories or files into `janus-export-<stamp>.part001.tar`, `part002.tar`, ... in the `--to` folder, each at most `--part-gb` GB (default 3.9, allowed 0.01 to 4). Paths inside are relative to `--root` (default: the sources' common parent). Files are kept whole within a part where they fit. A file larger than a part is split into chunks (`<path>.janus-chunkNNN`) over consecutive parts. Symlinks inside a source (such as the `latest` link in an experiment directory) are skipped, so exporting a whole experiment directory exports each run once. A source named on the command line is resolved first, so `.../latest` exports the run it points at.

Beside the parts it writes:

- `manifest.json`: creation time, root, part size, each part's name, size and SHA-256, and each file's path, size, SHA-256 and part (or its chunks).
- `unpack.py`: a standard-library-only script, so the receiving machine does not need janus.
- `README.txt`: how to run it.

On the receiving machine, either of these verifies and extracts:

```
python unpack.py /media/usb ~/data
uv run janus-motus unpack /media/usb ~/data
```

Every part's size and checksum is checked before anything is extracted. Then every file is extracted, chunked files are reassembled, and each file's size and SHA-256 is checked against the manifest. Paths that are absolute or contain `..` are refused. Any problem is listed and the exit status is 1, so a copy truncated on the way cannot pass.
