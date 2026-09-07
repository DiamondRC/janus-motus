# janus_motus

Open-loop excitation and system-identification tooling for a PandA-controlled
motion stage.

It designs a safe excitation, shows and records exactly what will be driven, routes the PandA PGEN block straight into a chosen axis DAC to capture the true open-loop DAC-to-position response and estimates the frequency response.

## Install

```
uv sync                      # core CLI + analysis
uv sync --extra gui          # also the PySide6 desktop app
```

## CLI

```
python -m janus_motus preview examples/recon.json
python -m janus_motus recon   examples/recon.json --dry-run
python -m janus_motus recon   examples/recon.json
python -m janus_motus gui
```

- `preview` builds each axis's chirp and multisine and writes a record (preview SVGs, the exact waveform, a manifest) without touching hardware. Use it to confirm the excitation and its safety headroom before arming.
- `recon --dry-run` is `preview` via the full recon path.
- `recon` drives each configured axis open-loop, captures to HDF5, estimates the DAC-to-position FRF (Welch ETFE for the chirp, a period-averaged estimator for the multisine) and writes a report.

## Configuration

- `rig.toml` sets the PandA configuration and the block names for the open-loop routing.
- `recon.json` selects a simulus, which axes to excite, and the output directory.
- `safe_amplitude` is the safety limit.
- The PandA has two PGEN blocks, so axes are excited sequentially by re-muxing one PGEN per axis.

## Output

Each run writes a self-contained record under `<out_dir>/<experiment>/`: a `manifest.json`, per-axis preview SVGs and waveforms, the capture HDF5 files, the FRF Bode plots and a `report.md`.
