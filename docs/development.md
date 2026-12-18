# Development

This page is for people changing janus itself: how the code is tested without hardware, the checks a change must pass, and how this documentation is kept current.

## Checks

| check | command |
|---|---|
| tests | `uv run python -m pytest` |
| lint | `uv run ruff check src tests` |
| formatting | `uv run ruff format --check src tests` |
| types (strict) | `uv run pyright src tests` |
| everything, as CI runs it | `uv run tox -p` (pre-commit, type checking and tests with coverage) |

`pre-commit install` adds the lint, format and lock-file hooks to git, so they run on every commit. pytest is configured to turn warnings into errors, so a new warning fails the suite.

The full suite takes several minutes, because it includes simulated closed-loop runs and tuning. Run one file while working (`uv run python -m pytest tests/test_session.py`) and the whole suite before you finish.

## Testing without hardware

No test touches a PandA or a CK3M. Instead:

- **Simulated boards.** `tests/rigs.py` defines `SimBoard`, a fake PandA that offers exactly the fields of the rig's image (from its [board file](rig.md)), plays the PGEN tables routed to each axis's command output through a plant model, and records encoders, generator outputs and link bits as a real capture would. Tests take their expectations (stops, gains, limits) from a rig, built by `deltabot()` from `examples/rig.toml` or from a synthetic plant, rather than from constants.
- **Fake PandAs** (`tests/fakes.py`) share the behaviour of the protocol-level fakes the orchestration tests drive.
- **Fake CK3M.** The CK3M tests use a stateful fake `gpascii` and fake shell, so deploy, arm, kill and rate changes are exercised step by step, including refusals and failures part-way through.
- **Bit-exact models.** `pid_model.py` and `nn_model.py` reproduce the FPGA arithmetic exactly. The PID model is vendored from the vhdl-panda-motion-controllers test benches, where it is the oracle the VHDL is checked against. Keep the two copies identical.
- **Optional dependencies.** Tests that need the `tune` extra (PyTorch) are skipped when it is not installed.

When you add a command that talks to hardware, give it a dry-run path and a test that drives it against `SimBoard` or the fake CK3M.

## Hardware description tests

The controller blocks' VHDL lives in vhdl-panda-motion-controllers, with its own GHDL and cocotb test benches. The `hdl` dependency group installs cocotb, and the development container provides GHDL with the GCC back end (which supports the VPI interface cocotb needs). `uv run janus-motus image check` compiles every module of janus's image together with GHDL before any Vivado build. See [PandA images](images.md).

## Documentation

The guides in `docs/` are written by hand. The [command-line reference](cli.md) is generated from the commands' own help text:

```
uv run python -m janus_motus.clidoc
```

`tests/test_clidoc.py` fails if `docs/cli.md` is out of date, or if any command or option lacks help text. After changing a command's options or help, regenerate the page and commit it with the change. Help text should follow the documentation style: plain, neutral and self-contained, with no references to private notes, people or host names.

## Conventions

- **Configs are strict.** Every config loader rejects unknown fields, so a misspelt key fails loudly instead of being ignored. Add new fields to the loader, the example configs and [the config reference](configs.md) together.
- **Run records are append-only.** Every recording command writes a new timestamped directory, and re-analysis writes beside the original report instead of replacing it.
- **Hardware is checked before it is touched.** Limits, fields and gains are validated (against the rig, the board file and each register's fixed-point range) before any connection is made. See [safety](safety.md).
- **Units are explicit.** Names carry their units (`_um`, `_nm`, `_counts`, `_hz`, `_s`), and the rig file records the conversions (`pm_per_count`, `um_per_count`).
