"""
Command-line interface.
Call with: uv run janus-motus.
"""

from __future__ import annotations

import asyncio
import contextlib
import dataclasses
import signal
import subprocess
from collections.abc import Iterator, Sequence
from pathlib import Path

import numpy as np
import typer

from janus_motus import __version__
from janus_motus.bypass import InjectionSpec, injection, to_table
from janus_motus.campaign import (
    CampaignConfig,
    CampaignResult,
    reanalyse_campaign,
    run_campaign,
)
from janus_motus.campaign import find_run as find_campaign_run
from janus_motus.ck3m import (
    Ck3mError,
    Ck3mSession,
    Ck3mSpec,
    Ck3mValue,
    check_query,
    read_values,
)
from janus_motus.ck3m_motors import ArmAxes, MotorStatus
from janus_motus.ck3m_rate import ClockState, RatePlan, describe, set_servo_rate
from janus_motus.config import LATEST, ExperimentConfig
from janus_motus.experiment import (
    find_capture,
    is_injection,
    is_recon_run,
    reanalyse_drive,
    reanalyse_recon,
    report_injection,
    run_drive,
    run_injection_test,
    run_noise,
    run_recon,
)
from janus_motus.preview import write_drive_preview, write_preview
from janus_motus.profile import (
    PreflightError,
    ProfileConfig,
    ProfileResult,
    find_run,
    reanalyse_profile,
    run_profile,
)
from janus_motus.rig import RigSpec
from janus_motus.travel import (
    EncoderLostError,
    TravelConfig,
    TravelResult,
    reanalyse_travel,
    run_travel,
)
from janus_motus.travel import find_run as find_travel_run

__all__ = ["main"]

app = typer.Typer(
    add_completion=False,
    help="Measurement, closed-loop control and tuning for a PandA-driven motion stage.",
)


def _version(value: bool) -> None:
    if value:
        typer.echo(__version__)
        raise typer.Exit()


@app.callback()
def root(
    version: bool = typer.Option(False, "--version", callback=_version, is_eager=True),
) -> None:
    """
    Measurement, closed-loop control and tuning for a PandA-driven motion stage.
    """


_ARM_OPTION = typer.Option(
    False,
    "--arm",
    help="Close the driven axes' CK3M loops first (every ck3m arm check must "
    "pass); without it a killed motor stops the run",
)


def _armer(spec: Ck3mSpec | None, rig: RigSpec, arm: bool) -> ArmAxes | None:
    if not arm:
        return None
    if spec is None:
        typer.echo("--arm needs the config to name its ck3m", err=True)
        raise typer.Exit(2)
    from janus_motus.ck3m_motors import axes_armer

    return axes_armer(spec, rig, PASSTHROUGH_EXPECTED)


@app.command()
def preview(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
) -> None:
    """
    Render and save each axis's excitation for review.
    """

    written = write_preview(ExperimentConfig.from_json(config))

    for path in written:
        typer.echo(str(path))


@app.command()
def recon(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Preview only; do not touch the PandA"
    ),
    capture_rate: float = typer.Option(
        0.0,
        "--capture-rate",
        help="Capture at this rate in Hz instead of the rig's sample_rate_hz",
    ),
) -> None:
    """
    Drive each axis open-loop, one at a time, and estimate the
    command-to-position FRF into every axis.

    PGEN goes straight to the driven axis's amplifier command; the other
    axes' commands are held at zero. Ctrl-C once takes the drive off, keeps
    the capture and writes the report; twice abandons the run (the outputs
    are still put back).
    """

    config_obj = ExperimentConfig.from_json(config)
    if capture_rate:
        config_obj = config_obj.with_capture_rate(capture_rate)

    async def _recon() -> list[Path]:
        stop = asyncio.Event()
        with stop_on_ctrl_c(stop):
            return await run_recon(config_obj, dry_run=dry_run, stop=stop)

    written = asyncio.run(_recon())

    for path in written:
        typer.echo(str(path))


@app.command("profile")
def profile_command(
    config: Path = typer.Argument(..., help="Profile config JSON"),
    axes: str = typer.Option(
        "", "--axes", help="Axes to drive in turn, e.g. x,y,z; default the config's"
    ),
    level: float = typer.Option(
        0.0,
        "--level",
        help="Scale every band's amplitude by this (<= 1 at full bands), e.g. 0.5",
    ),
    arm: bool = _ARM_OPTION,
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Check the CK3M and preview; drive nothing"
    ),
    resume: Path | None = typer.Option(
        None, "--resume", help="Carry on a stopped run: its directory, or 'latest'"
    ),
    reanalyse: Path | None = typer.Option(
        None,
        "--reanalyse",
        help="Re-analyse and re-stitch a run, no hardware: its directory or 'latest'",
    ),
) -> None:
    """
    Drive every axis through every band, one capture each, and stitch the
    bands into one response per driven axis.

    First checks, without driving: the CK3M servo rate and each driven
    axis's pass-through (read only), and that the PandA's command outputs
    are ready. Ctrl-C once ends the current capture, keeps it and writes
    the reports; --resume carries on from there.
    """

    profile = ProfileConfig.from_json(config)
    if axes:
        profile = profile.with_axes([a.strip() for a in axes.split(",") if a.strip()])
    if level:
        profile = profile.with_level(level)
    if reanalyse is not None:
        for path in reanalyse_profile(profile, find_run(profile, reanalyse)):
            typer.echo(str(path))
        return

    run = find_run(profile, resume) if resume is not None else None

    async def _profile() -> ProfileResult:
        stop = asyncio.Event()
        with stop_on_ctrl_c(stop):
            return await run_profile(
                profile,
                dry_run=dry_run,
                resume=run,
                stop=stop,
                echo=typer.echo,
                arm=_armer(profile.ck3m, profile.rig, arm),
            )

    try:
        result = asyncio.run(_profile())
    except PreflightError as exc:
        typer.echo("Not ready; nothing was driven:", err=True)
        for problem in exc.problems:
            typer.echo(f"- {problem}", err=True)
        raise typer.Exit(1) from exc

    if result.record is not None:
        typer.echo(f"Run: {result.record}")
        report = result.record / "report.md"
        if report.exists():
            typer.echo(f"Report: {report}")
    if result.checks.problems:
        typer.echo("Not ready; a real run would stop here:", err=True)
        for problem in result.checks.problems:
            typer.echo(f"- {problem}", err=True)
        raise typer.Exit(1)


@app.command("campaign")
def campaign_command(
    config: Path = typer.Argument(..., help="Campaign config JSON"),
    axes: str = typer.Option(
        "", "--axes", help="Axes to drive in turn, e.g. x,y,z; default the config's"
    ),
    arm: bool = _ARM_OPTION,
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Check the CK3M and the records' limits; drive nothing"
    ),
    resume: Path | None = typer.Option(
        None, "--resume", help="Carry on a stopped run: its directory, or 'latest'"
    ),
    reanalyse: Path | None = typer.Option(
        None,
        "--reanalyse",
        help="Check every record again and rewrite the report, no hardware: "
        "its directory or 'latest'",
    ),
    seed_offset: int = typer.Option(
        0,
        "--seed-offset",
        help="Add this to every segment's seed (not the references'): new "
        "realisations of the same design; give it again with --resume",
    ),
) -> None:
    """
    Record plant data: every segment of the campaign on every axis, raw
    captures kept and indexed in records.csv, references repeated through
    the session to show drift.

    Checks first, without driving: every record's peak and offset against
    the rig's limits, the CK3M (read only) and the PandA's command outputs.
    Ctrl-C once ends the current capture, keeps it and writes the report;
    --resume carries on from there.
    """

    campaign = CampaignConfig.from_json(config).with_seed_offset(seed_offset)
    if axes:
        campaign = campaign.with_axes([a.strip() for a in axes.split(",") if a.strip()])
    if reanalyse is not None:
        for path in reanalyse_campaign(
            campaign, find_campaign_run(campaign, reanalyse)
        ):
            typer.echo(str(path))
        return

    run = find_campaign_run(campaign, resume) if resume is not None else None

    async def _campaign() -> CampaignResult:
        stop = asyncio.Event()
        with stop_on_ctrl_c(stop):
            return await run_campaign(
                campaign,
                dry_run=dry_run,
                resume=run,
                stop=stop,
                echo=typer.echo,
                arm=_armer(campaign.ck3m, campaign.rig, arm),
            )

    try:
        result = asyncio.run(_campaign())
    except PreflightError as exc:
        typer.echo("Not ready; nothing was driven:", err=True)
        for problem in exc.problems:
            typer.echo(f"- {problem}", err=True)
        raise typer.Exit(1) from exc

    if result.record is not None:
        typer.echo(f"Run: {result.record}")
        for name in ("report.md", "plan.md"):
            if (result.record / name).exists():
                typer.echo(f"{name.split('.')[0].title()}: {result.record / name}")
    if result.checks.problems:
        typer.echo("Not ready; a real run would stop here:", err=True)
        for problem in result.checks.problems:
            typer.echo(f"- {problem}", err=True)
        raise typer.Exit(1)


@app.command("travel")
def travel_command(
    config: Path = typer.Argument(..., help="Travel config JSON"),
    axes: str = typer.Option(
        "", "--axes", help="Axes to search, e.g. x,y,z; default the config's"
    ),
    arm: bool = _ARM_OPTION,
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Check the CK3M and the limits; drive nothing"
    ),
    resume: Path | None = typer.Option(
        None, "--resume", help="Carry on a stopped run: its directory, or 'latest'"
    ),
    reanalyse: Path | None = typer.Option(
        None,
        "--reanalyse",
        help="Judge a run's end searches again with this config's contact "
        "tests and rewrite its report, no hardware: its directory or 'latest'",
    ),
) -> None:
    """
    Find the end stops: each axis out both ways, then every corner (two axes
    together), in slow ramps that step out until the stage stops following
    its spring. Reports each end, the span per axis and a safe_offset.

    Ctrl-C once finishes the level playing (it ramps back to zero), then
    reports; --resume keeps the searches already finished.
    """

    travel = TravelConfig.from_json(config)
    if axes:
        travel = travel.with_axes([a.strip() for a in axes.split(",") if a.strip()])
    if reanalyse is not None:
        typer.echo(str(reanalyse_travel(travel, find_travel_run(travel, reanalyse))))
        return
    run = find_travel_run(travel, resume) if resume is not None else None

    async def _travel() -> TravelResult:
        stop = asyncio.Event()
        with stop_on_ctrl_c(stop):
            return await run_travel(
                travel,
                dry_run=dry_run,
                resume=run,
                stop=stop,
                echo=typer.echo,
                arm=_armer(travel.ck3m, travel.rig, arm),
            )

    try:
        result = asyncio.run(_travel())
    except PreflightError as exc:
        typer.echo("Not ready; nothing was driven:", err=True)
        for problem in exc.problems:
            typer.echo(f"- {problem}", err=True)
        raise typer.Exit(1) from exc
    except EncoderLostError as exc:
        typer.echo(f"Stopped: {exc}", err=True)
        raise typer.Exit(1) from exc

    if result.record is not None:
        typer.echo(f"Run: {result.record}")
        typer.echo(f"Report: {result.record / 'report.md'}")
    if result.checks.problems:
        typer.echo("Not ready; a real run would stop here:", err=True)
        for problem in result.checks.problems:
            typer.echo(f"- {problem}", err=True)
        raise typer.Exit(1)


@contextlib.contextmanager
def stop_on_ctrl_c(stop: asyncio.Event) -> Iterator[None]:
    """
    The first Ctrl-C sets 'stop': the run hands back, ends its capture and
    still reports. A second abandons it, unwinding as any interruption does
    (the hand-back still runs, but the data and report may be lost).
    """

    loop = asyncio.get_running_loop()
    main = asyncio.current_task()

    def on_sigint() -> None:
        if not stop.is_set():
            typer.echo(
                "\nStopping: handing back and saving the capture "
                "(Ctrl-C again to abandon)",
                err=True,
            )
            stop.set()
        elif main is not None:
            main.cancel()

    loop.add_signal_handler(signal.SIGINT, on_sigint)
    try:
        yield
    finally:
        loop.remove_signal_handler(signal.SIGINT)


@app.command()
def drive(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Preview only; do not touch the PandA"
    ),
    shadow_lqr: bool = typer.Option(
        False,
        "--shadow-lqr",
        help="Also run the LQR on the same inputs, output unwired, and report "
        "whether its gains streamed and how it compares with the PID",
    ),
    lqr: bool = typer.Option(
        False,
        "--lqr",
        help="Drive with the LQR instead of the PID: the axis's encoder output "
        "reports the LQR's output for the run, under a watchdog, with the other "
        "LQR setpoints at zero",
    ),
    no_watchdog: bool = typer.Option(
        False,
        "--no-watchdog",
        help="With --lqr: the watchdog only records and never hands back. "
        "DANGEROUS: nothing stops a runaway but the operator (Ctrl-C once: "
        "hands back, keeps the data, writes the report) and the drive's own "
        "limits",
    ),
    capture_rate: float = typer.Option(
        0.0,
        "--capture-rate",
        help="Capture at this rate in Hz instead of the rig's sample_rate_hz",
    ),
    arm: bool = _ARM_OPTION,
    loop: str = typer.Option(
        "pid",
        "--loop",
        help="The rig's PID loop to drive with, by section name (pid, servo_pid, ...)",
    ),
) -> None:
    """
    Play each axis's trajectory closed-loop and report the following error.
    """

    if lqr and shadow_lqr:
        raise typer.BadParameter("--lqr and --shadow-lqr are exclusive")
    if no_watchdog and not lqr:
        raise typer.BadParameter("--no-watchdog only applies with --lqr")
    config_obj = ExperimentConfig.from_json(config)
    if loop != "pid":
        config_obj = dataclasses.replace(config_obj, rig=config_obj.rig.with_loop(loop))
    if capture_rate:
        config_obj = config_obj.with_capture_rate(capture_rate)

    async def _drive() -> list[Path]:
        stop = asyncio.Event()
        with stop_on_ctrl_c(stop):
            return await run_drive(
                config_obj,
                dry_run=dry_run,
                shadow_lqr=shadow_lqr,
                close_lqr=lqr,
                lqr_watchdog=not no_watchdog,
                stop=stop,
                arm=_armer(config_obj.ck3m, config_obj.rig, arm),
                echo=typer.echo,
            )

    try:
        written = asyncio.run(_drive())
    except PreflightError as exc:
        typer.echo("Not ready; nothing was driven:", err=True)
        for problem in exc.problems:
            typer.echo(f"- {problem}", err=True)
        raise typer.Exit(1) from exc

    for path in written:
        typer.echo(str(path))


@app.command()
def reset(
    config: Path = typer.Argument(
        ..., help="The rig TOML, or any experiment config JSON (for its rig)"
    ),
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Only list what is not idle; write nothing"
    ),
) -> None:
    """
    Put the board back as janus leaves it between runs.

    The encoder output back on the PID, every other axis's amplifier command
    at ZERO, the PID and LQR in reset, the PGENs
    stopped, the LQR's inputs, its replay generator and hold counters idle,
    the encoders' capture SCALE 1, and PCAP disarmed. Lists each field it
    changed. For a run that did not finish putting the board back.
    """

    from janus_motus.panda import Panda, reset_board

    rig = (
        RigSpec.from_toml(config)
        if config.suffix == ".toml"
        else ExperimentConfig.from_json(config).rig
    )

    async def _reset() -> list[tuple[str, str, str]]:
        async with Panda(rig.panda_address) as panda:
            return await reset_board(panda, rig, dry_run=dry_run)

    changes = asyncio.run(_reset())
    if not changes:
        typer.echo("Already idle; nothing to change")
    verb = "would set" if dry_run else "set"
    for name, was, now in changes:
        typer.echo(f"{name}: {was} -> {verb} {now}")


@app.command()
def noise(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
    duration: float = typer.Option(50.0, "--duration", help="Seconds to capture"),
    hold: bool = typer.Option(
        False,
        "--hold",
        help="Release the PID onto a zero setpoint (closed-loop hold) instead "
        "of leaving it in reset",
    ),
    label: str = typer.Option(
        "", "--label", help="Free text for the report, e.g. 'amp off'"
    ),
    capture_rate: float = typer.Option(
        0.0,
        "--capture-rate",
        help="Capture at this rate in Hz instead of the rig's sample_rate_hz",
    ),
) -> None:
    """
    Capture every encoder with nothing driven: the noise floor.
    """

    config_obj = ExperimentConfig.from_json(config)
    if capture_rate:
        config_obj = config_obj.with_capture_rate(capture_rate)
    written = asyncio.run(run_noise(config_obj, duration, hold=hold, label=label))

    for path in written:
        typer.echo(str(path))


@app.command()
def trajectory(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
) -> None:
    """
    Render and save each axis's setpoint trajectory for review.
    """

    written = write_drive_preview(ExperimentConfig.from_json(config))

    for path in written:
        typer.echo(str(path))


@app.command()
def analyse(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
    capture: Path = typer.Argument(
        Path("latest"),
        help="Capture HDF5, a run directory, or 'latest' (the default)",
    ),
    axis: str = typer.Option("", "--axis", help="Axis; defaults to the first"),
    window: str = typer.Option(
        "", "--window", help="Seconds to summarise, as START:END (e.g. 4:10)"
    ),
) -> None:
    """
    Re-plot and re-report a capture already on disk. No hardware.

    Works for drive and injection captures alike, and writes beside the
    capture without touching the run's original report. A recon run
    directory is re-analysed whole: its plots, data and report are rewritten,
    the first report kept as report_original.md.
    """

    config_obj = ExperimentConfig.from_json(config)
    run_dir = config_obj.latest_run_dir() if str(capture) == LATEST else capture
    if run_dir.is_dir() and is_recon_run(run_dir):
        for path in reanalyse_recon(config_obj, run_dir):
            typer.echo(str(path))
        return

    target = axis or config_obj.axes[0]
    h5 = str(find_capture(config_obj, capture))

    if is_injection(h5):
        written = report_injection(config_obj, target, h5, reanalysis=True)
    else:
        span = None
        if window:
            start, _, end = window.partition(":")
            span = (float(start), float(end))
        written = reanalyse_drive(config_obj, target, h5, span)

    for path in written:
        typer.echo(str(path))


@app.command()
def inject(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
    amplitude: float = typer.Option(..., help="Peak offset in encoder counts"),
    ramp: float = typer.Option(3.0, help="Seconds from zero to the peak"),
    dwell: float = typer.Option(1.0, help="Seconds held at each end"),
    axis: str = typer.Option("", "--axis", help="Axis; defaults to the first"),
    encoder_sign: int = typer.Option(
        1, help="Sign of the encoder term in CALC; flip if the stage walks"
    ),
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Print the profile and exit; no PandA"
    ),
) -> None:
    """
    DRIVES THE STAGE. Inject a position offset with the PID held in reset.

    Tells a fault in the control stage from one downstream of it. The real
    encoder stays in the loop, so the stage moves by the injection and stops;
    if it instead walks away, encoder_sign is wrong for this rig -- stop it.
    Only for a downstream controller that closes its own position loop: not
    for the CK3M pass-through, which would take the position as its command.
    """

    config_obj = ExperimentConfig.from_json(config)
    target = axis or config_obj.axes[0]
    spec = InjectionSpec(amplitude=amplitude, ramp=ramp, dwell=dwell)
    values = injection(spec, config_obj.rig.pgen_rate_hz)

    typer.echo(
        f"{target}: {len(values):,} points over {spec.duration:g} s, peak "
        f"{spec.amplitude:,.0f} counts "
        f"({spec.amplitude * config_obj.rig.nm_per_count:,.1f} nm), "
        f"max step {float(abs(np.diff(values)).max()):.1f} counts"
    )
    if dry_run:
        typer.echo(f"table head: {to_table(values)[:4]} ... {to_table(values)[-2:]}")
        return

    for path in asyncio.run(run_injection_test(config_obj, target, spec, encoder_sign)):
        typer.echo(str(path))


@app.command()
def plot(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
    capture: Path = typer.Argument(
        Path("latest"),
        help="Capture HDF5, a run directory, or 'latest' (the default)",
    ),
    axis: str = typer.Option("", "--axis", help="Axis; defaults to the first"),
) -> None:
    """
    Open a capture in an interactive viewer: pick keys and colours, zoom, FFT.

    No hardware. Needs the gui extra: uv sync --extra gui.
    """

    try:
        from janus_motus.gui.plotter import show
    except ImportError as exc:  # the gui extra is not installed
        typer.echo(
            f"The viewer needs the gui extra ({exc}). "
            "Install it with: uv sync --extra gui",
            err=True,
        )
        raise typer.Exit(1) from exc

    from janus_motus.plotdata import StyleStore, load_capture

    config_obj = ExperimentConfig.from_json(config)
    # Beside the runs, on the scratch disk: survives container rebuilds,
    # which ~/.config would not.
    styles = StyleStore(config_obj.out_dir / "plot_styles.json")
    show(load_capture(find_capture(config_obj, capture), config_obj, axis), styles)


@app.command()
def gui(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
) -> None:
    """
    Launch the desktop app. Needs the gui extra: uv sync --extra gui.
    """

    try:
        from janus_motus.gui.main import launch
    except ImportError as exc:  # the gui extra is not installed
        typer.echo(
            f"The desktop app needs the gui extra ({exc}). "
            "Install it with: uv sync --extra gui",
            err=True,
        )
        raise typer.Exit(1) from exc

    launch(str(config))


board_app = typer.Typer(
    add_completion=False,
    help="PandA images: their blocks and fields, and whether a rig fits one.",
)
app.add_typer(board_app, name="board")

# Where `board import` keeps each image's field list.
BOARDS_DIR = Path(__file__).resolve().parents[2] / "boards"


@board_app.command("import")
def board_import(
    config_d: Path = typer.Argument(
        ..., help="An image build's autogen/config_d directory"
    ),
    name: str = typer.Argument(..., help="Image name, e.g. pandabox-lqr-0.2.0"),
    boards: Path = typer.Option(BOARDS_DIR, "--boards", help="Where boards live"),
) -> None:
    """
    Copy an image's config, registers and description into boards/<name>,
    for a rig's `board = ...` to point at.
    """

    import shutil

    from janus_motus.rig.board import Board

    board = Board.from_config_d(config_d, name)  # refuse what will not parse
    target = boards / name
    if target.exists():
        typer.echo(f"{target} exists; pick another name", err=True)
        raise typer.Exit(1)
    target.mkdir(parents=True)
    for part in ("config", "registers", "description"):
        if (config_d / part).is_file():
            shutil.copy2(config_d / part, target / part)
    bases = ", ".join(
        f"{b.name} {b.base}" for b in board.blocks.values() if b.base is not None
    )
    typer.echo(f"{target}: {len(board.blocks)} blocks ({bases})")


@board_app.command("check")
def board_check(
    rig_toml: Path = typer.Argument(..., help="Rig TOML naming a board"),
    live: bool = typer.Option(
        False, "--live", help="Also compare the board file with the PandA (queries)"
    ),
) -> None:
    """
    Check that every field the rig names is in its image, and with --live
    that the PandA on the wire is that image.
    """

    from janus_motus.panda import Panda
    from janus_motus.rig import RigSpec
    from janus_motus.rig.board import live_differences

    rig = RigSpec.from_toml(rig_toml)
    if rig.board is None:
        typer.echo(f"{rig_toml} names no board", err=True)
        raise typer.Exit(1)
    board = rig.board
    problems = rig.board_problems()
    if live:

        async def _live() -> list[str]:
            async with Panda(rig.panda_address) as panda:
                return await live_differences(board, panda.query)

        problems += asyncio.run(_live())
    for problem in problems:
        typer.echo(f"- {problem}", err=True)
    if problems:
        raise typer.Exit(1)
    where = f"{rig.panda_address} and " if live else ""
    typer.echo(f"{where}{rig.name} match the {board.name} image.")


image_app = typer.Typer(
    add_completion=False,
    help="Build PandA images: stage, check, fpga and rootfs (build host), "
    "flash, verify. `image steps` walks through it.",
)
app.add_typer(image_app, name="image")


def _image_cfg():  # noqa: ANN202
    from janus_motus.image import BuildConfig

    return BuildConfig.load()


def _image_fail(exc: Exception) -> None:
    typer.echo(f"Stopped: {exc}", err=True)
    raise typer.Exit(1) from exc


@image_app.command("steps")
def image_steps(
    nn: str = typer.Option("", "--nn", help="Network; default the staged one"),
) -> None:
    """
    The whole build and flash, step by step, with where each step runs.
    """

    from janus_motus.image import staged_nn, steps

    cfg = _image_cfg()
    if not nn:
        try:
            nn = staged_nn(cfg)
        except FileNotFoundError:
            nn = "<name>"
    typer.echo("\n".join(steps(cfg, nn)))


@image_app.command("sync")
def image_sync(
    source: Path | None = typer.Option(
        None, "--from", help="The VHDL repo checkout; default fpga/sources.toml's"
    ),
    check_only: bool = typer.Option(
        False, "--check", help="Report what differs from upstream; change nothing"
    ),
) -> None:
    """
    Refresh fpga/modules from the upstream VHDL repo (fpga/sources.toml),
    with this image's settings applied.
    """

    from janus_motus.image import sync

    report = sync(upstream=source, check=check_only)
    state = f"{report.commit[:8]}{' + local changes' if report.dirty else ''}"
    typer.echo(f"Upstream {report.upstream} at {state}")
    for name in report.changed:
        typer.echo(f"  {'differs' if check_only else 'updated'}: {name}")
    for name in report.missing:
        typer.echo(f"  missing upstream: {name}", err=True)
    typer.echo(f"{len(report.changed)} changed, {report.unchanged} unchanged.")
    if report.missing:
        raise typer.Exit(1)


@image_app.command("stage")
def image_stage(
    nn: str = typer.Option(..., "--nn", help="Network from nn/controllers to build in"),
) -> None:
    """
    Fetch the pinned framework into build/ and lay janus's modules, app and
    the chosen network over it.
    """

    from janus_motus.image import ImageError, Sources, stage, sync

    cfg = _image_cfg()
    try:
        staged = stage(cfg, nn)
    except ImageError as exc:
        _image_fail(exc)
        return
    typer.echo(
        f"Staged {cfg.app} {cfg.version}: framework {staged.framework_commit[:8]}, "
        f"modules {', '.join(staged.modules)}, network {nn}, in {staged.fpga_tree}"
    )
    # A module edited upstream but not synced would build the old RTL.
    if Sources.load().upstream_path.is_dir():
        behind = sync(check=True)
        if behind.changed or behind.missing:
            typer.echo(
                f"Warning: the modules are behind {behind.upstream} "
                f"({', '.join(behind.changed + behind.missing)}): run "
                "`janus-motus image sync`, then stage again",
                err=True,
            )


@image_app.command("check")
def image_check(
    rig: Path | None = typer.Option(None, "--rig", help="Rig TOML to check against"),
) -> None:
    """
    Before Vivado: generate the app, check the block bases, compile every
    module's HDL together, and check the rig's fields against the new image.
    """

    from janus_motus.image import ImageError, check

    cfg = _image_cfg()
    try:
        report = check(cfg, rig)
    except ImageError as exc:
        _image_fail(exc)
        return
    bases = ", ".join(f"{b} {report.bases.get(b)}" for b in cfg.bases)
    typer.echo(f"Bases: {bases}. Compiled: {', '.join(report.compiled)}.")
    for problem in report.problems:
        typer.echo(f"- {problem}", err=True)
    if report.problems:
        raise typer.Exit(1)
    typer.echo(f"Ready to build {cfg.app} {cfg.version} (config_d: {report.config_d}).")


@image_app.command("fpga")
def image_fpga(
    collect_only: bool = typer.Option(
        False,
        "--collect-only",
        help="Take the last Vivado run's bitstream (if its timing is met); "
        "build nothing",
    ),
) -> None:
    """
    Build host: Vivado builds the staged tree; the bitstream and config_d go to
    build/images/<version>/ once timing is met.
    """

    from janus_motus.image import ImageError, collect, fpga

    try:
        out = collect(_image_cfg()) if collect_only else fpga(_image_cfg())
    except ImageError as exc:
        _image_fail(exc)
        return
    typer.echo(f"Bitstream and config_d: {out}")


@image_app.command("timing")
def image_timing(
    depth: int = typer.Option(6, help="Hierarchy levels to group paths by"),
) -> None:
    """
    On the build host, after a failed `image fpga`: every failing path of
    the last Vivado run, grouped by module (build/images/<version>/timing.csv).
    """

    from janus_motus.image import BuildConfig, ImageError, timing, timing_groups

    cfg = BuildConfig.load()
    try:
        csv, groups = timing(cfg)
    except ImageError as exc:
        typer.echo(f"Stopped: {exc}", err=True)
        raise typer.Exit(1) from exc
    if depth != 6:
        groups = timing_groups(csv.read_text(), depth)
    total = sum(g.paths for g in groups)
    typer.echo(f"Utilisation by block: {csv.parent / 'utilisation.rpt'}")
    typer.echo(f"{total} failing endpoints in {len(groups)} modules ({csv}):")
    for g in groups[:40]:
        typer.echo(
            f"  {g.worst_ns:8.3f} ns  {g.paths:5d} paths  {g.max_levels:3d} levels  "
            f"{g.module}"
        )


@image_app.command("rootfs")
def image_rootfs() -> None:
    """
    Build host: kas builds the image with this version's bitstream.
    """

    from janus_motus.image import ImageError, rootfs

    try:
        out = rootfs(_image_cfg())
    except ImageError as exc:
        _image_fail(exc)
        return
    typer.echo(f"Image: {out}")


@image_app.command("flash")
def image_flash(
    version: str = typer.Option("", "--version", help="Default fpga/build.toml's"),
    dry_run: bool = typer.Option(False, "--dry-run", help="Print the commands only"),
) -> None:
    """
    Swap the board's rootfs for the built one: copied under a new name,
    md5-checked on the board, the old one kept as .prev, then a reboot.
    Kill the CK3M motors first.
    """

    from janus_motus.image import ImageError, flash, flash_commands

    cfg = _image_cfg()
    version = version or cfg.version
    try:
        if dry_run:
            for cmd in flash_commands(cfg, version):
                typer.echo(" ".join(cmd))
            return
        flash(cfg, version, echo=typer.echo)
    except (ImageError, FileNotFoundError) as exc:
        _image_fail(exc)
        return
    typer.echo("Flashed; the board is rebooting. Then: janus-motus image verify")


@image_app.command("verify")
def image_verify(
    version: str = typer.Option("", "--version", help="Default fpga/build.toml's"),
    rig: Path | None = typer.Option(None, "--rig", help="Also check its outputs idle"),
) -> None:
    """
    The board runs the image just built: its FPGA version, every block and
    field, and (with --rig) every command output idle. Read-only.
    """

    from janus_motus.image import verify
    from janus_motus.panda import Panda

    cfg = _image_cfg()
    version = version or cfg.version

    async def _verify() -> tuple[list[str], list[str]]:
        async with Panda(cfg.panda_address) as panda:
            return await verify(cfg, version, panda, rig)

    lines, problems = asyncio.run(_verify())
    for line in lines:
        typer.echo(line)
    for problem in problems:
        typer.echo(f"- {problem}", err=True)
    if problems:
        raise typer.Exit(1)


@app.command()
def session(
    config: Path = typer.Argument(
        ..., help="Session config JSON, e.g. examples/session_compare.json"
    ),
    arm: bool = typer.Option(
        True,
        "--arm/--no-arm",
        help="Arm the motors first (every ck3m arm check), and re-arm after a "
        "trip when the config says continue_on_trip; --no-arm: they must be "
        "armed already, and a trip stops the session",
    ),
    leave_armed: bool = typer.Option(
        False,
        "--leave-armed",
        help="Leave the motors armed at the end (by default the session kills "
        "them, however it ends)",
    ),
    with_report: bool = typer.Option(
        True,
        "--report/--no-report",
        help="Write the following-error report (metrics, figures, GIFs) when "
        "the runs finish, as 'janus-motus report' does",
    ),
    report_gifs: bool = typer.Option(
        True, "--report-gifs/--no-report-gifs", help="Animate each run in the report"
    ),
    dry_run: bool = typer.Option(
        False, "--dry-run", help="List the plan and its duration; touch nothing"
    ),
) -> None:
    """
    A comparison session: every item's
    references under each controller, interleaved and repeated, each run
    guarded (watchdog, kill on trip) from the measured rest, noise floors at
    the start and end; one report (summary.md, runs.csv, session.json).
    """

    from janus_motus.ck3m_motors import Ck3mKill, axes_armer
    from janus_motus.panda import Panda
    from janus_motus.profile import PreflightError, check_ck3m
    from janus_motus.session import SessionConfig, estimate_s, plan, run_session

    cfg = SessionConfig.from_json(config)
    if cfg.ck3m is None:
        typer.echo("A session needs the config to name its ck3m", err=True)
        raise typer.Exit(2)
    runs = plan(cfg)
    typer.echo(
        f"Session {cfg.name}: {len(runs)} runs plus noise floors "
        f"({cfg.noise_floor_s:g} s idle and held, start and end), about "
        f"{estimate_s(cfg, runs) / 60:.0f} min. Controllers: "
        f"{', '.join(cfg.controllers)}; "
        + (
            "re-arm and continue after a trip."
            if cfg.continue_on_trip and arm
            else "a trip stops the session."
        )
        + (" Motors armed at the start" if arm else " Motors must be armed already")
        + ("; left armed at the end." if leave_armed else "; killed at the end.")
    )
    for item in cfg.items:
        n = sum(1 for r in runs if r.item.name == item.name)
        cases = len({r.case.name for r in runs if r.item.name == item.name})
        guard = {c: cfg.guard_for(item, c) for c in cfg.controllers_for(item)}
        typer.echo(
            f"  {item.name} ({item.kind}, {'/'.join(item.axes)}): {cases} case(s) x "
            f"{cfg.repeats_for(item)} repeat(s) x "
            f"{'/'.join(cfg.controllers_for(item))} = {n} runs; watchdog "
            + ", ".join(
                f"{c} {g.max_error_um:g} um / {g.max_output:g} counts"
                for c, g in guard.items()
            )
        )
    if dry_run:
        return

    spec = cfg.ck3m
    rig = cfg.rig
    axes = [a.name for a in rig.axes][:3]
    rearm = axes_armer(spec, rig, PASSTHROUGH_EXPECTED) if arm else None

    async def _kill_at_end(why: str) -> None:
        # However the session ended (done, stopped, failed, Ctrl-C): the
        # motors killed and read back, before the report is written.
        try:
            async with Ck3mKill(spec) as killer:
                await killer(why)
            typer.echo(
                f"CK3M: motors {', '.join(map(str, spec.motors))} killed ({why})."
            )
        except Exception as exc:  # noqa: BLE001 - never mask how the session ended
            typer.echo(
                f"CK3M: KILLING THE MOTORS FAILED ({type(exc).__name__}: {exc}): "
                f"kill them now: 'uv run janus-motus ck3m kill <the CK3M config>' "
                f"({spec.name})",
                err=True,
            )

    async def _run():  # type: ignore[no-untyped-def]
        why = "the session failed"
        try:
            if rearm is not None:
                lines, refused = await rearm(axes)
                for line in lines:
                    typer.echo(line)
                if refused:
                    why = "arming was refused"
                    raise PreflightError(refused)
            checks = await check_ck3m(spec, axes, cfg.rate_hz)
            for line in checks.lines:
                typer.echo(line)
            if checks.problems:
                why = "the CK3M checks failed"
                raise PreflightError(checks.problems)
            async with Ck3mKill(spec) as killer, Panda(rig.panda_address) as panda:
                done = await run_session(
                    panda,
                    cfg,
                    echo=typer.echo,
                    kill=killer,
                    rearm=rearm if cfg.continue_on_trip else None,
                )
            why = (
                "the session finished"
                if done[2].get("completed")
                else "the session stopped"
            )
            return done
        except asyncio.CancelledError:
            why = "interrupted"
            raise
        finally:
            if not leave_armed:
                await _kill_at_end(why)

    from janus_motus.ck3m import Ck3mError

    try:
        record, rows, meta = asyncio.run(_run())
    except PreflightError as exc:
        typer.echo(f"Not run: {exc}", err=True)
        raise typer.Exit(1) from exc
    except Ck3mError as exc:
        typer.echo(f"Not run: CK3M: {exc}", err=True)
        raise typer.Exit(1) from exc
    typer.echo(
        f"Session {'complete' if meta.get('completed') else 'STOPPED'}: {len(rows)} "
        f"runs, {len(meta.get('trips', []))} trips. Summary: {record / 'summary.md'}"
    )
    if with_report and rows:
        from janus_motus.run_report import report_session

        typer.echo("Writing the following-error report...")
        try:
            path = report_session(record, gifs=report_gifs)
            typer.echo(f"Report: {path}")
        except Exception as exc:  # noqa: BLE001 - the runs are saved regardless
            typer.echo(
                f"The report failed ({type(exc).__name__}: {exc}); the runs are "
                f"saved: regenerate with 'janus-motus report {record}'",
                err=True,
            )
    if not meta.get("completed"):
        raise typer.Exit(1)


@app.command("export")
def export_cmd(
    sources: list[Path] = typer.Argument(..., help="Run directories or files"),
    to: Path = typer.Option(
        ..., "--to", help="Destination folder (e.g. the USB drive)"
    ),
    part_gb: float = typer.Option(
        3.9, "--part-gb", help="Largest part, GB (1e9 bytes)"
    ),
    root: Path | None = typer.Option(
        None, "--root", help="Keep paths relative to this (default: the common parent)"
    ),
) -> None:
    """
    Pack runs into numbered tar parts of at most --part-gb each (for a
    filesystem with a 4 GB file limit), with a sha256 manifest and
    unpack.py: on the receiving machine, 'python unpack.py <folder> <dest>'
    reassembles and verifies every file (standard library only).
    """

    from janus_motus.export import export

    if part_gb <= 0.01 or part_gb > 4.0:
        raise typer.BadParameter("--part-gb must be between 0.01 and 4")
    export(sources, to, root=root, part_bytes=int(part_gb * 1e9), echo=typer.echo)


@app.command("unpack")
def unpack_cmd(
    export_dir: Path = typer.Argument(..., help="A folder 'export' wrote"),
    dest: Path = typer.Argument(..., help="Where to extract"),
) -> None:
    """Verify and extract an export (the same as its unpack.py)."""

    from janus_motus.export_unpack import unpack

    problems = unpack(export_dir, dest, echo=typer.echo)
    if problems:
        for p in problems:
            typer.echo(f"  {p}")
        raise typer.Exit(1)
    typer.echo("Every file extracted and verified (size and sha256).")


@app.command()
def figures(
    session: Path = typer.Argument(..., help="A session's run directory"),
    gifs: bool = typer.Option(True, "--gifs/--no-gifs", help="Also render the GIFs"),
) -> None:
    """
    The write-up's figures from a comparison session, into <session>/figures:
    the tracking gain of the PID against the NN, the drive error, two NN
    repeats on the drive ramp, the percentile sweep (PNG and SVG); and GIFs of
    NN vs PID on one path and the NN on 3D paths (error magnified, labelled).
    """

    from janus_motus.figures import make_all

    for path in make_all(session, gifs=gifs):
        typer.echo(str(path))


@app.command()
def report(
    session: Path = typer.Argument(..., help="A session's run directory"),
    gifs: bool = typer.Option(True, "--gifs/--no-gifs", help="Also animate each run"),
    all_cases: bool = typer.Option(
        False, "--all-cases", help="Figures for every case, suite items included"
    ),
) -> None:
    """
    Following-error report for every item, case and controller of a session,
    any number of axes: per axis and for the total (the error norm), mean,
    std, RMS, |e| percentiles and worst, signed percentile bands; mean ± std
    over repeats; repeat 1's figure (path, each axis's error, the total) and
    animation. Into <session>/report, with report.md.
    """

    from janus_motus.run_report import report_session

    typer.echo(str(report_session(session, gifs=gifs, all_cases=all_cases)))


nn_app = typer.Typer(
    help="The NN controller on the PandA: shadow checks, guarded runs, the "
    "evaluation suite and their analysis.",
    no_args_is_help=True,
)
app.add_typer(nn_app, name="nn")

sim_app = typer.Typer(
    help="Simulate the NN's closed loop on a stage model fitted to the measured "
    "FRFs: the bit-exact NN, the 10 kHz command hold and the "
    "encoder as the NN reads it. Offline: no hardware.",
    no_args_is_help=True,
)
app.add_typer(sim_app, name="sim")

tune_app = typer.Typer(
    help="Bayesian-optimisation tuning of SERVO_PID1's gains (needs the "
    "'tune' extra: uv sync --extra tune).",
    no_args_is_help=True,
)
app.add_typer(tune_app, name="tune")


@tune_app.command("check-sim")
def tune_check_sim(
    session: Path = typer.Argument(..., help="A session run dir with servo runs"),
    plan: Path = typer.Option(
        Path("examples/tune_servo.json"), "--plan", help="For the plant and gains"
    ),
    select: str = typer.Option("", "--select", help="Only runs whose path has this"),
    every: int = typer.Option(1, "--every", help="Every Nth run only"),
) -> None:
    """
    Replay recorded SERVO_PID runs through the simulated loop (their own
    setpoints and rest, the plan's rig gains) and compare with the stage:
    RMS, trips and the 10-80 Hz error peak. The gate before trusting 'tune sim'.
    """

    from janus_motus.stage_sim import StageModel
    from janus_motus.tune.check import check_run, servo_runs, table
    from janus_motus.tune.objective import TuneConfig

    cfg = TuneConfig.from_json(plan)
    model = StageModel.load(cfg.plant).for_axis(cfg.axis_index)
    encoder = cfg.session.axis_rig.pid_axis().encoder
    runs = servo_runs(session, select)[::every]
    if not runs:
        raise typer.BadParameter(f"no servo runs under {session}")
    checks = []
    for r in runs:
        checks.append(check_run(model, cfg.rig_gains, r, encoder))
        typer.echo(f"  {r.relative_to(session)}", err=True)
    text = table(checks, session)
    out = session / "tune_check_sim.md"
    out.write_text(text)
    typer.echo(text)
    typer.echo(f"Written: {out}")


@tune_app.command("hw")
def tune_hw(
    plan: Path = typer.Argument(..., help="The tune plan the sim run used"),
    sim_run: Path = typer.Option(
        ..., "--from", help="A 'tune sim' run directory (its best.json)"
    ),
    resume: Path | None = typer.Option(
        None, "--resume", help="Continue a 'tune hw' run directory"
    ),
    arm: bool = typer.Option(
        True,
        "--arm/--no-arm",
        help="Arm the motors first and re-arm after a trip (as 'session'); "
        "--no-arm: they must be armed already, and a trip stops the tune",
    ),
    leave_armed: bool = typer.Option(
        False, "--leave-armed", help="Leave the motors armed at the end"
    ),
    yes: bool = typer.Option(False, "--yes", help="Skip the confirmation"),
    baseline: Path | None = typer.Option(
        None,
        "--baseline",
        help="Score against this baseline.json (or a 'tune hw' run holding one) "
        "instead of measuring the rig gains first",
    ),
    baseline_only: bool = typer.Option(
        False,
        "--baseline-only",
        help="Measure the rig gains' baseline (baseline.json) and stop",
    ),
) -> None:
    """
    Tune SERVO_PID1 on the stage (moves it), from a 'tune sim' result: the rig
    gains first measured on the tracking references (the score's baseline),
    then small guarded steps inside an envelope around the sim best, each
    candidate vetted in simulation first, the rig gains restored and read back
    after every trial; the motors killed at the end however it ends.
    """

    import json

    from janus_motus.ck3m import Ck3mError
    from janus_motus.ck3m_motors import Ck3mKill, axes_armer
    from janus_motus.panda import Panda
    from janus_motus.profile import PreflightError, check_ck3m
    from janus_motus.session import unwire_pid_axis, wire_pid_axis
    from janus_motus.tune.hardware import HwSettings, run_hw
    from janus_motus.tune.objective import TuneConfig

    sim_plan = json.loads((sim_run / "plan.json").read_text())
    cfg = TuneConfig.from_json(plan, sim_plan["objective"]["preset"])
    spec = cfg.session.ck3m
    if spec is None:
        typer.echo("The tune plan's session must name its ck3m", err=True)
        raise typer.Exit(2)
    hw = HwSettings.from_dict(cfg.hardware)
    rig = cfg.session.rig
    axes = [a.name for a in rig.axes][:3]
    typer.echo(
        f"tune hw {cfg.name}: objective {cfg.objective.preset} (the sim run's), "
        f"up to {hw.budget} trials of {len(cfg.roles['tracking'])} tracking + "
        f"{len(cfg.roles['tripping'])} tripping references, envelope x/÷"
        f"{hw.envelope:g}, stop after {hw.max_trips} trips. "
        + ("Motors armed at the start" if arm else "Motors must be armed already")
        + ("; left armed at the end." if leave_armed else "; killed at the end.")
    )
    rearm = axes_armer(spec, rig, PASSTHROUGH_EXPECTED) if arm else None

    async def confirm(text: str) -> bool:
        typer.echo(text)
        return yes or typer.confirm("Run it on the stage?", default=False)

    async def _kill_at_end(why: str) -> None:
        try:
            async with Ck3mKill(spec) as killer:
                await killer(why)
            typer.echo(
                f"CK3M: motors {', '.join(map(str, spec.motors))} killed ({why})."
            )
        except Exception as exc:  # noqa: BLE001 - never mask how the tune ended
            typer.echo(
                f"CK3M: KILLING THE MOTORS FAILED ({type(exc).__name__}: {exc}): "
                f"kill them now: 'uv run janus-motus ck3m kill <the CK3M config>'",
                err=True,
            )

    async def _run() -> Path:
        why = "the tune failed"
        try:
            if rearm is not None:
                lines, refused = await rearm(axes)
                for line in lines:
                    typer.echo(line)
                if refused:
                    why = "arming was refused"
                    raise PreflightError(refused)
            checks = await check_ck3m(spec, axes, cfg.session.rate_hz)
            for line in checks.lines:
                typer.echo(line)
            if checks.problems:
                why = "the CK3M checks failed"
                raise PreflightError(checks.problems)
            async with Ck3mKill(spec) as killer, Panda(rig.panda_address) as panda:
                await wire_pid_axis(panda, cfg.session, typer.echo)
                try:
                    root = await run_hw(
                        cfg, sim_run, panda, killer, rearm, typer.echo, resume,
                        confirm, baseline, baseline_only,
                    )  # fmt: skip
                finally:
                    await unwire_pid_axis(panda, cfg.session, typer.echo)
            why = "the tune finished"
            return root
        except asyncio.CancelledError:
            why = "interrupted"
            raise
        finally:
            if not leave_armed:
                await _kill_at_end(why)

    try:
        root = asyncio.run(_run())
    except PreflightError as exc:
        typer.echo(f"Not run: {exc}", err=True)
        raise typer.Exit(1) from exc
    except Ck3mError as exc:
        typer.echo(f"Not run: CK3M: {exc}", err=True)
        raise typer.Exit(1) from exc
    typer.echo(f"Run: {root}")


@tune_app.command("mode-id")
def tune_mode_id(
    plan: Path = typer.Argument(..., help="Tune plan: plant, axis (pid_axis)"),
    open_loop: Path = typer.Option(
        ...,
        "--open",
        help="An idle capture with the mode ringing (e.g. a "
        "session's floor_end_idle.h5)",
    ),  # fmt: skip
    closed: list[Path] = typer.Option(
        ..., "--closed", help="Closed-loop run dirs (nn_run.h5) under --gains"
    ),
    gains: Path = typer.Option(
        ...,
        "--gains",
        help="The gains the closed runs used: a gains TOML "
        "([pid.gains], e.g. a tune run's gains.toml)",
    ),  # fmt: skip
    near_hz: float = typer.Option(..., "--near", help="The model mode's Hz"),
    band: tuple[float, float] = typer.Option(
        ..., "--band", help="Band-pass around the ringing, Hz (lo hi)"
    ),
) -> None:
    """
    A lightly damped mode measured on the stage: its pole open
    loop and under known gains give its true damping and residue on the
    plan's axis. Prints the plan's plant_modes entry; edits nothing.
    """

    import json
    import tomllib

    import h5py
    import numpy as np

    from janus_motus.stage_sim import StageModel
    from janus_motus.tune.modes import Ringing, correction, fit_ringing
    from janus_motus.tune.objective import TuneConfig

    cfg = TuneConfig.from_json(plan)
    model = StageModel.load(cfg.plant).for_axis(cfg.axis_index)
    encoder = cfg.session.axis_rig.pid_axis().encoder + ".Value"
    g = {**cfg.rig_gains, **tomllib.loads(gains.read_text())["pid"]["gains"]}
    lo, hi = band

    def read(h5: Path) -> np.ndarray:
        with h5py.File(h5) as f:
            return np.asarray(f[encoder][:], float) * 0.256  # pyright: ignore

    ol = fit_ringing(read(open_loop), (lo, hi))
    typer.echo(f"open loop: {ol.rate:+.4f}/s at {ol.hz:.4f} Hz ({open_loop})")
    fits = []
    for run in closed:
        h5 = run if run.suffix == ".h5" else next(run.rglob("nn_run.h5"))
        fits.append(fit_ringing(read(h5), (lo, hi)))
        typer.echo(f"closed: {fits[-1].rate:+.4f}/s at {fits[-1].hz:.4f} Hz ({h5})")
    cl = Ringing(
        float(np.mean([f.rate for f in fits])), float(np.mean([f.hz for f in fits]))
    )
    entry = correction(
        model, cfg.axis, g, near_hz, ol, cl,
        f"tune mode-id: open {open_loop}, closed {len(closed)} run(s), "
        f"gains {gains}",
    )  # fmt: skip
    typer.echo(json.dumps(entry, indent=1))


@tune_app.command("rescore")
def tune_rescore(
    run: Path = typer.Argument(..., help="A 'tune hw' run directory"),
    baseline: Path = typer.Option(
        ...,
        "--baseline",
        help="A baseline.json, or a 'tune hw' run holding one (--baseline-only)",
    ),
) -> None:
    """
    Rescore a 'tune hw' run's stage trials against another baseline (no
    hardware): the ranking under both, written to <run>/rescore.md.
    """

    import json

    from janus_motus.tune.hardware import rescore
    from janus_motus.tune.objective import TuneConfig

    plan = json.loads((run / "plan.json").read_text())
    cfg = TuneConfig.from_json(Path(plan["plan"]), plan["objective"]["preset"])
    _, text = rescore(cfg, run, baseline)
    (run / "rescore.md").write_text(text)
    typer.echo(text)
    typer.echo(f"Written: {run / 'rescore.md'}")


@tune_app.command("sim")
def tune_sim(
    plan: Path = typer.Argument(..., help="A tune plan, e.g. examples/tune_servo.json"),
    objective: str | None = typer.Option(
        None,
        "--objective",
        help="tracking, tripping or blend (default: the plan's). A preset given "
        "here replaces the plan's whole objective, its weights, ceiling_db and "
        "floor_nm included",
    ),
    seeds: int | None = typer.Option(None, "--seeds", help="Default: the plan's"),
    budget: int | None = typer.Option(
        None, "--budget", help="Evaluations per seed (default: the plan's)"
    ),
    jobs: int | None = typer.Option(None, "--jobs", help="Processes (default: CPUs)"),
) -> None:
    """
    Tune SERVO_PID1's gains on the simulated stage: TuRBO, one seed per
    process. Writes the evaluations, a summary against the rig gains and a
    [pid.gains] snippet. No hardware; the rig is not edited.
    """

    from janus_motus.tune.objective import TuneConfig
    from janus_motus.tune.run import run_sim

    cfg = TuneConfig.from_json(plan, objective)
    root = run_sim(cfg, seeds, budget, jobs, objective, echo=typer.echo)
    typer.echo(f"Run: {root}")


@sim_app.command("fit")
def sim_fit(
    baseline: Path = typer.Argument(
        Path("examples/runs/profile/20261015-141040"),
        help="A profile run whose stitched FRFs are the stage",
    ),
    out: Path = typer.Option(
        Path("examples/runs/stage_sim/model.npz"), "--out", help="Model file"
    ),
    pairs: int = typer.Option(40, "--pairs", help="Complex pole pairs"),
    f_hi: float = typer.Option(6000.0, "--f-hi", help="Highest line fitted, Hz"),
    min_damping: float = typer.Option(
        0.01, "--min-damping", help="No fitted resonance sharper than this"
    ),
) -> None:
    """Fit the stage model (vector fitting) to a profile's FRFs and save it."""

    from janus_motus.stage_sim import fit_stage

    model = fit_stage(baseline, f_hi=f_hi, pairs=pairs, min_damping=min_damping)
    out.parent.mkdir(parents=True, exist_ok=True)
    model.save(out)
    info = model.info
    typer.echo(
        f"{len(model.poles)} poles; relative error median "
        f"{info['rel_error_median']:.3f}, p95 {info['rel_error_p95']:.3f}; diagonals "
        f"within {info['diag_error_db_max_40_400']:.2f} dB over 40-400 Hz"
    )
    typer.echo(f"Written: {out}")


@sim_app.command("export-plant")
def sim_export_plant(
    model: Path = typer.Option(
        Path("examples/runs/stage_sim/model.npz"), "--model", help="From 'sim fit'"
    ),
    out: Path = typer.Option(
        Path("nn/plants/modal-20261210"),
        "--out",
        help="Plant directory to write (an existing one is overwritten)",
    ),
) -> None:
    """
    Write the stage model and the NN loop's timing as a training plant for
    nn-motion-control (its ModalPlant): model.npz, timing.toml, a reference
    vector the implementation must reproduce, and the nn/plants entry.
    """

    from janus_motus.stage_sim import export_plant

    where = export_plant(model, out)
    typer.echo(f"Written: {where}")


@sim_app.command("replay")
def sim_replay(
    config: Path = typer.Argument(..., help="A session config with inject items"),
    model: Path = typer.Option(
        Path("examples/runs/stage_sim/model.npz"), "--model", help="From 'sim fit'"
    ),
    controller: str | None = typer.Option(
        None, "--controller", help="Default: the config's NN controller"
    ),
    out: Path | None = typer.Option(
        None, "--out", help="Default: examples/runs/stage_sim/<session name>"
    ),
    select: str = typer.Option(
        "", "--select", help="Only the items whose names contain this"
    ),
    ideal_encoder: bool = typer.Option(
        False, "--ideal-encoder", help="Fresh position every tick, fine counts"
    ),
) -> None:
    """
    Run a session's inject items through the simulated loop, recorded as the
    session would be, then the injection analysis on it (as 'nn injection'),
    so it compares line for line with the hardware session.
    """

    from janus_motus.injection import report
    from janus_motus.nn_linear import DEFAULT_BASELINE
    from janus_motus.nn_shadow import CONTROLLERS
    from janus_motus.session import SessionConfig
    from janus_motus.stage_sim import DEFAULT_ENCODER, EncoderTiming, replay_session

    cfg = SessionConfig.from_json(config)
    name = controller or cfg.nn_controller
    # A name under nn/controllers, or any directory holding an export.json
    # (a candidate straight from nn-motion-control export-fpga).
    ctrl = Path(name) if Path(name).is_dir() else CONTROLLERS / name
    where = out or Path("examples/runs/stage_sim") / cfg.name
    enc = (
        EncoderTiming(update_hz=1e6, count_nm=1e-3)
        if ideal_encoder
        else DEFAULT_ENCODER
    )
    session = replay_session(config, model, ctrl, where, select=select, encoder=enc)
    path = report(session, ctrl, DEFAULT_BASELINE)
    typer.echo(f"Simulated session: {session}")
    typer.echo(f"Analysis: {path}")


@nn_app.command("shadow")
def nn_shadow(
    config: Path = typer.Argument(
        ..., help="NN shadow config JSON, e.g. examples/nn_shadow.json"
    ),
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Show the plan and check the image; touch nothing"
    ),
) -> None:
    """
    Run the NN block with every amplifier output left alone and check its
    outputs against nn_model. mode "exact" (default): POS from PGEN1-3, REF
    at ZERO, REST test values, every tick's DAC word bit for bit. mode
    "live": POS from the encoders, REST their measured mean, REF from
    PGEN1-3 around it; passing when every difference is explained by
    encoder read slips, at most max_slips_per_1000 per 1000 ticks.
    """

    from janus_motus.nn_model import NnConstants
    from janus_motus.nn_shadow import LiveCheck, NnShadowConfig, ShadowCheck, shadow
    from janus_motus.panda import Panda

    cfg = NnShadowConfig.from_json(config)
    k = NnConstants.from_export(cfg.controller_dir)
    rig = cfg.rig
    missing: list[str] = []
    if rig.board is not None:
        wanted = [f"{cfg.block}.{f}" for f in ("INIT", "TICK", "ENABLE")]
        wanted += [
            f"{cfg.block}.{f}{i}"
            for f in ("POS", "REF", "HELD", "REST", "OUT")
            for i in range(k.n_axes)
        ]
        missing = rig.board.missing(wanted)
    if cfg.mode == "live":
        inputs = "POS from the encoders, REST measured, REF from the PGENs"
    else:
        inputs = f"POS from the PGENs, REF ZERO, REST {list(cfg.rest_counts)} counts"
    typer.echo(
        f"Shadow ({cfg.mode}) {cfg.controller} on {cfg.block}: {cfg.ticks()} "
        f"ticks at {cfg.rate_hz:g} Hz, {inputs}; amplifier outputs untouched."
    )
    if missing:
        typer.echo(f"The rig's image lacks {', '.join(missing)}", err=True)
        raise typer.Exit(1)
    if dry_run:
        return

    async def _run() -> tuple[Path, ShadowCheck | LiveCheck]:
        async with Panda(rig.panda_address) as panda:
            return await shadow(panda, cfg, echo=typer.echo)

    record, result = asyncio.run(_run())
    for line in result.lines():
        typer.echo(line)
    typer.echo(f"Run: {record}")
    if not result.exact:
        raise typer.Exit(1)


@nn_app.command("run")
def nn_run(
    config: Path = typer.Argument(
        ..., help="NN run config JSON, e.g. examples/nn_hold.json"
    ),
    arm: bool = _ARM_OPTION,
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Show the plan and the limits; touch nothing"
    ),
    against: list[Path] = typer.Option(
        [],
        "--against",
        help="A drive run (its directory) to score alongside, for a config made "
        "from a drive config (repeatable)",
    ),
) -> None:
    """
    Close the NN on the stage: rest measured, the reference played around it
    by PGEN1-3, every axis's output handed to the NN under the watchdog
    (window, following error, output, encoder HEALTH, NN STATUS). A trip
    kills the CK3M's motors and hands back.
    """

    from janus_motus.ck3m_motors import Ck3mKill
    from janus_motus.nn_model import NnConstants
    from janus_motus.nn_run import (
        SETTLE_S,
        NnRunConfig,
        NnRunResult,
        check_moves,
        motion_um,
        run_nn,
    )
    from janus_motus.panda import Panda
    from janus_motus.profile import PreflightError, check_ck3m

    cfg = NnRunConfig.from_json(config)
    k = NnConstants.from_export(cfg.controller_dir)
    rig = cfg.rig
    axes = cfg.axes(k.n_axes)
    if cfg.ck3m is None:
        typer.echo(
            "An NN run needs the config to name its ck3m: a trip must be able to "
            "kill the motors",
            err=True,
        )
        raise typer.Exit(2)
    if rig.board is not None:
        wanted = [f"{cfg.block}.{f}" for f in ("INIT", "TICK", "ENABLE", "STATUS")]
        wanted += [
            f"{cfg.block}.{f}{i}"
            for f in ("POS", "REF", "HELD", "REST", "OUT")
            for i in range(k.n_axes)
        ]
        missing = rig.board.missing(wanted)
        if missing:
            typer.echo(f"The rig's image lacks {', '.join(missing)}", err=True)
            raise typer.Exit(1)
    problems = check_moves(cfg, k.n_axes)
    if problems:
        for p in problems:
            typer.echo(p, err=True)
        raise typer.Exit(1)

    for run in against:
        if not (run / "manifest.json").exists():
            typer.echo(f"{run} is not a drive run (no manifest.json)", err=True)
            raise typer.Exit(2)
    if against and cfg.drive is None:
        typer.echo("--against needs a config made from a drive config", err=True)
        raise typer.Exit(2)

    motion = motion_um(cfg, k.n_axes)
    padding = (
        f"{cfg.drive.name}'s own table, no hold added"
        if cfg.drive is not None
        else f"{cfg.hold_s:g} s at rest either end"
    )
    typer.echo(
        f"NN {cfg.controller} on {cfg.block} at {cfg.rate_hz:g} Hz, closed on "
        f"{', '.join(axes)}: {len(motion) / cfg.rate_hz:.2f} s of reference "
        f"({padding}), after a {SETTLE_S:g} s hold at enable."
    )
    for i, axis in enumerate(axes):
        points = cfg.waypoints_um.get(axis)
        if cfg.drive is not None and axis in cfg.drive.axes:
            span = f"plays {cfg.drive.name}'s table"
        elif points:
            span = f"moves through {list(points)} um"
        else:
            span = "holds at rest"
        typer.echo(
            f"  {axis}: {span} (reference {motion[:, i].min():g} to "
            f"{motion[:, i].max():g} um)"
        )
    typer.echo(
        f"Watchdog ({'armed' if cfg.armed else 'WATCH ONLY'}): following error "
        f"{cfg.max_error_um:g} um, output {cfg.max_output:g} counts, window the "
        f"moves +-{cfg.window_margin_um:g} um; encoder HEALTH, {cfg.block}.STATUS. "
        "A trip kills the CK3M motors and hands back."
    )
    if dry_run:
        return

    spec = cfg.ck3m
    armer = _armer(spec, rig, arm)

    async def _run() -> NnRunResult:
        if armer is not None:
            armed, refused = await armer(axes)
            for line in armed:
                typer.echo(line)
            if refused:
                raise PreflightError(refused)
        checks = await check_ck3m(spec, axes, cfg.rate_hz)
        for line in checks.lines:
            typer.echo(line)
        if checks.problems:
            raise PreflightError(checks.problems)
        async with Ck3mKill(spec) as killer, Panda(rig.panda_address) as panda:
            return await run_nn(panda, cfg, echo=typer.echo, kill=killer)

    try:
        result = asyncio.run(_run())
    except PreflightError as exc:
        typer.echo(f"Not run: {exc}", err=True)
        raise typer.Exit(1) from exc
    for line in result.lines():
        typer.echo(line)
    typer.echo(f"Run: {result.record}")
    if cfg.drive is not None and not result.tripped:
        from janus_motus.nn_run import compare_runs

        lines, path = compare_runs(cfg, result.record, against)
        typer.echo("\n".join(lines))
        typer.echo(f"Comparison: {path}")
    if result.tripped:
        raise typer.Exit(1)


@nn_app.command("suite")
def nn_suite(
    config: Path = typer.Argument(
        ..., help="NN suite config JSON, e.g. examples/nn_suite_gentle.json"
    ),
    arm: bool = _ARM_OPTION,
    dry_run: bool = typer.Option(
        False, "--dry-run", help="List the cases and the limits; touch nothing"
    ),
) -> None:
    """
    Play the controller evaluation suite's workspace references (move, line,
    arc, spiral, helix, raster, smooth; drawn by nn/tools/draw_suite.py) one
    guarded closed-loop run each, stopping at the first trip; a table of
    each case's 3D error.
    """

    from janus_motus.ck3m_motors import Ck3mKill
    from janus_motus.nn_model import NnConstants
    from janus_motus.nn_suite import NnSuiteConfig, load_suite, run_suite, summary_lines
    from janus_motus.panda import Panda
    from janus_motus.profile import PreflightError, check_ck3m

    cfg = NnSuiteConfig.from_json(config)
    if cfg.ck3m is None:
        typer.echo("A suite needs the config to name its ck3m", err=True)
        raise typer.Exit(2)
    k = NnConstants.from_export(cfg.references_path.parents[1])
    axes = [a.name for a in cfg.rig.axes][: k.n_axes]
    suite = load_suite(cfg)
    total = sum(
        (len(c.path_um) + len(c.tail_um)) / cfg.rate_hz + 0.4 for c in suite.cases
    )
    typer.echo(
        f"Suite {cfg.name}: {len(suite.cases)} cases ({total:.0f} s of reference), "
        f"{len(suite.skipped)} skipped past the caps. Watchdog per case: error "
        f"{cfg.max_error_um:g} um, output {cfg.max_output:g}, window the case "
        f"+-{cfg.window_margin_um:g} um; stops at the first trip."
    )
    for c in suite.cases:
        typer.echo(
            f"  {c.name}: peak {c.peak_um:,.2f} um, "
            f"{c.peak_speed_um_s(cfg.rate_hz):,.0f} um/s"
        )
    for c, why in suite.skipped:
        typer.echo(f"  skip {c.name}: {why}")
    if dry_run or not suite.cases:
        return

    spec = cfg.ck3m
    armer = _armer(spec, cfg.rig, arm)

    async def _run():  # type: ignore[no-untyped-def]
        if armer is not None:
            armed, refused = await armer(axes)
            for line in armed:
                typer.echo(line)
            if refused:
                raise PreflightError(refused)
        checks = await check_ck3m(spec, axes, cfg.rate_hz)
        for line in checks.lines:
            typer.echo(line)
        if checks.problems:
            raise PreflightError(checks.problems)
        async with Ck3mKill(spec) as killer, Panda(cfg.rig.panda_address) as panda:
            return await run_suite(panda, cfg, suite, echo=typer.echo, kill=killer)

    try:
        record, results = asyncio.run(_run())
    except PreflightError as exc:
        typer.echo(f"Not run: {exc}", err=True)
        raise typer.Exit(1) from exc
    typer.echo("\n".join(summary_lines(cfg, suite, results)))
    typer.echo(f"Suite: {record}")
    if any(r.tripped for r in results):
        raise typer.Exit(1)


@nn_app.command("linearize")
def nn_linearize(
    controller: str = typer.Option(
        "",
        "--controller",
        help="A controller in nn/controllers (default: the one staged for the "
        "image build)",
    ),
    baseline: Path = typer.Option(
        Path("examples/runs/profile/20261015-141040"),
        "--baseline",
        help="A profile run whose stitched FRFs are the stage",
    ),
    out: Path = typer.Option(
        Path("examples/runs/nn_linear"),
        "--out",
        help="Directory for the prediction files",
    ),
    encoder: bool = typer.Option(
        True,
        "--encoder/--no-encoder",
        help="Feed the NN the position as the encoder reports it (15.15 kHz "
        "updates, whole counts) rather than a smooth one",
    ),
) -> None:
    """
    Predict, offline, where the NN's closed loop rings: the NN (bit-exact)
    linearised at rest and moving along +-x, +-y, +-z at 0.5 / 1.5 / 3 mm/s,
    closed with the measured stage; the sensitivity's peaks per operating
    point (prediction.json, prediction.md, sensitivity.png).
    """

    from janus_motus.image import staged_nn
    from janus_motus.nn_linear import Encoder, figure, predict, save, summary
    from janus_motus.nn_shadow import CONTROLLERS

    if not controller:
        try:
            controller = staged_nn(_image_cfg())
        except FileNotFoundError as exc:
            _image_fail(exc)

    preds = predict(
        CONTROLLERS / controller, baseline, encoder=Encoder() if encoder else None
    )
    save(preds, out)
    lines = summary(preds)
    (out / "prediction.md").write_text(
        f"# Predicted closed-loop peaks: {controller}\n\nStage: {baseline}\n\n"
        + "\n".join(lines)
        + "\n"
    )
    figure(preds, out)
    for line in lines:
        typer.echo(line)
    typer.echo(f"Written: {out}")


@nn_app.command("injection")
def nn_injection(
    session: Path = typer.Argument(..., help="A session run with inject items"),
    controller: str | None = typer.Option(
        None, "--controller", help="Default: the session's NN controller"
    ),
    baseline: Path | None = typer.Option(
        None, "--baseline", help="A profile run whose stitched FRFs are the stage"
    ),
) -> None:
    """
    Closed-loop injection analysis: the error's measured response to the
    reference multisine per operating point, against the NN linearised there
    (into <session>/injection). 'session --report' runs it too.
    """

    import json

    from janus_motus.injection import report
    from janus_motus.nn_linear import DEFAULT_BASELINE
    from janus_motus.nn_shadow import CONTROLLERS

    raw = json.loads((session / "session.json").read_text())
    name = controller or str(raw.get("nn_controller", "v13t-stage46"))
    path = report(session, CONTROLLERS / name, baseline or DEFAULT_BASELINE)
    if path is None:
        typer.echo("No inject runs in this session.")
        raise typer.Exit(1)
    typer.echo(path.read_text())
    typer.echo(f"Written: {path}")


@nn_app.command("compare")
def nn_compare(
    config: Path = typer.Argument(
        ..., help="The NN run's config, e.g. examples/nn_drive_x.json"
    ),
    run: Path = typer.Argument(..., help="The NN run's directory"),
    against: list[Path] = typer.Option(
        [],
        "--against",
        help="A drive run (its directory) to score alongside (repeatable)",
    ),
) -> None:
    """
    Score a finished NN drive-trajectory run against drive runs, no hardware:
    the same window stats, lead and end hold for each; writes comparison.md.
    """

    from janus_motus.nn_run import NnRunConfig, compare_runs

    cfg = NnRunConfig.from_json(config)
    lines, path = compare_runs(cfg, run, against)
    typer.echo("\n".join(lines))
    typer.echo(f"Comparison: {path}")


ck3m_app = typer.Typer(
    add_completion=False,
    help="The CK3M amplifier controller over SSH: read, check, arm, kill, "
    "pair and deploy (reads are queries only; changes are limited to an allowlist).",
)
app.add_typer(ck3m_app, name="ck3m")


@ck3m_app.command("survey")
def ck3m_survey(
    config: Path = typer.Argument(
        ..., help="CK3M config TOML, e.g. examples/ck3m.toml"
    ),
    out: Path | None = typer.Option(
        None, "--out", help="Write the survey here (Markdown); default: print it"
    ),
) -> None:
    """
    Read what the CK3M runs and how it boots (read-only): the project on its
    flash, the servo module, the startup scripts and load log, the mounts,
    tools and ssh setup, and the motor, clock and encoder elements.
    """

    from janus_motus.ck3m_survey import survey, survey_text

    spec = Ck3mSpec.from_toml(config)
    text = survey_text(spec, asyncio.run(survey(spec)))
    if out is None:
        typer.echo(text)
        return
    out.write_text(text)
    typer.echo(f"Survey: {out}")


# The pass-through project janus deploys to the CK3M, and what "locked" means.
PASSTHROUGH = Path(__file__).resolve().parents[2] / "ck3m" / "passthrough"
PASSTHROUGH_EXPECTED = PASSTHROUGH / "expected.toml"


@ck3m_app.command("verify")
def ck3m_verify(
    config: Path = typer.Argument(
        ..., help="CK3M config TOML, e.g. examples/ck3m.toml"
    ),
    expected: Path = typer.Option(
        PASSTHROUGH_EXPECTED,
        "--expected",
        help="The project's expected.toml",
    ),
) -> None:
    """
    Check the CK3M runs the expected project: every element its
    expected.toml lists, read (queries only) and compared.
    """

    from janus_motus.ck3m_verify import verify

    spec = Ck3mSpec.from_toml(config)
    try:
        result = asyncio.run(verify(spec, expected))
    except Ck3mError as exc:
        typer.echo(f"CK3M not reachable: {exc}", err=True)
        raise typer.Exit(1) from exc
    for problem in result.problems:
        typer.echo(f"- {problem}", err=True)
    if result.problems:
        typer.echo(
            f"{len(result.problems)} of {result.checked} elements differ from "
            f"{expected}",
            err=True,
        )
        raise typer.Exit(1)
    typer.echo(f"All {result.checked} elements as {expected} expects.")


@ck3m_app.command("pair")
def ck3m_pair(
    config: Path = typer.Argument(
        ..., help="CK3M config TOML, e.g. examples/ck3m.toml"
    ),
    project: Path = typer.Option(
        PASSTHROUGH, "--project", help="The locked project whose key file to update"
    ),
) -> None:
    """
    Pair janus with the CK3M: make the config's key if it is missing, install
    its public key on the CK3M over a password login (ssh asks for the
    password; janus never sees it), check key login, and write the key into
    the locked project so the CK3M restores it after a reboot once deployed.
    """

    from janus_motus.ck3m import Ck3mError, read_values
    from janus_motus.ck3m_pair import (
        install_command,
        key_path,
        make_key,
        public_key,
        write_project_key,
    )

    spec = Ck3mSpec.from_toml(config)
    path = key_path(spec)
    if path.is_file():
        typer.echo(f"Using the existing key {path}.")
    else:
        make_key(path)
        typer.echo(f"Made a new key: {path} (and {path.name}.pub).")
    line = public_key(path)

    typer.echo(
        f"Installing it on {spec.user}@{spec.host}: ssh asks for the CK3M's "
        "password (typed into ssh, not janus). Earlier janus keys there are "
        "replaced; other keys are kept."
    )
    done = subprocess.run(install_command(spec), input=line + "\n", text=True)
    if done.returncode != 0:
        typer.echo(f"Installing the key failed (ssh exit {done.returncode}).", err=True)
        raise typer.Exit(1)

    try:
        asyncio.run(read_values(spec, ["Sys.ServoPeriod"]))
    except Ck3mError as exc:
        typer.echo(f"Key login still fails: {exc}", err=True)
        raise typer.Exit(1) from exc
    typer.echo("Key login works.")

    keys = write_project_key(project, line)
    typer.echo(
        f"Wrote the key into {keys}. The CK3M keeps /root in RAM: deploy the "
        "project so its boot script restores the key after a reboot:\n"
        f"  uv run janus-motus ck3m deploy {config}"
    )


@ck3m_app.command("deploy")
def ck3m_deploy(
    config: Path = typer.Argument(
        ..., help="CK3M config TOML, e.g. examples/ck3m.toml"
    ),
    project: Path = typer.Option(
        PASSTHROUGH / "Project", "--project", help="The Power PMAC project to deploy"
    ),
    expected: Path = typer.Option(
        PASSTHROUGH_EXPECTED, "--expected", help="What the loaded project must set"
    ),
    yes: bool = typer.Option(
        False, "--yes", help="Copy to flash without asking (after every check passes)"
    ),
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Print the commands each step sends; send nothing"
    ),
) -> None:
    """
    Deploy a project to the CK3M over SSH and lock it on flash.

    Backs up the flash copy locally, kills the motors, uploads and loads the
    project, checks every element expected.toml lists, and only then (asking
    first) copies it to flash. The motors stay killed: arm them with
    `janus-motus ck3m arm` once the PandA's command outputs are idle.
    """

    from janus_motus.ck3m_deploy import (
        PREV,
        Deploy,
        DeployError,
        commands,
        restore_command,
        ssh_runner,
    )

    spec = Ck3mSpec.from_toml(config)
    if dry_run:
        for step, command in commands().items():
            typer.echo(f"{step}:\n  {command}")
        return
    backups = Path(__file__).resolve().parents[2] / "build" / "ck3m" / "backups"
    deploy = Deploy(
        spec,
        project,
        expected,
        backups,
        ssh_runner(spec),
        say=typer.echo,
        confirm=lambda q: yes or typer.confirm(q, default=False),
    )
    try:
        persisted = asyncio.run(deploy())
    except (DeployError, Ck3mError) as exc:
        typer.echo(f"Deploy stopped: {exc}", err=True)
        raise typer.Exit(1) from exc
    if persisted:
        typer.echo(
            "Locked. Prove it: power-cycle the CK3M, then\n"
            f"  uv run janus-motus ck3m verify {config}\n"
            f"To go back to the previous project: ssh in and run\n"
            f"  {restore_command(PREV)}\nthen reboot."
        )


def _ck3m_names(spec: Ck3mSpec, names: list[str], group: str) -> list[str]:
    chosen = [*(spec.group(group) if group else ()), *names]
    if not chosen:
        raise typer.BadParameter("give element names, --group, or both")
    for name in chosen:
        try:
            check_query(name)
        except ValueError as exc:
            raise typer.BadParameter(str(exc)) from exc

    return chosen


def _ck3m_lines(values: list[Ck3mValue]) -> list[str]:
    width = max(len(v.name) for v in values)
    return [
        f"{v.name:<{width}}  {v.error and f'! {v.error}' or v.text}" for v in values
    ]


_CK3M_CONFIG = typer.Argument(..., help="CK3M config TOML, e.g. examples/ck3m.toml")
_CK3M_NAMES = typer.Argument(None, help="Elements, e.g. Motor[1].Servo.Kp")
_CK3M_GROUP = typer.Option("", "--group", "-g", help="A [watch] group from the config")


_CK3M_MOTORS = typer.Option(
    None, "--motor", "-m", help="A motor to act on (repeatable); see 'motors'"
)


def _motor_lines(status: Sequence[MotorStatus]) -> None:
    for s in status:
        typer.echo(s.line())


@ck3m_app.command("status")
def ck3m_status(
    config: Path = _CK3M_CONFIG,
    motor: list[int] | None = _CK3M_MOTORS,
) -> None:
    """
    Each motor's loop, amplifier enable and fault, output, position and gain
    (every configured motor unless --motor names some). Queries only.
    """

    from janus_motus.ck3m_motors import check_motors, read_status

    spec = Ck3mSpec.from_toml(config)
    motors = check_motors(spec, motor)

    async def _status() -> list[MotorStatus]:
        async with Ck3mSession.for_spec(spec) as session:
            return list(await read_status(session, motors))

    try:
        _motor_lines(asyncio.run(_status()))
    except Ck3mError as exc:
        typer.echo(f"CK3M: {exc}", err=True)
        raise typer.Exit(1) from exc


@ck3m_app.command("kill")
def ck3m_kill(
    config: Path = _CK3M_CONFIG,
    motor: list[int] | None = _CK3M_MOTORS,
) -> None:
    """
    Open the loop and drop the amplifier enable (#n k) of every configured
    motor, or those --motor names, then read each back. Never refused.
    """

    from janus_motus.ck3m_motors import check_motors, kill

    spec = Ck3mSpec.from_toml(config)
    motors = check_motors(spec, motor)

    async def _kill() -> list[MotorStatus]:
        async with Ck3mSession.for_spec(spec) as session:
            return list(await kill(session, motors))

    try:
        _motor_lines(asyncio.run(_kill()))
    except Ck3mError as exc:
        typer.echo(f"CK3M: {exc}", err=True)
        raise typer.Exit(1) from exc
    typer.echo(f"Killed: Motor {', '.join(map(str, motors))}.")


@ck3m_app.command("arm")
def ck3m_arm(
    config: Path = _CK3M_CONFIG,
    rig_toml: Path = typer.Option(
        ..., "--rig", help="Rig TOML: each motor's axis, its PandA output and encoder"
    ),
    motor: list[int] | None = _CK3M_MOTORS,
    all_motors: bool = typer.Option(False, "--all", help="Arm every configured motor"),
    expected: Path = typer.Option(
        PASSTHROUGH_EXPECTED, "--expected", help="What the locked project sets"
    ),
    yes: bool = typer.Option(False, "--yes", help="Arm without asking"),
) -> None:
    """
    Close the loop of the motors --motor names (or --all) where they stand
    (#n j/), after every check: the locked project (ck3m verify), no amplifier
    fault, Kp 1, a small output on closing, and each motor's PandA output idle
    and encoder healthy. Nothing is sent if any check fails.
    """

    from janus_motus.ck3m_motors import arm_checked, check_motors
    from janus_motus.ck3m_verify import verify
    from janus_motus.panda import Panda
    from janus_motus.rig import RigSpec

    spec = Ck3mSpec.from_toml(config)
    if bool(motor) == all_motors:
        typer.echo("Name the motors to arm (--motor N, repeatable) or --all", err=True)
        raise typer.Exit(2)
    motors = check_motors(spec, None if all_motors else motor)
    rig = RigSpec.from_toml(rig_toml)
    if not yes and not typer.confirm(
        f"Close the loop of Motor {', '.join(map(str, motors))} on {spec.name}?",
        default=False,
    ):
        raise typer.Exit(1)

    async def _arm() -> tuple[list[MotorStatus], list[str]]:
        locked = await verify(spec, expected)
        async with Panda(rig.panda_address) as panda:
            async with Ck3mSession.for_spec(spec) as session:
                status, problems = await arm_checked(
                    session, spec, motors, panda, rig, locked.problems
                )
        return list(status), problems

    try:
        status, problems = asyncio.run(_arm())
    except Ck3mError as exc:
        typer.echo(f"CK3M: {exc}", err=True)
        raise typer.Exit(1) from exc
    _motor_lines(status)
    if problems:
        for p in problems:
            typer.echo(f"- {p}", err=True)
        typer.echo("Not armed: nothing was sent.", err=True)
        raise typer.Exit(1)
    typer.echo(f"Armed: Motor {', '.join(map(str, motors))}.")


@ck3m_app.command("read")
def ck3m_read(
    config: Path = _CK3M_CONFIG,
    names: list[str] | None = _CK3M_NAMES,
    group: str = _CK3M_GROUP,
) -> None:
    """
    Read elements once and print them.
    """

    spec = Ck3mSpec.from_toml(config)
    chosen = _ck3m_names(spec, names or [], group)
    try:
        values = asyncio.run(read_values(spec, chosen))
    except Ck3mError as exc:
        typer.echo(f"CK3M: {exc}", err=True)
        raise typer.Exit(1) from exc

    for line in _ck3m_lines(values):
        typer.echo(line)


@ck3m_app.command("watch")
def ck3m_watch(
    config: Path = _CK3M_CONFIG,
    names: list[str] | None = _CK3M_NAMES,
    group: str = _CK3M_GROUP,
    hz: float = typer.Option(0.0, "--hz", help="Poll rate; defaults to poll_hz"),
) -> None:
    """
    Poll elements and reprint them until Ctrl-C.
    """

    spec = Ck3mSpec.from_toml(config)
    chosen = _ck3m_names(spec, names or [], group)
    period = 1.0 / (hz or spec.poll_hz)

    async def _watch() -> None:
        async with Ck3mSession.for_spec(spec) as session:
            while True:
                lines = _ck3m_lines(await session.read(chosen))
                # Home the cursor and clear below, so the block updates in place.
                typer.echo("\x1b[H\x1b[J" + "\n".join(lines))
                await asyncio.sleep(period)

    try:
        asyncio.run(_watch())
    except Ck3mError as exc:
        typer.echo(f"CK3M: {exc}", err=True)
        raise typer.Exit(1) from exc
    except KeyboardInterrupt:
        pass


@ck3m_app.command("servo-rate")
def ck3m_servo_rate(
    config: Path = _CK3M_CONFIG,
    rate_hz: float = typer.Argument(..., help="Servo rate in Hz, e.g. 20000"),
    save: bool = typer.Option(
        False, "--save", help="Save to the CK3M's flash after; else a reset undoes it"
    ),
    dry_run: bool = typer.Option(
        False, "--dry-run", help="Show what would be sent; send nothing"
    ),
    yes: bool = typer.Option(False, "--yes", "-y", help="Do not ask to confirm"),
) -> None:
    """
    Set the CK3M's servo rate (which the amplifier pass-through runs at).

    Stops each running motor, sets the servo clock divider, the servo period
    and the real-time interrupt's divider, restarts the motors and checks the
    result. Refuses a rate the phase clock cannot be divided to, or a motor
    that would kick on restart.
    """

    spec = Ck3mSpec.from_toml(config)

    def confirm(state: ClockState, plan: RatePlan) -> bool:
        for line in describe(state, plan):
            typer.echo(line)
        return yes or typer.confirm("Send these to the CK3M?")

    try:
        result = asyncio.run(
            set_servo_rate(spec, rate_hz, save=save, dry_run=dry_run, confirm=confirm)
        )
    except (Ck3mError, ValueError) as exc:
        typer.echo(f"CK3M: {exc}", err=True)
        raise typer.Exit(1) from exc

    if dry_run or not result.plan.statements:
        for line in describe(result.before, result.plan):
            typer.echo(line)
        typer.echo("Dry run: nothing sent." if dry_run else "Nothing sent.")
        return
    if result.after is None:
        typer.echo("Not sent.")
        return

    after = result.after
    typer.echo(
        f"Sent {len(result.sent)} statements. Servo now {after.servo_hz:,.0f} Hz, "
        f"every {after.servo_delta_us:.1f} us; real-time interrupt "
        f"{after.rti_hz:,.0f} Hz."
    )
    for problem in result.problems:
        typer.echo(f"! {problem}", err=True)
    if result.problems:
        raise typer.Exit(1)
    if "save" not in result.sent:
        typer.echo("Not saved: a CK3M reset puts the old rate back.")


@ck3m_app.command("gui")
def ck3m_gui(
    config: Path = _CK3M_CONFIG,
    names: list[str] | None = _CK3M_NAMES,
    group: str = _CK3M_GROUP,
) -> None:
    """
    Live table and plots of CK3M elements. Needs the gui extra.
    """

    spec = Ck3mSpec.from_toml(config)
    chosen = _ck3m_names(spec, names or [], group) if (names or group) else []
    try:
        from janus_motus.gui.ck3m import launch as launch_ck3m
    except ImportError as exc:  # the gui extra is not installed
        typer.echo(
            f"The CK3M view needs the gui extra ({exc}). "
            "Install it with: uv sync --extra gui",
            err=True,
        )
        raise typer.Exit(1) from exc

    launch_ck3m(spec, chosen)


def main(args: Sequence[str] | None = None) -> None:
    try:
        app(args)
    except FileNotFoundError as exc:  # a mistyped config path, not a crash
        typer.echo(f"janus-motus: {exc}", err=True)
        raise SystemExit(1) from exc


if __name__ == "__main__":
    main()
