"""
Command-line interface.
Call with: python -m janus_motus.
"""

from __future__ import annotations

import asyncio
from collections.abc import Sequence
from pathlib import Path

import typer

from janus_motus import __version__
from janus_motus.config import ExperimentConfig
from janus_motus.experiment import run_recon
from janus_motus.gui.main import launch
from janus_motus.preview import write_preview

__all__ = ["main"]

app = typer.Typer(add_completion=False, help="PandA excitation and system-ID.")


def _version(value: bool) -> None:
    if value:
        typer.echo(__version__)
        raise typer.Exit()


@app.callback()
def root(
    version: bool = typer.Option(
        False, "--version", callback=_version, is_eager=True
    ),
) -> None:
    """
    Open-loop excitation and frequency-response tooling for the PandA.
    """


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
) -> None:
    """
    Drive each axis open-loop, capture, and estimate the DAC->position FRF.
    """

    config_obj = ExperimentConfig.from_json(config)
    written = asyncio.run(run_recon(config_obj, dry_run=dry_run))

    for path in written:
        typer.echo(str(path))


@app.command()
def gui(
    config: Path = typer.Argument(..., help="Experiment config JSON"),
) -> None:
    launch(str(config))


def main(args: Sequence[str] | None = None) -> None:
    app(args)


if __name__ == "__main__":
    main()
