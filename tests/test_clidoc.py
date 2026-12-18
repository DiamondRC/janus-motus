"""docs/cli.md is generated from the CLI: it must match the code."""

from janus_motus.clidoc import PAGE, render


def test_cli_reference_is_current() -> None:
    assert PAGE.read_text() == render(), (
        "docs/cli.md is stale: run uv run python -m janus_motus.clidoc"
    )


def test_every_command_and_option_has_help() -> None:
    import click
    from typer.main import get_command

    from janus_motus.__main__ import app

    missing: list[str] = []

    def walk(cmd: click.Command, path: str) -> None:
        if not (cmd.help or "").strip():
            missing.append(path or "janus-motus")
        if isinstance(cmd, click.Group):
            for name, sub in cmd.commands.items():
                walk(sub, f"{path} {name}".strip())
            return
        for p in cmd.params:
            if p.name != "help" and not (getattr(p, "help", None) or "").strip():
                missing.append(f"{path} {p.name}")

    walk(get_command(app), "")
    assert not missing, f"undocumented: {missing}"
