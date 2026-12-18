"""
The CLI reference page (docs/cli.md), generated from the commands' own help
text, so the reference cannot drift from the code: every command, its
arguments and options with their defaults. `python -m janus_motus.clidoc`
rewrites the page; tests/test_clidoc.py fails when the page is stale.
"""

from __future__ import annotations

import sys
from pathlib import Path

import click
from typer.main import get_command

PAGE = Path(__file__).resolve().parents[2] / "docs" / "cli.md"

HEADER = """\
# Command-line reference

Generated from the command-line interface by `uv run python -m
janus_motus.clidoc`; do not edit by hand. Each command is run as
`uv run janus-motus <command> ...`. The [guides](README.md) explain when and
why to use each one.

"""


def _commands(
    cmd: click.Command, path: list[str]
) -> list[tuple[list[str], click.Command]]:
    if isinstance(cmd, click.Group):
        out: list[tuple[list[str], click.Command]] = []
        if path:
            out.append((path, cmd))
        for name in sorted(cmd.commands):
            out += _commands(cmd.commands[name], [*path, name])
        return out
    return [(path, cmd)]


def _help(cmd: click.Command) -> str:
    text = (cmd.help or "").strip()
    # Typer joins wrapped docstring lines with newlines; keep paragraphs.
    paras = [" ".join(p.split()) for p in text.split("\n\n") if p.strip()]
    return "\n\n".join(paras)


def _default(p: click.Parameter) -> str:
    if p.default is None or p.default == ():
        return ""
    if isinstance(p, click.Argument):
        return str(p.default)
    if isinstance(p, click.Option) and p.is_flag and p.secondary_opts:
        return p.opts[0] if p.default else p.secondary_opts[0]
    if isinstance(p, click.Option) and p.is_flag:
        return "on" if p.default else "off"
    return str(p.default)


def _row(p: click.Parameter) -> tuple[str, str, str, str]:
    if isinstance(p, click.Argument):
        name = p.name.upper() if p.name else ""
        kind = "argument" + ("" if p.required else " (optional)")
        return (
            f"`{name}`",
            kind,
            _default(p),
            " ".join((getattr(p, "help", "") or "").split()),
        )
    assert isinstance(p, click.Option)
    names = " / ".join(f"`{o}`" for o in [*p.opts, *p.secondary_opts])
    kind = "flag" if p.is_flag else (p.type.name.lower() if p.type else "")
    if p.required:
        kind += ", required"
    return names, kind, _default(p), " ".join((p.help or "").split())


def render() -> str:
    from janus_motus.__main__ import app

    root = get_command(app)
    lines = [HEADER]
    entries = _commands(root, [])
    lines.append("## Commands\n")
    for path, cmd in entries:
        if isinstance(cmd, click.Group):
            continue
        name = " ".join(path)
        first = _help(cmd).split("\n\n")[0].split(". ")[0].rstrip(".")
        anchor = name.replace(" ", "-")
        lines.append(f"- [`{name}`](#{anchor}): {first}.")
    lines.append("")
    for path, cmd in entries:
        name = " ".join(path)
        anchor = name.replace(" ", "-")
        if isinstance(cmd, click.Group):
            lines += [f"## {name}", "", _help(cmd), ""]
            continue
        level = "###" if len(path) > 1 else "##"
        lines += [f'{level} {name}<a id="{anchor}"></a>', ""]
        usage = " ".join(
            [f"uv run janus-motus {name}"]
            + [
                (p.name or "").upper() if p.required else f"[{(p.name or '').upper()}]"
                for p in cmd.params
                if isinstance(p, click.Argument)
            ]
            + (
                ["[OPTIONS]"]
                if any(isinstance(p, click.Option) for p in cmd.params)
                else []
            )
        )
        lines += ["```", usage, "```", "", _help(cmd), ""]
        params = [p for p in cmd.params if p.name != "help"]
        if params:
            lines += ["| name | kind | default | description |", "|---|---|---|---|"]
            for row in (_row(p) for p in params):
                lines.append(
                    "| " + " | ".join(c.replace("|", "\\|") for c in row) + " |"
                )
            lines.append("")
    return "\n".join(lines).rstrip() + "\n"


def main() -> None:
    text = render()
    if "--check" in sys.argv:
        current = PAGE.read_text() if PAGE.exists() else ""
        sys.exit(
            0
            if current == text
            else f"{PAGE} is stale: run python -m janus_motus.clidoc"
        )
    PAGE.parent.mkdir(parents=True, exist_ok=True)
    PAGE.write_text(text)
    print(PAGE)


if __name__ == "__main__":
    main()
