"""
Markdown report writer

A section is a dict with a 'title' and any of:
- 'notes' (list of lines),
- 'table' (pre-rendered lines) or 'tables' (list of (label, lines))
- 'plots' (image paths shown relative to the report, so it renders in place).
"""

from __future__ import annotations

import os
from typing import Any


def _section_md(section: dict[str, Any]) -> list[str]:
    out: list[str] = [f"## {section['title']}", ""]
    tables: list[tuple[str, list[str]]] = []

    for note in section.get("notes", []):
        out.append(str(note))
    if section.get("notes"):
        out.append("")

    if "table" in section:
        tables.append(("", section["table"]))
    tables.extend(section.get("tables", []))

    for label, lines in tables:
        if label:
            out.append(f"**{label}**")
            out.append("")
        out.extend(["```", *lines, "```", ""])

    for plot in section.get("plots", []):
        name = os.path.basename(plot)
        out.append(f"![{name}]({name})")
    if section.get("plots"):
        out.append("")

    return out


def write_report(
    title: str,
    header_lines: list[str],
    sections: list[dict[str, Any]],
    out_dir: str,
    name: str = "report.md",
) -> str:
    """
    Write report.
    """

    os.makedirs(out_dir, exist_ok=True)
    lines: list[str] = [f"# {title}", ""]
    lines.extend(header_lines)
    if header_lines:
        lines.append("")

    for section in sections:
        lines.extend(_section_md(section))

    path = os.path.join(out_dir, name)

    with open(path, "w") as f:
        f.write("\n".join(lines))

    return path
