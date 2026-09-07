"""
Fixed-width text tables for logs and reports.
"""

from __future__ import annotations

from collections.abc import Sequence


def render_table(
    row_labels: Sequence[str],
    col_labels: Sequence[str],
    rows: Sequence[Sequence[float]],
    corner_label: str = "axis",
    unit: str | None = None,
    value_fmt: str = "{:.3g}",
    min_col_width: int = 10,
) -> list[str]:
    """
    Render a labelled numeric table as aligned monospace lines.

    'rows[i][j]' is the value for row i, column j.
    """

    if len(rows) != len(row_labels):
        raise ValueError("One row per row label required!")

    corner = f"{corner_label} ({unit})" if unit else corner_label
    label_w = max(len(corner), *(len(str(r)) for r in row_labels))
    cells = [[value_fmt.format(v) for v in row] for row in rows]
    col_w = [
        max(min_col_width, len(str(col_labels[j])), *(len(c[j]) for c in cells))
        for j in range(len(col_labels))
    ]

    def line(label: str, values: Sequence[str]) -> str:
        parts = [label.ljust(label_w)]
        parts += [values[j].rjust(col_w[j]) for j in range(len(values))]

        return " | ".join(parts)

    header = line(corner, [str(c) for c in col_labels])
    rule = "-+-".join(["-" * label_w] + ["-" * w for w in col_w])

    return [
        header,
        rule,
        *(line(str(row_labels[i]), cells[i]) for i in range(len(rows))),
    ]
