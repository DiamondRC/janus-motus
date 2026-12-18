"""
Is the CK3M running the project janus expects? Every element a project's
expected.toml lists, read (queries only) and compared.
"""

from __future__ import annotations

import tomllib
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from janus_motus.ck3m import Ck3mSpec, Ck3mValue, parse_number, read_values


@dataclass(frozen=True)
class Expectation:
    element: str
    value: float | str | None = None
    tolerance: float = 0.0
    not_value: float | str | None = None
    # Bits the hardware drives (status, not configuration): ignored.
    ignore_bits: int = 0

    def problem(self, got: Ck3mValue) -> str | None:
        """
        Why 'got' is not what is expected, or None if it is.
        """

        if got.error is not None:
            return f"{self.element}: could not read ({got.error})"
        text = got.text.strip()
        if self.ignore_bits:
            n = parse_number(text)
            if n is not None:
                text = f"${int(n) & ~self.ignore_bits:x}"
        if self.not_value is not None:
            if _same(text, self.not_value, 0.0):
                return f"{self.element} is {text}; it must not be"
            return None
        assert self.value is not None
        if not _same(text, self.value, self.tolerance):
            return f"{self.element} is {text}, expected {_show(self.value)}"
        return None


def _same(text: str, want: float | str, tolerance: float) -> bool:
    got_n = parse_number(text)
    want_n = parse_number(want) if isinstance(want, str) else float(want)
    if got_n is not None and want_n is not None:
        return abs(got_n - want_n) <= tolerance
    return text.lower() == str(want).lower()


def _bits(value: object) -> int:
    if isinstance(value, str):
        return int(parse_number(value) or 0)
    return int(value)  # pyright: ignore[reportArgumentType]


def _show(value: float | str) -> str:
    return value if isinstance(value, str) else f"{value:g}"


def load_expected(path: str | Path) -> list[Expectation]:
    raw: dict[str, Any] = tomllib.loads(Path(path).read_text())
    out: list[Expectation] = []
    for element, spec in raw["elements"].items():
        if isinstance(spec, dict):
            entry: dict[str, Any] = dict(spec)  # pyright: ignore[reportUnknownArgumentType]
            out.append(
                Expectation(
                    str(element),
                    entry.get("value"),
                    float(entry.get("tolerance", 0.0)),
                    entry.get("not"),
                    _bits(entry.get("ignore_bits", 0)),
                )
            )
        else:
            out.append(Expectation(str(element), spec))
    return out


@dataclass(frozen=True)
class VerifyResult:
    checked: int
    problems: tuple[str, ...]


def judge(expected: list[Expectation], values: list[Ck3mValue]) -> VerifyResult:
    by_name = {v.name: v for v in values}
    problems: list[str] = []
    for e in expected:
        got = by_name.get(e.element)
        if got is None:
            problems.append(f"{e.element}: no answer")
            continue
        why = e.problem(got)
        if why is not None:
            problems.append(why)
    return VerifyResult(len(expected), tuple(problems))


async def verify(spec: Ck3mSpec, expected_toml: str | Path) -> VerifyResult:
    expected = load_expected(expected_toml)
    values = await read_values(spec, [e.element for e in expected])
    return judge(expected, values)
