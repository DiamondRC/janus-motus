"""
The board: which blocks and fields a PandA image has.

An image's build writes it all down in autogen/config_d: 'config' lists every
block (with how many instances) and its fields with their types and scales,
'registers' the block base addresses. janus keeps a copy per image under
boards/<image>/ (`janus-motus board import`) and loads it as a Board, so a rig
can be checked against the image before anything is driven, and a simulated
board can offer exactly the fields the real one does. Board.fixed_point reads a
field's format from its scale; the PID gain formats used for quantising
(rig.core.PID_FIELD_FORMATS) are still a table kept in step with the image.
"""

from __future__ import annotations

import math
import re
from collections.abc import Awaitable, Callable
from dataclasses import dataclass, field
from pathlib import Path

# Registers on the board are 32 bits wide.
REGISTER_BITS = 32

_BLOCK = re.compile(r"^([A-Z][A-Z0-9_]*?)(?:\[(\d+)\])?\s*$")
_FIELD = re.compile(r"^    ([A-Z][A-Z0-9_]*)\s+(.+?)\s*$")
_BASE = re.compile(r"^([A-Z][A-Z0-9_]*)\s+(\d+)\s*$")
_INSTANCE = re.compile(r"^([A-Z][A-Z0-9_]*?)(\d*)\.(.+)$")


@dataclass(frozen=True)
class FieldInfo:
    """
    One field: its type ('param', 'pos_mux', ...), subtype ('scalar', 'int',
    ...) and, for a scalar, its scale (one register LSB).
    """

    name: str
    type: str
    subtype: str = ""
    scale: float | None = None

    def fixed_point(self) -> tuple[int, int] | None:
        """
        (integer bits including sign, fractional bits) of a scalar whose
        scale is a power of two; None otherwise.
        """

        if self.scale is None or self.scale <= 0.0:
            return None
        frac = -math.log2(self.scale)
        if abs(frac - round(frac)) > 1e-9:
            return None
        return REGISTER_BITS - round(frac), round(frac)


@dataclass(frozen=True)
class BlockInfo:
    name: str
    count: int
    fields: dict[str, FieldInfo]
    base: int | None = None


@dataclass(frozen=True)
class Board:
    """
    An image's blocks, from its config_d.
    """

    name: str
    blocks: dict[str, BlockInfo] = field(default_factory=dict[str, BlockInfo])

    @classmethod
    def from_config_d(cls, directory: str | Path, name: str = "") -> Board:
        directory = Path(directory)
        config = directory / "config"
        if not config.is_file():
            raise FileNotFoundError(f"No config_d 'config' file in {directory}")
        blocks = _parse_config(config.read_text())
        registers = directory / "registers"
        if registers.is_file():
            bases = _parse_bases(registers.read_text())
            blocks = {
                n: BlockInfo(b.name, b.count, b.fields, bases.get(n))
                for n, b in blocks.items()
            }
        return cls(name or directory.name, blocks)

    def split(self, field_name: str) -> tuple[str, int, str]:
        """
        'PID1.KP_I' -> ('PID', 1, 'KP_I'); 'PID.KP_I' -> ('PID', 1, 'KP_I').
        """

        m = _INSTANCE.match(field_name)
        if m is None:
            raise ValueError(f"{field_name!r} is not BLOCK[n].FIELD")
        block, number, rest = m.groups()
        if block not in self.blocks and block + number in self.blocks:
            block, number = block + number, ""
        return block, int(number or 1), rest

    def info(self, field_name: str) -> FieldInfo | None:
        """
        The field's description, or None if this image has no such field.
        Sub-fields (PGEN1.OUT.CAPTURE, a mux's .DELAY) resolve to their
        field.
        """

        try:
            block, number, rest = self.split(field_name)
        except ValueError:
            return None
        blk = self.blocks.get(block)
        if blk is None or not 1 <= number <= blk.count:
            return None
        return blk.fields.get(rest.split(".", 1)[0])

    def has(self, field_name: str) -> bool:
        return self.info(field_name) is not None

    def resolve(self, field_name: str) -> str:
        """
        The spelling the server reports for a field: a block with a single
        instance drops its number ('PID1.REAL_OUTPUT' -> 'PID.REAL_OUTPUT').
        """

        block, number, rest = self.split(field_name)
        blk = self.blocks.get(block)
        if blk is None:
            raise KeyError(f"The {self.name} image has no block {block}")
        return f"{block}.{rest}" if blk.count == 1 else f"{block}{number}.{rest}"

    def fixed_point(self, field_name: str) -> tuple[int, int] | None:
        info = self.info(field_name)
        return info.fixed_point() if info is not None else None

    def missing(self, field_names: list[str]) -> list[str]:
        """
        Every field named that this image does not have (constants such as
        ZERO and ONE are not fields).
        """

        constants = {"ZERO", "ONE"}
        return [
            f
            for f in dict.fromkeys(field_names)
            if f not in constants and not self.has(f)
        ]


def _parse_config(text: str) -> dict[str, BlockInfo]:
    blocks: dict[str, BlockInfo] = {}
    current: str | None = None
    count = 1
    fields: dict[str, FieldInfo] = {}

    def close() -> None:
        if current is not None:
            blocks[current] = BlockInfo(current, count, dict(fields))

    for line in text.splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        if not line.startswith(" "):
            m = _BLOCK.match(line)
            if m is None:
                continue
            close()
            current, count, fields = m.group(1), int(m.group(2) or 1), {}
            continue
        m = _FIELD.match(line)
        if m is None or current is None:
            continue  # a table sub-field or an enum label
        name, spec = m.groups()
        words = spec.split()
        kind = words[0]
        subtype = words[1] if len(words) > 1 and not _number(words[1]) else ""
        scale = None
        if subtype == "scalar" and len(words) > 2 and _number(words[2]):
            scale = float(words[2])
        fields[name] = FieldInfo(name, kind, subtype, scale)
    close()
    return blocks


def _parse_bases(text: str) -> dict[str, int]:
    bases: dict[str, int] = {}
    for line in text.splitlines():
        m = _BASE.match(line)
        if m is not None:
            bases[m.group(1)] = int(m.group(2))
    return bases


def _number(word: str) -> bool:
    try:
        float(word)
    except ValueError:
        return False
    return True


Query = Callable[[str], Awaitable[list[str]]]


async def live_differences(board: Board, query: Query) -> list[str]:
    """
    How the board on the wire differs from 'board': blocks or instance
    counts, and fields or field types, either side has that the other does
    not. Read-only ('*BLOCKS?', '<BLOCK>.*?').
    """

    live: dict[str, int] = {}
    for line in await query("*BLOCKS?"):
        words = line.split()
        if len(words) == 2 and words[1].isdigit():
            live[words[0]] = int(words[1])
    problems: list[str] = []
    for name in sorted(set(board.blocks) | set(live)):
        want = board.blocks.get(name)
        if want is None:
            problems.append(
                f"the board has block {name} x{live[name]}, {board.name} does not"
            )
            continue
        if name not in live:
            problems.append(f"{board.name} has block {name}, the board does not")
            continue
        if live[name] != want.count:
            problems.append(
                f"{name}: the board has {live[name]}, {board.name} {want.count}"
            )
        fields: dict[str, str] = {}
        for line in await query(f"{name}.*?"):
            words = line.split()
            if len(words) >= 3:
                fields[words[0]] = words[2]
        for f in sorted(set(want.fields) | set(fields)):
            if f not in fields:
                problems.append(f"{name}.{f} is in {board.name}, not on the board")
            elif f not in want.fields:
                problems.append(f"{name}.{f} is on the board, not in {board.name}")
            elif fields[f] != want.fields[f].type:
                problems.append(
                    f"{name}.{f}: the board says {fields[f]}, "
                    f"{board.name} {want.fields[f].type}"
                )
    return problems
