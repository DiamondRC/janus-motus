"""
Rigs for tests, and a simulated board that plays commands through them.

Tests take their expectations from a rig (its stops, gains, limits) rather
than from constants, and drive a SimBoard: a fake PandA that offers exactly
the fields of the rig's image, plays whatever PGEN tables are routed to each
axis's command output through the rig's plant, and records encoders, PGEN
outputs and link bits as a capture would.
"""

from __future__ import annotations

import dataclasses
import json
from collections.abc import Awaitable, Callable
from pathlib import Path
from typing import Any

import h5py
import numpy as np

from fakes import BIT_WORDS
from janus_motus.rig import RigSpec
from janus_motus.rig.plant import LinearPlant, Mode, Plant

ROOT = Path(__file__).resolve().parents[1]
# Frozen fixtures (tests/data/README.md): never the live examples/.
DATA = ROOT / "tests" / "data"
CONFIGS = DATA / "configs"
BOARDS = DATA / "boards"
EXAMPLE_RIG = DATA / "rigs" / "deltabot.toml"
# The rig on FPGA 0.1.1, Brett's PID as PID1: for tests about that image.
RIG_0_1_1 = DATA / "rigs" / "deltabot-0.1.1.toml"

Array = np.ndarray[Any, np.dtype[np.float64]]


def deltabot(path: Path = EXAMPLE_RIG, **changes: Any) -> RigSpec:
    """
    The frozen deltabot rig (its image, stops, gains and limits), or the one
    at 'path'.
    """

    rig = RigSpec.from_toml(path)
    return dataclasses.replace(rig, **changes) if changes else rig


def spring_plant(
    rig: RigSpec,
    *,
    coupling: dict[tuple[str, str], float] | None = None,
    mode_hz: float = 0.0,
    zeta: float = 0.1,
    stops: bool = True,
    round_corners: bool = False,
    noise_um: float = 0.0,
    seed: int = 0,
) -> LinearPlant:
    """
    The rig's stage as a linear plant: each axis's um_per_count on the
    diagonal, extra (moved, driving) terms from 'coupling', an optional mode,
    and the rig's measured stops.
    """

    names = rig.axis_names
    gain = [[0.0] * len(names) for _ in names]
    for i, axis in enumerate(rig.axes):
        if axis.um_per_count is None:
            raise ValueError(f"{axis.name} has no um_per_count")
        gain[i][i] = axis.um_per_count
    for (moved, driving), value in (coupling or {}).items():
        gain[names.index(moved)][names.index(driving)] = value
    return LinearPlant(
        names,
        tuple(tuple(row) for row in gain),
        {a: Mode(mode_hz, zeta) for a in names} if mode_hz else {},
        {a.name: a.stops_um for a in rig.axes if stops and a.stops_um is not None},
        round_corners=round_corners,
        noise_um=noise_um,
        seed=seed,
    )


class SimBoard:
    """
    A fake PandA running the rig's image, the stage on it the 'plant'.

    Fields the image lacks are refused as the server would. A capture plays
    each axis's routed PGEN table (stepped by the drive clock, repeated as
    set) through the plant, and writes encoder counts, every PGEN output
    captured, the timestamps and the link bits. 'drop_link' makes an axis's
    encoder drop from a given capture on, halfway through it.
    """

    def __init__(self, rig: RigSpec, plant: Plant | None = None) -> None:
        self.rig = rig
        self.plant = plant if plant is not None else rig.model()
        self.fields: dict[str, str] = {}
        self.tables: dict[str, list[str]] = {}
        self.calls: list[tuple[str, ...]] = []
        self.captures = 0
        self.max_command = 0.0
        self.dropped: dict[str, int] = {}
        self.after_capture: Callable[[int], None] | None = None
        self.routed: list[str] = []

    def drop_link(self, axis: str, from_capture: int) -> None:
        self.dropped[axis] = from_capture

    def _check(self, field: str) -> None:
        board = self.rig.board
        if board is not None and field not in ("ZERO", "ONE") and not board.has(field):
            raise ValueError(f"{field} -> ERR No such field")

    async def put(self, field: str, value: str | list[str]) -> None:
        self._check(field)
        rendered = value if isinstance(value, str) else f"table[{len(value)}]"
        self.calls.append(("put", field, rendered))
        if isinstance(value, list):
            self.tables[field.split(".")[0]] = value
        else:
            self.fields[field] = value

    async def get(self, field: str) -> str:
        self._check(field)
        self.calls.append(("get", field))
        if field in self.fields:
            return self.fields[field]
        if field.endswith(".HEALTH"):
            return "OK"
        info = self.rig.board.info(field) if self.rig.board else None
        if info is not None and info.type in ("pos_mux", "bit_mux"):
            return "ZERO"
        if info is None and field.endswith(".VAL") and self.rig.board is None:
            return "ZERO"
        return "0"

    async def get_list(self, field: str) -> list[str]:
        self.calls.append(("get_list", field))
        for word in range(4):
            if field == f"PCAP.BITS{word}.BITS":
                return list(BIT_WORDS.get(word, [""] * 32))
        raise ValueError(f"{field}? -> ERR No such field")

    async def query(self, line: str) -> list[str]:
        board = self.rig.board
        assert board is not None
        if line == "*BLOCKS?":
            return [f"{b.name} {b.count}" for b in board.blocks.values()]
        block = line.removesuffix(".*?")
        return [
            f"{f.name} {i} {f.type}" + (f" {f.subtype}" if f.subtype else "")
            for i, f in enumerate(board.blocks[block].fields.values())
        ]

    async def disarm(self) -> None:
        self.calls.append(("disarm",))

    def _played(self, pgen: str, step: int) -> Array:
        table = np.array(self.tables.get(pgen, ["0"]), np.float64)
        repeats = int(self.fields.get(f"{pgen}.REPEATS", "1") or 1)
        return np.repeat(np.tile(table, max(repeats, 1)), step)

    async def capture(
        self, file_path: str, start: Callable[[], Awaitable[None]]
    ) -> list[str]:
        self.calls.append(("arm",))
        await start()
        # What was routed as the capture started: a stop part way through
        # (the output switched back to ZERO) still finds what was driven.
        rig = self.rig
        self.routed = [
            str(a.dac)
            for a in rig.axes
            if self.fields.get(str(a.dac), "ZERO").split(".")[0].startswith("PGEN")
        ]
        step = max(1, round(rig.sample_rate_hz / rig.drive_rate_hz))
        played: dict[str, Array] = {}
        commands: dict[str, Array] = {}
        for axis in rig.axes:
            source = self.fields.get(str(axis.dac), "ZERO")
            if source == "ZERO" or not source.split(".")[0].startswith("PGEN"):
                continue
            pgen = source.split(".")[0]
            played.setdefault(pgen, self._played(pgen, step))
            commands[axis.name] = played[pgen]
        lead = rig.pgen_block
        played.setdefault(lead, self._played(lead, step))
        n = max(len(v) for v in played.values())
        commands = {a: np.pad(c, (0, n - len(c))) for a, c in commands.items()}
        if commands:
            self.max_command = max(
                self.max_command, max(float(np.abs(c).max()) for c in commands.values())
            )
            um = self.plant.predict_um(commands, rig.sample_rate_hz)
        else:
            um = {}
        pm = rig.pm_per_count
        conn = np.full(n, 0, np.int64)
        names = BIT_WORDS[0]
        for axis in rig.axes:
            block = axis.encoder.split(".", 1)[0]
            bit = names.index(f"{block}.CONN") if f"{block}.CONN" in names else -1
            if bit < 0:
                continue
            up = np.ones(n, np.int64)
            dropped = self.dropped.get(axis.name)
            if dropped is not None and self.captures + 1 >= dropped:
                up[n // 2 :] = 0
            conn |= up << bit
        with h5py.File(file_path, "w") as f:
            for pgen, values in played.items():
                if pgen == lead or self.fields.get(f"{pgen}.OUT.CAPTURE") == "Value":
                    f[f"{pgen}.OUT.Value"] = np.pad(values, (0, n - len(values)))
            for axis in rig.axes:
                y = um.get(axis.name, np.zeros(n))
                counts = np.asarray(y) * 1e6 / pm
                dropped = self.dropped.get(axis.name)
                if dropped is not None and self.captures + 1 >= dropped:
                    counts[n // 2 :] = counts[n // 2 - 1]
                f[f"{axis.encoder}.Value"] = counts
            f["PCAP.TS_START.Value"] = np.arange(n) / rig.sample_rate_hz
            f["PCAP.BITS0.Value"] = conn
            f.attrs["pcap_bits0_names"] = json.dumps(names)
        self.captures += 1
        if self.after_capture is not None:
            self.after_capture(self.captures)

        return [file_path]
