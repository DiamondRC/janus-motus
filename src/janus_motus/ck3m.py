"""
The CK3M (Omron Power PMAC) that passes each OUTENC to its amplifier: access
over SSH to its gpascii command interpreter.

Reads are queries only: every line sent by read is an element name, checked
by check_query before anything goes out. The one way to change the CK3M is
send, which takes only the statements check_statement allows (the servo
clock, killing or closing one motor, save): see ck3m_rate.
"""

from __future__ import annotations

import asyncio
import functools
import re
import subprocess
import tomllib
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

# gpascii prints this once it is ready for input.
BANNER = "STDIN Open for ASCII Input"

# A data-structure element: dotted segments, each optionally indexed, e.g.
# Motor[1].Servo.Kp, Gate3[0].PhaseFreq, CK3WECS[1].Chan[0].SerialEncDataA.
# At least one dot, so a bare word (save, reboot, ...) never matches.
_ELEMENT = re.compile(r"[A-Za-z_]\w*(\[\d+\])?(\.[A-Za-z_]\w*(\[\d+\])?)+")

# Numbered P, M, Q and L variables, e.g. P100. Arrays and user globals are
# left out: name(n) is also how a function, CfromScript included, is called.
_VARIABLE = re.compile(r"[PMQL]\d+")

# How gpascii reports a refused line, e.g.
# "stdin:1:1: error #20: ILLEGAL PARAMETER: ...". Matched only after the
# answer's name, as an element such as Motor[1].PosError says "error" too.
_GPASCII_ERROR = re.compile(r"error\s*#\d+", re.IGNORECASE)

# Everything send will put to the CK3M. Nothing else can be written.
_STATEMENTS = (
    re.compile(r"Gate3\[\d\]\.ServoClockDiv=\d+"),
    re.compile(r"Sys\.ServoPeriod=\d+(\.\d+)?"),
    re.compile(r"Sys\.RtIntPeriod=\d+"),
    re.compile(r"#\d+k"),  # kill one motor: amp off, loop open
    re.compile(r"#\d+j/"),  # close one motor's loop where it is
    re.compile(r"save"),
)

# Read after each statement: its answer marks that the statement is done.
_SENTINEL = "Sys.MaxMotors"

# 'save' writes the flash and can take a while.
SAVE_TIMEOUT_S = 60.0


class Ck3mError(RuntimeError):
    """
    The CK3M could not be reached, or did not answer as gpascii does.
    """


def check_query(name: str) -> str:
    """
    The name, stripped, if it is a plain element or variable to read.
    Anything else, an assignment or command included, raises ValueError.
    """

    text = name.strip()
    if _ELEMENT.fullmatch(text) or _VARIABLE.fullmatch(text):
        return text

    raise ValueError(
        f"{name!r} is not a CK3M element to read (e.g. Motor[1].Servo.Kp or "
        "P100); janus sends the CK3M queries only"
    )


def check_statement(line: str) -> str:
    """
    The line, stripped, if send may put it to the CK3M; otherwise ValueError.
    """

    text = line.strip()
    if any(p.fullmatch(text) for p in _STATEMENTS):
        return text

    raise ValueError(
        f"{line!r} is not a statement janus sends the CK3M (only the servo "
        "clock, #<n>k, #<n>j/ and save)"
    )


def parse_number(text: str) -> float | None:
    """
    A gpascii value as a number: decimal, or $-prefixed hex. None otherwise
    (an address such as CK3WAX[0].Chan[0].Pwm[0].a, or text).
    """

    t = text.strip()
    try:
        if t.startswith("$"):
            return float(int(t[1:], 16))
        return float(t)
    except ValueError:
        return None


@dataclass(frozen=True)
class Ck3mValue:
    """
    One query's answer. 'error' is gpascii's message when it refused it.
    """

    name: str
    text: str
    error: str | None = None

    @property
    def number(self) -> float | None:
        return None if self.error else parse_number(self.text)


def ssh_version(banner: str) -> tuple[int, int] | None:
    """
    (major, minor) from 'ssh -V' output, e.g. "OpenSSH_8.0p1, OpenSSL ...".
    """

    m = re.search(r"OpenSSH_(\d+)\.(\d+)", banner)
    return (int(m[1]), int(m[2])) if m else None


@functools.cache
def pubkey_option() -> str:
    """
    The local ssh's name for the accepted public-key algorithms: OpenSSH 8.5
    renamed PubkeyAcceptedKeyTypes to PubkeyAcceptedAlgorithms, and each
    version refuses the other's name (the build host runs an older one than
    the devcontainer).
    """

    try:
        out = subprocess.run(
            ["ssh", "-V"], capture_output=True, text=True, timeout=5, check=False
        )
        version = ssh_version(out.stderr + out.stdout)
    except (OSError, subprocess.SubprocessError):
        version = None
    if version is not None and version < (8, 5):
        return "PubkeyAcceptedKeyTypes"
    return "PubkeyAcceptedAlgorithms"


@dataclass(frozen=True)
class Ck3mSpec:
    """
    How to reach the CK3M, and the named groups of values to watch.
    """

    name: str
    host: str
    port: int = 22
    user: str = "root"
    key: Path | None = None
    # OpenSSH 6.0 on the CK3M only verifies SHA-1 ssh-rsa signatures, which
    # OpenSSH 8.8+ clients no longer offer by default.
    legacy_rsa: bool = False
    gpascii: str = "gpascii"
    timeout_s: float = 5.0
    poll_hz: float = 5.0
    watch: dict[str, tuple[str, ...]] = field(
        default_factory=dict[str, tuple[str, ...]]
    )
    # For ck3m servo-rate: the motors killed and re-closed around a clock
    # change, the Gate3 that is the clock master, the fastest the real-time
    # interrupt (PLCs, motion) may run, and the largest output a motor may
    # give the instant its loop is re-closed (Servo.Kp * ActPos, DAC counts).
    motors: tuple[int, ...] = ()
    clock_gate: int = 0
    rti_max_hz: float = 10_000.0
    max_reclose_output: float = 100.0
    # The motor passing each rig axis's command to its amplifier, for the
    # checks before an open-loop run (its loop closed, Servo.Kp = 1).
    axis_motors: dict[str, int] = field(default_factory=dict[str, int])

    def __post_init__(self) -> None:
        for names in self.watch.values():
            for name in names:
                check_query(name)
        if self.poll_hz <= 0 or self.timeout_s <= 0:
            raise ValueError("poll_hz and timeout_s must be positive")

    def group(self, name: str) -> tuple[str, ...]:
        if name not in self.watch:
            known = ", ".join(self.watch) or "none"
            raise ValueError(f"no watch group {name!r} (have: {known})")

        return self.watch[name]

    def ssh_command(self) -> list[str]:
        """
        ssh running gpascii on the CK3M: key only, never a password prompt.
        A first contact records the host key; a changed one is refused.
        """

        return self.remote_command(f"{self.gpascii} -2 2>&1")

    def ssh_options(self) -> list[str]:
        """
        The ssh options every connection uses (key, legacy RSA, timeouts),
        without the host.
        """

        cmd = [
            "-T",
            "-p",
            str(self.port),
            "-o",
            "BatchMode=yes",
            "-o",
            "StrictHostKeyChecking=accept-new",
            "-o",
            f"ConnectTimeout={max(1, round(self.timeout_s))}",
            "-o",
            "ServerAliveInterval=5",
        ]
        if self.key is not None:
            cmd += ["-i", str(self.key), "-o", "IdentitiesOnly=yes"]
        if self.legacy_rsa:
            cmd += ["-o", f"{pubkey_option()}=+ssh-rsa"]

        return cmd

    def remote_command(self, command: str) -> list[str]:
        """
        ssh running one shell command on the CK3M, with ssh_options.
        """

        return ["ssh", *self.ssh_options(), f"{self.user}@{self.host}", command]

    @classmethod
    def from_toml(cls, path: str | Path) -> Ck3mSpec:
        path = Path(path)
        raw = tomllib.loads(path.read_text())
        key = raw.get("key")
        watch: dict[str, list[object]] = dict(raw.get("watch", {}))

        return cls(
            name=str(raw["name"]),
            host=str(raw["host"]),
            port=int(raw.get("port", 22)),
            user=str(raw.get("user", "root")),
            # ~ expands; a relative path is relative to this file.
            key=None if key is None else path.parent / Path(str(key)).expanduser(),
            legacy_rsa=bool(raw.get("legacy_rsa", False)),
            gpascii=str(raw.get("gpascii", "gpascii")),
            timeout_s=float(raw.get("timeout_s", 5.0)),
            poll_hz=float(raw.get("poll_hz", 5.0)),
            watch={str(g): tuple(str(n) for n in names) for g, names in watch.items()},
            motors=tuple(int(m) for m in raw.get("motors", ())),
            clock_gate=int(raw.get("clock_gate", 0)),
            rti_max_hz=float(raw.get("rti_max_hz", 10_000.0)),
            max_reclose_output=float(raw.get("max_reclose_output", 100.0)),
            axis_motors={
                str(a): int(m) for a, m in dict(raw.get("axis_motors", {})).items()
            },
        )


def _same_name(answered: str, asked: str) -> bool:
    # gpascii echoes the canonical spelling, which may differ in case.
    return answered.replace(" ", "").lower() == asked.replace(" ", "").lower()


class Ck3mSession:
    """
    One gpascii session, kept open so each read costs a round trip rather
    than an SSH handshake. Use as an async context manager.
    """

    def __init__(self, command: Sequence[str], timeout_s: float = 5.0):
        self._command = list(command)
        self._timeout = timeout_s
        self._proc: asyncio.subprocess.Process | None = None
        self._lock = asyncio.Lock()

    @classmethod
    def for_spec(cls, spec: Ck3mSpec) -> Ck3mSession:
        return cls(spec.ssh_command(), spec.timeout_s)

    async def __aenter__(self) -> Ck3mSession:
        # ssh only warns about a missing identity file, then fails as
        # "Permission denied": say what is actually wrong (2026-12-10: a
        # rebuilt devcontainer had lost ~/.ssh).
        if "-i" in self._command:
            key = Path(self._command[self._command.index("-i") + 1])
            if not key.is_file():
                raise Ck3mError(
                    f"the CK3M key {key} does not exist on this machine (a "
                    "rebuilt container loses ~/.ssh): restore it, or make a new "
                    "one and install its public key on the CK3M"
                )
        self._proc = await asyncio.create_subprocess_exec(
            *self._command,
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        seen: list[str] = []
        try:
            while True:
                line = await self._line(seen)
                if BANNER in line:
                    return self
                seen.append(line)
        except BaseException:
            await self.__aexit__()
            raise

    async def __aexit__(self, *_exc: object) -> None:
        proc, self._proc = self._proc, None
        if proc is None:
            return
        if proc.stdin is not None:
            proc.stdin.close()
        try:
            await asyncio.wait_for(proc.wait(), self._timeout)
        except TimeoutError:
            proc.kill()
            await proc.wait()

    async def _line(self, seen: list[str], timeout_s: float = 0.0) -> str:
        assert self._proc is not None and self._proc.stdout is not None
        timeout = timeout_s or self._timeout
        try:
            raw = await asyncio.wait_for(self._proc.stdout.readline(), timeout)
        except TimeoutError:
            raise Ck3mError(
                f"no answer from the CK3M within {timeout:g} s"
                + (f"; it said: {' | '.join(seen)}" if seen else "")
            ) from None
        if not raw:
            said = " | ".join(s for s in seen if s) or "nothing"
            raise Ck3mError(f"the CK3M session ended; it said: {said}")

        return raw.decode(errors="replace").strip()

    async def read(self, names: Sequence[str]) -> list[Ck3mValue]:
        """
        Query each name, in order. A name gpascii refuses comes back with
        its error rather than raising; one that is not a plain element
        raises ValueError before anything is sent.
        """

        queries = [check_query(n) for n in names]
        if self._proc is None or self._proc.stdin is None:
            raise Ck3mError("the CK3M session is not open")

        async with self._lock:
            self._proc.stdin.write("".join(q + "\n" for q in queries).encode())
            await self._proc.stdin.drain()

            values: list[Ck3mValue] = []
            for query in queries:
                seen: list[str] = []
                while True:
                    line = await self._line(seen)
                    answered, sep, text = line.partition("=")
                    if sep and _same_name(answered, query):
                        values.append(Ck3mValue(query, text.strip()))
                        break
                    if _GPASCII_ERROR.search(line):
                        values.append(Ck3mValue(query, "", error=line))
                        break
                    seen.append(line)  # blank lines, notices: not this answer

            return values

    async def send(self, statements: Sequence[str]) -> None:
        """
        Put each statement to the CK3M, one at a time, each followed by a
        read whose answer says it has been taken. Stops at the first one
        gpascii refuses, raising Ck3mError naming it; those after it are not
        sent. Every statement is checked before the first goes out.
        """

        lines = [check_statement(s) for s in statements]
        if self._proc is None or self._proc.stdin is None:
            raise Ck3mError("the CK3M session is not open")

        async with self._lock:
            for line in lines:
                timeout = SAVE_TIMEOUT_S if line == "save" else 0.0
                self._proc.stdin.write(f"{line}\n{_SENTINEL}\n".encode())
                await self._proc.stdin.drain()
                seen: list[str] = []
                refused = ""
                while True:
                    answer = await self._line(seen, timeout)
                    name, sep, _ = answer.partition("=")
                    if sep and _same_name(name, _SENTINEL):
                        break
                    if _GPASCII_ERROR.search(answer):
                        refused = answer
                    seen.append(answer)
                if refused:
                    raise Ck3mError(f"the CK3M refused {line!r}: {refused}")


async def read_values(spec: Ck3mSpec, names: Sequence[str]) -> list[Ck3mValue]:
    """
    Open a session, read the names once, and close it.
    """

    async with Ck3mSession.for_spec(spec) as session:
        return await session.read(names)
