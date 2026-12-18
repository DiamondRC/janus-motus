"""
A read-only survey of the CK3M: what project it runs, how it boots, and
what would be needed to deploy and lock a project over SSH.

Every shell command here is fixed and only reads (ls, cat, find, md5sum,
mount, ps, ...); nothing is interpolated from outside. The gpascii reads are
queries checked by ck3m.check_query.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass

from janus_motus.ck3m import Ck3mError, Ck3mSpec, read_values

PROJECT = "/var/ftp/usrflash/Project"

SHELL_READS: tuple[tuple[str, str], ...] = (
    ("kernel", "uname -a"),
    ("flash and project", f"ls -la /var/ftp/usrflash {PROJECT}"),
    ("project files", f"find {PROJECT} -maxdepth 5 -type f | head -400"),
    (
        "servo module",
        f"ls -la {PROJECT}/Bin/Debug; md5sum {PROJECT}/Bin/Debug/*.ko",
    ),
    ("loaded modules", "lsmod"),
    ("project ini", f"cat {PROJECT}/Configuration/pp_proj.ini"),
    (
        "startup and disable scripts",
        f"for f in pp_startup.txt pp_inc_startup.txt pp_disable.txt "
        f'pp_inc_disable.txt; do echo "== $f"; '
        f"cat {PROJECT}/Configuration/$f; done",
    ),
    (
        "global includes (heads)",
        f"find {PROJECT} -name '*.pmh' | while read f; do echo \"== $f\"; "
        'cat "$f"; done',
    ),
    (
        "project load log",
        "find /var/ftp/usrflash -name 'pp_proj.log' | while read f; do "
        'echo "== $f"; tail -n 120 "$f"; done',
    ),
    ("mounts", "mount; df -h"),
    (
        "tools",
        "which projpp gpascii gcc cc make 2>&1; ls -la /opt/ppmac 2>&1 | head -100",
    ),
    (
        "ssh",
        "ls -la /root /root/.ssh 2>&1; grep -iE "
        "'AuthorizedKeysFile|StrictModes|PermitRootLogin' /etc/ssh/sshd_config",
    ),
    ("boot scripts", "ls -la /etc/init.d /etc/rc*.d 2>&1 | head -120"),
    ("processes", "ps w 2>&1 | head -120"),
    (
        "flash storage",
        "ls -la /var/ftp /opt/ppmac/usrflash /opt/ppmac/usrflash/Project 2>&1"
        " | head -60; ls -la /opt/user 2>&1",
    ),
    ("powerpmac boot script", "sed -n 1,400p /etc/init.d/powerpmac"),
    (
        "kernel headers",
        "ls -la /lib/modules/$(uname -r) 2>&1 | head -20; "
        "ls /usr/local/dtlibs 2>&1 | head",
    ),
    ("shell history", "tail -n 300 /root/.bash_history 2>&1"),
)

MOTOR_ELEMENTS = (
    "Ctrl",
    "ClosedLoop",
    "AmpEna",
    "Servo.Kp",
    "Servo.Kvfb",
    "Servo.Ki",
    "Servo.Kvff",
    "MaxDac",
    "DacBias",
    "pEnc",
    "pAbsPos",
    "PosSf",
    "EncType",
    "PowerOnMode",
    "FatalFeLimit",
)


def element_reads(spec: Ck3mSpec) -> list[str]:
    motors = spec.motors or (1, 2, 3)
    g = spec.clock_gate
    names = [
        f"Gate3[{g}].PhaseFreq",
        f"Gate3[{g}].ServoClockDiv",
        "Sys.ServoPeriod",
        "Sys.RtIntPeriod",
        "CK3WECS[1].SerialEncCtrl",
    ]
    for m in motors:
        names += [f"Motor[{m}].{e}" for e in MOTOR_ELEMENTS]
        names += [f"UserAlgo.ServoCtrlAddr[{m}]", f"EncTable[{m}].type"]
        names += [f"EncTable[{m}].pEnc", f"EncTable[{m}].ScaleFactor"]
    for chan in range(len(motors)):
        names += [
            f"CK3WECS[1].Chan[{chan}].SerialEncCmd",
            f"CK3WECS[1].Chan[{chan}].SerialEncEna",
        ]
    return names


@dataclass(frozen=True)
class SurveyPart:
    title: str
    command: str
    output: str
    returncode: int


async def run_shell(spec: Ck3mSpec, command: str) -> tuple[int, str]:
    proc = await asyncio.create_subprocess_exec(
        *spec.remote_command(command),
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.STDOUT,
    )
    try:
        out, _ = await asyncio.wait_for(proc.communicate(), timeout=60.0)
    except TimeoutError:
        proc.kill()
        return -1, "(timed out after 60 s)"
    return proc.returncode or 0, out.decode(errors="replace")


async def survey(spec: Ck3mSpec) -> list[SurveyPart]:
    parts: list[SurveyPart] = []
    for title, command in SHELL_READS:
        code, output = await run_shell(spec, command)
        parts.append(SurveyPart(title, command, output, code))
    try:
        values = await read_values(spec, element_reads(spec))
    except Ck3mError as exc:
        parts.append(SurveyPart("gpascii elements", "(queries)", str(exc), -1))
        return parts
    lines = [
        f"{v.name} = {v.text}" if v.error is None else f"{v.name}: {v.error}"
        for v in values
    ]
    parts.append(SurveyPart("gpascii elements", "(queries)", "\n".join(lines), 0))
    return parts


def survey_text(spec: Ck3mSpec, parts: list[SurveyPart]) -> str:
    out = [f"# CK3M survey: {spec.name} ({spec.user}@{spec.host}:{spec.port})", ""]
    for part in parts:
        status = "" if part.returncode == 0 else f" (exit {part.returncode})"
        out += [f"## {part.title}{status}", "", f"`{part.command}`", "", "```"]
        out += [part.output.rstrip(), "```", ""]
    return "\n".join(out) + "\n"
