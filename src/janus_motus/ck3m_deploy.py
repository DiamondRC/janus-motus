"""
Deploy a Power PMAC project from janus to the CK3M over SSH, and lock it.

How the CK3M keeps a project (survey 2026-12-07): it runs from
/var/ftp/usrflash (RAM), copied at boot from /opt/ppmac/usrflash (flash,
mounted read-only). projpp loads /var/ftp/usrflash/Project: pp_save.cfg, then
every file pp_proj.ini lists, so the project's own includes decide the state
after every boot. 'save' would also rewrite pp_save.cfg from whatever is live
(leftovers of the previous project included), so janus copies the project to
flash itself, as 'save' does, instead.

The steps, each stopping the deploy if it fails:

1. back up the flash copy (/opt/ppmac/usrflash) to the local backup dir;
2. kill the motors, and check every loop is open;
3. upload the project to /var/ftp/usrflash/Project.janus-new, and check
   every file's md5 there;
4. swap it in (RAM only);
5. load it (projpp), and check pp_proj.log reports no error;
6. check every element expected.toml lists;
7. (after a confirmation) keep the pre-janus flash copy (usrflash.janus-prev,
   made once), copy the project to flash with the hardware record (below),
   and check its md5s and the record there.

The hardware record: at boot the firmware compares the hardware it detects
with the [PMAC_HARDWARE] section of the project's Log/pp_proj.log, the last
boot's log. If the section is missing it reads "no hardware", takes it for a
hardware change, loads the factory defaults ($$$***) and deletes the RAM
copy's pp_save.cfg (2026-12-07: a power cycle after a deploy whose log came
only from projpp, which writes no such section). So deploy takes the section
from the running project's log before the swap and writes it at the head of
the flashed log.

Until step 7 nothing on flash changes: a reboot brings the old project back.
"""

from __future__ import annotations

import asyncio
import hashlib
import io
import tarfile
import time
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from pathlib import Path

from janus_motus.ck3m import Ck3mSpec, read_values
from janus_motus.ck3m_verify import verify

RAM = "/var/ftp/usrflash"
FLASH = "/opt/ppmac/usrflash"
NEW = "Project.janus-new"
# The project from before janus's first deploy, kept on flash (never replaced).
PREV = "/opt/ppmac/usrflash.janus-prev"
LOG = "Project/Log/pp_proj.log"
# The running project's hardware record, kept across the swap (RAM, /tmp).
HARDWARE = "/tmp/janus_pmac_hardware.txt"

# (exit code, output) of one command on the CK3M; stdin is sent to it.
Runner = Callable[[str, bytes | None], Awaitable[tuple[int, bytes]]]


def ssh_runner(spec: Ck3mSpec, timeout_s: float = 300.0) -> Runner:
    async def run(command: str, stdin: bytes | None) -> tuple[int, bytes]:
        proc = await asyncio.create_subprocess_exec(
            *spec.remote_command(command),
            stdin=asyncio.subprocess.PIPE if stdin is not None else None,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        try:
            out, _ = await asyncio.wait_for(proc.communicate(stdin), timeout_s)
        except TimeoutError:
            proc.kill()
            return -1, f"(timed out after {timeout_s:.0f} s)".encode()
        return proc.returncode or 0, out

    return run


def manifest(project: Path) -> dict[str, str]:
    """
    Every file of a project (relative path -> md5).
    """

    return {
        f"./{p.relative_to(project).as_posix()}": hashlib.md5(
            p.read_bytes()
        ).hexdigest()
        for p in sorted(project.rglob("*"))
        if p.is_file()
    }


def project_tar(project: Path) -> bytes:
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w", format=tarfile.USTAR_FORMAT) as tar:
        for p in sorted(project.rglob("*")):
            info = tar.gettarinfo(str(p), f"./{p.relative_to(project).as_posix()}")
            info.uid = info.gid = 0
            info.uname = info.gname = "root"
            if p.is_file():
                with p.open("rb") as f:
                    tar.addfile(info, f)
            else:
                tar.addfile(info)
    return buf.getvalue()


def md5_problems(want: dict[str, str], listing: str, where: str) -> list[str]:
    """
    Files of 'want' missing or different in an md5sum listing.
    """

    got: dict[str, str] = {}
    for line in listing.splitlines():
        digest, _, name = line.partition("  ")
        if name:
            got[name.strip()] = digest.strip()
    bad = [n for n, d in want.items() if got.get(n) != d]
    if not bad:
        return []
    return [f"{len(bad)} of {len(want)} files differ in {where}, e.g. {bad[0]}"]


def log_problems(log: str) -> list[str]:
    errors = [line for line in log.splitlines() if "error" in line.lower()]
    if errors:
        return [f"projpp: {e.strip()}" for e in errors[:10]]
    if "Successful load" not in log:
        return ["projpp: pp_proj.log does not report a successful load"]
    return []


def record_lines(text: str) -> list[str]:
    return [ln.strip() for ln in text.splitlines() if "AutoDetect=" in ln]


def hardware_record(text: str) -> bool:
    """
    Whether a pp_proj.log head carries the hardware record the next boot
    compares against (a [PMAC_HARDWARE] section with a gate detected).
    """

    lines = record_lines(text)
    return "[PMAC_HARDWARE]" in text and any(not ln.endswith("=0x0") for ln in lines)


def _md5_listing(root: str) -> str:
    return f"cd '{root}' && find . -type f -exec md5sum {{}} +"


def commands() -> dict[str, str]:
    """
    Every shell command deploy sends the CK3M, by step.
    """

    return {
        "backup": "tar -C /opt/ppmac -cf - usrflash",
        "kill": "printf '#1k\\n#2k\\n#3k\\n' | gpascii -2 2>&1 >/dev/null; true",
        "upload": (
            f"rm -rf '{RAM}/{NEW}' && mkdir -p '{RAM}/{NEW}' && "
            f"tar -C '{RAM}/{NEW}' -xf -"
        ),
        "upload_md5": _md5_listing(f"{RAM}/{NEW}"),
        "hardware": (
            f"sed -n '/^\\[PMAC_HARDWARE\\]/,/^\\[PMAC_CONFIG\\]/p' '{RAM}/{LOG}' "
            f"| grep -v '^\\[PMAC_CONFIG\\]' > {HARDWARE}; cat {HARDWARE}"
        ),
        "swap": (
            f"cd '{RAM}' && rm -rf Project && mv '{NEW}' Project && "
            "mkdir -p Project/Log Project/Temp && chmod -R 777 Project"
        ),
        "load": f"projpp -l 2>&1 | tail -n 40; cat '{RAM}/Project/Log/pp_proj.log'",
        "persist": (
            "mount -o remount,rw /opt && "
            f"{{ [ -d '{PREV}' ] || cp -a '{FLASH}' '{PREV}'; }} && "
            f"rm -rf '{FLASH}/{NEW}' && cp -a '{RAM}/Project' '{FLASH}/{NEW}' && "
            f"cat {HARDWARE} '{RAM}/{LOG}' > '{FLASH}/{NEW}/Log/pp_proj.log' && "
            f"rm -rf '{FLASH}/Project' && mv '{FLASH}/{NEW}' '{FLASH}/Project' && "
            "sync; rc=$?; mount -o remount,ro /opt; exit $rc"
        ),
        "persist_md5": _md5_listing(f"{FLASH}/Project"),
        "persist_log": f"head -n 12 '{FLASH}/{LOG}'",
    }


@dataclass
class Deploy:
    spec: Ck3mSpec
    project: Path
    expected: Path
    backup_dir: Path
    run: Runner
    say: Callable[[str], None] = print
    confirm: Callable[[str], bool] = lambda _: False

    async def _shell(self, step: str, stdin: bytes | None = None) -> str:
        code, out = await self.run(commands()[step], stdin)
        text = out.decode(errors="replace")
        if code != 0:
            tail = "\n".join(text.splitlines()[-10:])
            raise DeployError(f"{step}: exit {code}\n{tail}")
        return text

    async def backup(self) -> Path:
        code, out = await self.run(commands()["backup"], None)
        if code != 0 or len(out) < 10240:
            raise DeployError(f"backup: exit {code}, {len(out)} bytes")
        self.backup_dir.mkdir(parents=True, exist_ok=True)
        path = self.backup_dir / f"usrflash-{time.strftime('%Y%m%d-%H%M%S')}.tar"
        path.write_bytes(out)
        with tarfile.open(path) as tar:  # the whole archive reads back
            n = len(tar.getmembers())
        self.say(f"1. Flash project backed up: {path} ({n} entries)")
        return path

    async def kill(self) -> None:
        await self._shell("kill")
        motors = [1, 2, 3]
        values = await read_values(
            self.spec, [f"Motor[{m}].ClosedLoop" for m in motors]
        )
        closed = [v.name for v in values if v.number != 0]
        if closed:
            raise DeployError(f"kill: still closed: {', '.join(closed)}")
        self.say("2. Motors 1-3 killed, every loop open.")

    async def upload(self, want: dict[str, str]) -> None:
        await self._shell("upload", project_tar(self.project))
        bad = md5_problems(want, await self._shell("upload_md5"), f"{RAM}/{NEW}")
        if bad:
            raise DeployError("; ".join(bad))
        self.say(f"3. Uploaded {len(want)} files to {RAM}/{NEW}, md5s match.")

    async def swap_and_load(self) -> None:
        record = await self._shell("hardware")
        if not hardware_record(record):
            raise DeployError(
                f"the running project's {LOG} has no [PMAC_HARDWARE] record to "
                "carry over; without one the next boot loads the factory "
                "defaults. Nothing has changed: reboot onto a project that "
                "loads, then deploy."
            )
        self.say(f"   Hardware record kept: {', '.join(record_lines(record))}")
        await self._shell("swap")
        self.say(f"4. {RAM}/Project replaced (RAM only; flash unchanged).")
        bad = log_problems(await self._shell("load"))
        if bad:
            raise DeployError("\n".join(bad))
        self.say("5. projpp loaded the project, no errors in pp_proj.log.")

    async def check(self) -> None:
        result = await verify(self.spec, self.expected)
        if result.problems:
            raise DeployError(
                "the loaded project is not what expected.toml says:\n- "
                + "\n- ".join(result.problems)
                + "\nNothing is on flash yet: a reboot brings the old project back."
            )
        self.say(f"6. All {result.checked} elements as {self.expected.name} expects.")

    async def persist(self, want: dict[str, str]) -> bool:
        if not self.confirm(
            f"Copy the project to flash ({FLASH}/Project; the project from "
            f"before janus stays in {PREV})?"
        ):
            self.say("7. Not copied to flash: the next boot loads the old project.")
            return False
        await self._shell("persist")
        bad = md5_problems(want, await self._shell("persist_md5"), f"{FLASH}/Project")
        if not hardware_record(await self._shell("persist_log")):
            bad.append(f"{FLASH}/{LOG} has no [PMAC_HARDWARE] record")
        if bad:
            raise DeployError("; ".join(bad))
        self.say(
            f"7. On flash, md5s and hardware record checked. Pre-janus copy: {PREV}."
        )
        return True

    async def __call__(self) -> bool:
        want = manifest(self.project)
        await self.backup()
        await self.kill()
        await self.upload(want)
        await self.swap_and_load()
        await self.check()
        return await self.persist(want)


class DeployError(RuntimeError):
    pass


def restore_command(backup: str = PREV) -> str:
    """
    The shell command that puts the previous flash copy back (then reboot).
    """

    return (
        f"mount -o remount,rw /opt && rm -rf {FLASH} && cp -a {backup} {FLASH} "
        "&& sync; mount -o remount,ro /opt"
    )
