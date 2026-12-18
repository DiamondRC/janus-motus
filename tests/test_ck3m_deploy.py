"""
ck3m deploy against a CK3M faked at the shell: every step's command, the
md5 checks, and that nothing reaches flash unless every check passes and the
user agrees.
"""

from __future__ import annotations

import asyncio
import hashlib
import io
import tarfile
from pathlib import Path

import pytest

from janus_motus import ck3m_deploy
from janus_motus.ck3m import Ck3mSpec, Ck3mValue
from janus_motus.ck3m_deploy import Deploy, DeployError, commands, log_problems
from janus_motus.ck3m_verify import VerifyResult
from rigs import CONFIGS

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "ck3m/passthrough/Project"


class FakeCk3m:
    def __init__(self, corrupt_upload: bool = False, log: str = ""):
        self.sent: list[str] = []
        self.ram: dict[str, bytes] = {}
        self.flash_written = False
        self.corrupt = corrupt_upload
        self.log = log or "Status: Successful load of preprocessed File: x\n"
        self.hardware = "[PMAC_HARDWARE]\nGate1AutoDetect=0x0\nGate3AutoDetect=0x3\n"

    async def run(self, command: str, stdin: bytes | None) -> tuple[int, bytes]:
        step = {v: k for k, v in commands().items()}[command]
        self.sent.append(step)
        if step == "backup":
            buf = io.BytesIO()
            with tarfile.open(fileobj=buf, mode="w") as tar:
                data = b"x" * 20000
                info = tarfile.TarInfo("usrflash/Project/old.pmh")
                info.size = len(data)
                tar.addfile(info, io.BytesIO(data))
            return 0, buf.getvalue()
        if step == "upload":
            assert stdin is not None
            with tarfile.open(fileobj=io.BytesIO(stdin)) as tar:
                for m in tar.getmembers():
                    f = tar.extractfile(m)
                    if f is not None:
                        self.ram[m.name] = f.read()
            if self.corrupt:
                self.ram[next(iter(self.ram))] = b"truncated"
            return 0, b""
        if step in ("upload_md5", "persist_md5"):
            lines = [f"{hashlib.md5(d).hexdigest()}  {n}" for n, d in self.ram.items()]
            return 0, "\n".join(lines).encode()
        if step in ("hardware", "persist_log"):
            return 0, self.hardware.encode()
        if step == "load":
            return 0, self.log.encode()
        if step == "persist":
            self.flash_written = True
        return 0, b""


@pytest.fixture
def spec() -> Ck3mSpec:
    return Ck3mSpec.from_toml(CONFIGS / "ck3m.toml")


@pytest.fixture
def live(monkeypatch: pytest.MonkeyPatch):
    state = {"closed": 0.0, "problems": ()}

    async def read_values(_spec: Ck3mSpec, names: list[str]) -> list[Ck3mValue]:
        return [Ck3mValue(n, f"{state['closed']:g}") for n in names]

    async def verify(_spec: Ck3mSpec, _expected: Path) -> VerifyResult:
        return VerifyResult(53, tuple(state["problems"]))  # type: ignore[arg-type]

    monkeypatch.setattr(ck3m_deploy, "read_values", read_values)
    monkeypatch.setattr(ck3m_deploy, "verify", verify)
    return state


def _deploy(spec: Ck3mSpec, fake: FakeCk3m, tmp_path: Path, agree: bool) -> Deploy:
    return Deploy(
        spec,
        PROJECT,
        ROOT / "ck3m/passthrough/expected.toml",
        tmp_path / "backups",
        fake.run,
        say=lambda _: None,
        confirm=lambda _: agree,
    )


def test_a_clean_deploy_runs_every_step_then_writes_flash(spec, live, tmp_path):
    fake = FakeCk3m()
    assert asyncio.run(_deploy(spec, fake, tmp_path, agree=True)())
    assert fake.sent == [
        "backup",
        "kill",
        "upload",
        "upload_md5",
        "hardware",
        "swap",
        "load",
        "persist",
        "persist_md5",
        "persist_log",
    ]
    assert fake.flash_written
    assert "./Bin/Debug/usralgo.ko" in fake.ram
    (backup,) = (tmp_path / "backups").iterdir()
    assert backup.suffix == ".tar"


def test_no_flash_write_without_agreement(spec, live, tmp_path):
    fake = FakeCk3m()
    assert not asyncio.run(_deploy(spec, fake, tmp_path, agree=False)())
    assert not fake.flash_written


@pytest.mark.parametrize(
    ("setup", "stops_after"),
    [
        (lambda f, s: s.update(closed=1.0), "kill"),
        (lambda f, s: setattr(f, "corrupt", True), "upload_md5"),
        (lambda f, s: setattr(f, "log", "Error: loading File: x\n"), "load"),
        (lambda f, s: setattr(f, "hardware", "[PMAC_PROJECT]\n"), "hardware"),
        (lambda f, s: s.update(problems=("Motor[1].Servo.Kp is 0",)), "load"),
    ],
)
def test_any_failed_check_stops_before_flash(spec, live, tmp_path, setup, stops_after):
    fake = FakeCk3m()
    setup(fake, live)
    with pytest.raises(DeployError):
        asyncio.run(_deploy(spec, fake, tmp_path, agree=True)())
    assert fake.sent[-1] == stops_after
    assert not fake.flash_written


def test_the_project_is_locked_by_its_includes():
    includes = PROJECT / "PMAC Script Language/Global Includes"
    servo = (includes / "Servo.pmh").read_text(encoding="latin-1")
    for m in (1, 2, 3):
        assert f"motor[{m}].Servo.Kp = 1.0" in servo
        assert f"Motor[{m}].Ctrl = UserAlgo.ServoCtrlAddr[{m}]" in servo
        assert f"Motor[{m}].PowerOnMode = 0" in servo
    assert "ServoClockDiv = 0" in (includes / "Clocks.pmh").read_text(
        encoding="latin-1"
    )
    ini = (PROJECT / "Configuration/pp_proj.ini").read_text(encoding="latin-1")
    assert all(f"ServoCtrlName{m}=user_p_ctrl" in ini for m in (1, 2, 3))
    # No startup file closes a loop: the motors stay off after a boot.
    for name in ("pp_startup.txt", "pp_inc_startup.txt"):
        text = (PROJECT / "Configuration" / name).read_text(encoding="latin-1")
        live_lines = [
            ln for ln in text.splitlines() if not ln.lstrip().startswith("//")
        ]
        assert not any("j/" in ln or "enable" in ln.lower() for ln in live_lines)


def test_log_problems():
    assert log_problems("Status: Successful load of preprocessed File: x") == []
    assert log_problems("Error: loading File: y\nSuccessful load")[0].startswith(
        "projpp"
    )
    assert log_problems("nothing") != []


def test_verify_ignores_status_bits():
    from janus_motus.ck3m_verify import Expectation

    e = Expectation("CK3WECS[1].Chan[1].SerialEncCmd", "$2110A0", ignore_bits=0x400)
    assert e.problem(Ck3mValue(e.element, "$2114a0")) is None
    assert e.problem(Ck3mValue(e.element, "$2110a0")) is None
    assert e.problem(Ck3mValue(e.element, "$2100a0")) is not None


def test_the_flashed_log_starts_with_the_hardware_record():
    persist = commands()["persist"]
    assert persist.index(ck3m_deploy.HARDWARE) < persist.index(
        "mv '/opt/ppmac/usrflash/Project.janus-new'"
    )
    # What the bad boot left: no record, or nothing detected.
    assert not ck3m_deploy.hardware_record("[PMAC_PROJECT]\nStart of Project Loading")
    assert not ck3m_deploy.hardware_record("[PMAC_HARDWARE]\nGate3AutoDetect=0x0\n")
    assert ck3m_deploy.hardware_record("[PMAC_HARDWARE]\nGate3AutoDetect=0x3\n")
