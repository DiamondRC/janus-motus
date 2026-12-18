import asyncio
import os
import sys
from pathlib import Path

import pytest
from typer.testing import CliRunner

from janus_motus.__main__ import app
from janus_motus.ck3m import (
    BANNER,
    Ck3mError,
    Ck3mSession,
    Ck3mSpec,
    check_query,
    parse_number,
    read_values,
)
from rigs import CONFIGS

EXAMPLE = CONFIGS / "ck3m.toml"

# Stands in for "ssh ... gpascii -2": answers queries from a table in the
# canonical spelling, refuses anything else as gpascii does, and logs every
# line it was sent.
FAKE_GPASCII = f"""
import sys
VALUES = {{
    "Motor[1].Servo.Kp": "1",
    "Motor[1].PosError": "-3.5",
    "Motor[1].pDac": "CK3WAX[0].Chan[0].Pwm[0].a",
    "CK3WECS[1].SerialEncCtrl": "$B00000B",
    "P100": "0",
}}
canonical = {{k.lower(): k for k in VALUES}}
log = open(sys.argv[1], "a")
print("{BANNER}", flush=True)
for n, line in enumerate(sys.stdin, 1):
    line = line.strip()
    log.write(line + "\\n")
    log.flush()
    name = canonical.get(line.lower())
    if name is None:
        print(f"stdin:{{n}}:1: error #20: ILLEGAL PARAMETER: {{line}}", flush=True)
    else:
        print("", flush=True)  # not every answer comes alone
        print(f"{{name}}={{VALUES[name]}}", flush=True)
print("// *** exit", flush=True)
"""


@pytest.fixture
def fake(tmp_path: Path) -> tuple[list[str], Path]:
    script = tmp_path / "gpascii.py"
    script.write_text(FAKE_GPASCII)
    log = tmp_path / "sent.log"
    return [sys.executable, str(script), str(log)], log


def use_command(command: list[str], monkeypatch: pytest.MonkeyPatch) -> None:
    def ssh_command(_spec: Ck3mSpec) -> list[str]:
        return command

    monkeypatch.setattr(Ck3mSpec, "ssh_command", ssh_command)


@pytest.mark.parametrize(
    "name",
    [
        "Motor[1].Servo.Kp",
        " Gate3[0].PhaseFreq ",
        "CK3WECS[1].Chan[0].SerialEncDataA",
        "Motor[1].pDac.a",
        "P100",
        "M1",
    ],
)
def test_elements_and_numbered_variables_are_queries(name: str):
    assert check_query(name) == name.strip()


@pytest.mark.parametrize(
    "name",
    [
        "Motor[1].Servo.Kp=0",
        "Motor[1].Servo.Kp = 0",
        "save",
        "reboot",
        "$$$",
        "#1j+",
        "#1k",
        "enable plc 1",
        "Motor[1].Servo.Kp;save",
        "Motor[1].Servo.Kp\nsave",
        "CfromScript(1)",
        "Kpff0(0)",
        "P100=1",
        "",
    ],
)
def test_anything_but_a_plain_query_is_refused(name: str):
    with pytest.raises(ValueError, match="queries only"):
        check_query(name)


def test_numbers_parse_as_decimal_or_hex_and_addresses_do_not():
    assert parse_number("1") == 1.0
    assert parse_number("-2.5e-3") == -2.5e-3
    assert parse_number("$B00000B") == float(0xB00000B)
    assert parse_number("CK3WAX[0].Chan[0].Pwm[0].a") is None


def test_a_session_reads_each_answer_in_order(fake: tuple[list[str], Path]):
    command, _ = fake

    async def go():
        async with Ck3mSession(command, timeout_s=5.0) as session:
            first = await session.read(
                ["motor[1].servo.kp", "Motor[1].PosError", "Motor[9].Nope"]
            )
            second = await session.read(["Motor[1].pDac", "CK3WECS[1].SerialEncCtrl"])
            return first, second

    first, second = asyncio.run(go())

    # gpascii's canonical spelling answers a lower-case query.
    assert first[0].text == "1" and first[0].number == 1.0
    # An element named ...Error is a value, not a refusal.
    assert first[1].error is None and first[1].number == -3.5
    assert first[2].error is not None and "ILLEGAL" in first[2].error
    assert first[2].number is None
    assert second[0].text == "CK3WAX[0].Chan[0].Pwm[0].a"
    assert second[0].number is None
    assert second[1].number == float(0xB00000B)


def test_nothing_is_sent_if_any_name_is_not_a_query(fake: tuple[list[str], Path]):
    command, log = fake

    async def go():
        async with Ck3mSession(command, timeout_s=5.0) as session:
            with pytest.raises(ValueError):
                await session.read(["Motor[1].Servo.Kp", "Motor[1].Servo.Kp=0"])
            return await session.read(["P100"])

    assert asyncio.run(go())[0].text == "0"
    assert log.read_text().split() == ["P100"]


def test_a_refused_login_says_why(tmp_path: Path):
    script = tmp_path / "ssh.py"
    script.write_text(
        "import sys\n"
        "print('root@localhost: Permission denied (publickey,password).')\n"
        "sys.exit(255)\n"
    )

    async def go():
        async with Ck3mSession([sys.executable, str(script)], timeout_s=5.0):
            pass

    with pytest.raises(Ck3mError, match="Permission denied"):
        asyncio.run(go())


def test_a_silent_ck3m_times_out(tmp_path: Path):
    script = tmp_path / "hang.py"
    script.write_text("import time\nprint('hello', flush=True)\ntime.sleep(30)\n")

    async def go():
        async with Ck3mSession([sys.executable, str(script)], timeout_s=0.5):
            pass

    with pytest.raises(Ck3mError, match="no answer.*hello"):
        asyncio.run(go())


def test_a_config_loads_and_asks_for_legacy_rsa():
    from janus_motus.ck3m import pubkey_option

    spec = Ck3mSpec.from_toml(EXAMPLE)
    cmd = spec.ssh_command()

    assert (spec.host, spec.port, spec.user) == ("ck3m.test", 22, "root")
    assert spec.key == Path("~/.ssh/janus_ck3m_test").expanduser()
    # The option's name follows the local ssh (renamed in OpenSSH 8.5).
    assert f"{pubkey_option()}=+ssh-rsa" in cmd
    assert "BatchMode=yes" in cmd
    assert cmd[-2:] == ["root@ck3m.test", "gpascii -2 2>&1"]
    assert "Motor[1].Servo.Kp" in spec.group("servo")


def test_a_relative_key_is_beside_the_config(tmp_path: Path):
    path = tmp_path / "ck3m.toml"
    path.write_text('name = "c"\nhost = "h"\nkey = "keys/id_rsa"\n')

    spec = Ck3mSpec.from_toml(path)

    assert spec.key == tmp_path / "keys" / "id_rsa"
    assert not spec.legacy_rsa
    assert "PubkeyAcceptedAlgorithms=+ssh-rsa" not in spec.ssh_command()


def test_a_watch_group_holding_a_command_is_refused(tmp_path: Path):
    path = tmp_path / "ck3m.toml"
    path.write_text('name = "c"\nhost = "h"\n[watch]\nbad = ["save"]\n')

    with pytest.raises(ValueError, match="queries only"):
        Ck3mSpec.from_toml(path)


def test_read_values_opens_reads_and_closes(
    fake: tuple[list[str], Path], monkeypatch: pytest.MonkeyPatch
):
    command, _ = fake
    use_command(command, monkeypatch)
    spec = Ck3mSpec(name="test", host="localhost")

    values = asyncio.run(read_values(spec, ["P100"]))

    assert [(v.name, v.text) for v in values] == [("P100", "0")]


def test_cli_read_prints_a_group_and_names(
    fake: tuple[list[str], Path], monkeypatch: pytest.MonkeyPatch, tmp_path: Path
):
    command, _ = fake
    use_command(command, monkeypatch)
    path = tmp_path / "ck3m.toml"
    path.write_text(
        'name = "c"\nhost = "h"\n[watch]\ng = ["Motor[1].Servo.Kp", "Motor[2].X"]\n'
    )

    result = CliRunner().invoke(app, ["ck3m", "read", str(path), "-g", "g", "P100"])

    assert result.exit_code == 0, result.output
    lines = result.output.splitlines()
    assert lines[0].split() == ["Motor[1].Servo.Kp", "1"]
    assert lines[1].startswith("Motor[2].X") and "! stdin" in lines[1]
    assert lines[2].split() == ["P100", "0"]


def test_cli_read_refuses_a_command_before_connecting(tmp_path: Path):
    path = tmp_path / "ck3m.toml"
    path.write_text('name = "c"\nhost = "h"\n')

    result = CliRunner().invoke(app, ["ck3m", "read", str(path), "Motor[1].Kp=0"])

    assert result.exit_code != 0
    assert "queries only" in result.output


def test_the_live_view_tabulates_and_plots_ticked_values(
    monkeypatch: pytest.MonkeyPatch,
):
    pytest.importorskip("PySide6")
    pytest.importorskip("pyqtgraph")
    monkeypatch.setenv(
        "QT_QPA_PLATFORM", os.environ.get("QT_QPA_PLATFORM", "offscreen")
    )
    from PySide6 import QtWidgets

    from janus_motus.ck3m import Ck3mValue
    from janus_motus.gui.ck3m import Ck3mWindow

    app_ = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    spec = Ck3mSpec.from_toml(EXAMPLE)
    window = Ck3mWindow(spec, [])

    window.group.setCurrentText("servo")
    assert window.names() == list(spec.group("servo"))
    window.set_ticked("Motor[1].Servo.Kp")
    for kp in ("1", "2"):
        window.show_values(
            [
                Ck3mValue("Motor[1].Servo.Kp", kp),
                Ck3mValue("Motor[1].Ctrl", "", error="error #20"),
            ],
            0.01,
        )

    assert window.value_text("Motor[1].Servo.Kp") == "2"
    assert window.value_text("Motor[1].Ctrl") == "! error #20"
    assert window.ticked() == ["Motor[1].Servo.Kp"]
    assert [y for _, y in window.history("Motor[1].Servo.Kp")] == [1.0, 2.0]
    assert len(window.plot.listDataItems()) == 1
    window.close()
    app_.processEvents()


def test_the_legacy_rsa_option_matches_the_local_ssh(monkeypatch: pytest.MonkeyPatch):
    from janus_motus import ck3m

    assert ck3m.ssh_version("OpenSSH_8.0p1, OpenSSL 1.1.1k  FIPS 25 Mar 2021") == (8, 0)
    assert ck3m.ssh_version("OpenSSH_9.6p1 Ubuntu-3ubuntu13.15") == (9, 6)
    assert ck3m.ssh_version("no ssh here") is None
    for banner, name in (
        ("OpenSSH_8.0p1", "PubkeyAcceptedKeyTypes"),
        ("OpenSSH_8.5p1", "PubkeyAcceptedAlgorithms"),
    ):
        ck3m.pubkey_option.cache_clear()

        class Done:
            stdout, stderr = "", banner

        monkeypatch.setattr(ck3m.subprocess, "run", lambda *a, **k: Done())
        spec = Ck3mSpec(name="c", host="h", legacy_rsa=True)
        assert f"{name}=+ssh-rsa" in spec.ssh_options()
    ck3m.pubkey_option.cache_clear()


def test_a_missing_key_file_is_named_before_ssh_runs(tmp_path):
    import asyncio

    from janus_motus.ck3m import Ck3mError, Ck3mSession

    missing = tmp_path / "janus_ck3m"
    session = Ck3mSession(["ssh", "-T", "-i", str(missing), "root@ck3m.test"])
    with pytest.raises(Ck3mError, match=r"does not exist on this machine"):
        asyncio.run(session.__aenter__())
