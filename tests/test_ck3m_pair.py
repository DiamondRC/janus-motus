"""
Pairing with the CK3M: the key made (never overwritten), the password-login
install command, the install script itself (run against a fake /root: janus
lines replaced, other keys kept, StrictModes permissions), and the project's
key file.
"""

from __future__ import annotations

import stat
import subprocess
from pathlib import Path

import pytest

from janus_motus.ck3m import Ck3mSpec
from janus_motus.ck3m_pair import (
    INSTALL_SCRIPT,
    install_command,
    make_key,
    public_key,
    write_project_key,
)


def _spec(tmp_path: Path) -> Ck3mSpec:
    return Ck3mSpec(name="c", host="ck3m.test", key=tmp_path / "keys" / "janus_ck3m")


def test_a_key_is_made_private_and_never_overwritten(tmp_path: Path):
    path = make_key(tmp_path / "keys" / "janus_ck3m")
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    line = public_key(path)
    assert line.startswith("ssh-rsa ") and line.endswith(" janus-motus")
    path.with_name("janus_ck3m.pub").unlink()  # derived from the key alone
    assert public_key(path).split()[1] == line.split()[1]
    with pytest.raises(FileExistsError):
        make_key(path)


def test_the_install_logs_in_with_a_password_never_in_batch_mode(tmp_path: Path):
    cmd = install_command(_spec(tmp_path))
    joined = " ".join(cmd)
    assert "BatchMode" not in joined and "PubkeyAuthentication=no" in joined
    assert "root@ck3m.test" in cmd and cmd[-1].startswith("sh -c ")


def test_the_install_script_replaces_janus_keys_and_keeps_others(tmp_path: Path):
    root = tmp_path / "root"
    (root / ".ssh").mkdir(parents=True)
    keys = root / ".ssh" / "authorized_keys"
    keys.write_text(
        "ssh-rsa AAAAold janus-motus-readonly\nssh-ed25519 AAAAother someone@host\n"
    )
    script = INSTALL_SCRIPT.replace("/root", str(root))
    subprocess.run(["sh", "-c", script], input="ssh-rsa AAAAnew janus-motus\n",
                   text=True, check=True)  # fmt: skip
    assert keys.read_text().splitlines() == [
        "ssh-ed25519 AAAAother someone@host",
        "ssh-rsa AAAAnew janus-motus",
    ]
    assert stat.S_IMODE(keys.stat().st_mode) == 0o600
    assert stat.S_IMODE((root / ".ssh").stat().st_mode) == 0o700
    assert stat.S_IMODE(root.stat().st_mode) == 0o755


def test_the_project_key_file_holds_the_new_key_only(tmp_path: Path):
    conf = tmp_path / "Project" / "Configuration"
    conf.mkdir(parents=True)
    (conf / "janus_authorized_keys").write_text(
        "ssh-rsa AAAAold janus-motus-readonly\n"
    )
    path = write_project_key(tmp_path, "ssh-rsa AAAAnew janus-motus")
    assert path.read_text() == "ssh-rsa AAAAnew janus-motus\n"
    with pytest.raises(FileNotFoundError):
        write_project_key(tmp_path / "nowhere", "x")
