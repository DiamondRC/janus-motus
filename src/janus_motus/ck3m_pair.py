"""
Pairing janus with the CK3M: making janus's ssh key and installing it.

janus reaches the CK3M with a key only (BatchMode, never a password). When
the key is lost (2026-12-10: a rebuilt devcontainer dropped ~/.ssh), 'ck3m
pair' puts it back:
  1. the key made at the path the CK3M config names, if it is not there
     (RSA: the CK3M's sshd is old; ssh-keygen, no passphrase);
  2. its public key installed on the CK3M over a password login: ssh asks
     for the password on the terminal itself, so janus never sees it. Any
     earlier janus key line (comment beginning 'janus-motus') is replaced,
     other keys kept; /root at 755 and the key files private, as sshd's
     StrictModes needs;
  3. key login checked;
  4. the locked project's janus_authorized_keys rewritten with the key, so
     its boot script (janus_boot.sh) restores it after every CK3M reboot,
     once the project is deployed again (ck3m deploy; the CK3M keeps /root
     in RAM, so until then a reboot loses the key).
"""

from __future__ import annotations

import shlex
import subprocess
from pathlib import Path

from janus_motus.ck3m import Ck3mSpec

COMMENT = "janus-motus"
KEY_BITS = 3072
PROJECT_KEYS = Path("Configuration") / "janus_authorized_keys"

# Run on the CK3M with the public key on stdin: every janus line replaced by
# it, everything else kept.
INSTALL_SCRIPT = (
    "umask 077; mkdir -p /root/.ssh; touch /root/.ssh/authorized_keys; "
    f"grep -v ' {COMMENT}' /root/.ssh/authorized_keys > /root/.ssh/janus_keys.new; "
    "cat >> /root/.ssh/janus_keys.new; "
    "mv /root/.ssh/janus_keys.new /root/.ssh/authorized_keys; "
    "chmod 700 /root/.ssh; chmod 600 /root/.ssh/authorized_keys; chmod 755 /root"
)


def key_path(spec: Ck3mSpec) -> Path:
    if spec.key is None:
        raise ValueError("The CK3M config names no key: set 'key' to pair")
    return Path(spec.key).expanduser()


def make_key(path: Path) -> Path:
    """
    A new RSA key pair at 'path' (and path.pub), no passphrase; refuses to
    overwrite one.
    """

    if path.exists():
        raise FileExistsError(f"{path} exists: pair with it, or move it aside")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.parent.chmod(0o700)
    subprocess.run(
        ["ssh-keygen", "-q", "-t", "rsa", "-b", str(KEY_BITS), "-N", "",
         "-C", COMMENT, "-f", str(path)],
        check=True,
    )  # fmt: skip
    return path


def public_key(path: Path) -> str:
    """The key's public line, from path.pub (or derived from the key)."""

    pub = path.with_name(path.name + ".pub")
    if pub.is_file():
        return pub.read_text().strip()
    out = subprocess.run(
        ["ssh-keygen", "-y", "-f", str(path)],
        check=True,
        capture_output=True,
        text=True,
    )
    return f"{out.stdout.strip()} {COMMENT}"


def install_command(spec: Ck3mSpec) -> list[str]:
    """
    ssh with a password login (the terminal prompts), running INSTALL_SCRIPT;
    the public key goes on its stdin.
    """

    return [
        "ssh",
        "-T",
        "-p",
        str(spec.port),
        "-o",
        "StrictHostKeyChecking=accept-new",
        "-o",
        "PubkeyAuthentication=no",
        "-o",
        "PreferredAuthentications=password,keyboard-interactive",
        "-o",
        f"ConnectTimeout={max(1, round(spec.timeout_s))}",
        f"{spec.user}@{spec.host}",
        f"sh -c {shlex.quote(INSTALL_SCRIPT)}",
    ]


def write_project_key(project: Path, line: str) -> Path:
    """
    The project's janus_authorized_keys: this key, only.
    """

    path = project / "Project" / PROJECT_KEYS
    if not path.parent.is_dir():
        raise FileNotFoundError(f"{path.parent} is not a CK3M project's Configuration")
    path.write_text(line.strip() + "\n")
    return path
