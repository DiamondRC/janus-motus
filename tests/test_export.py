import json
import subprocess
import sys
from pathlib import Path

import pytest

from janus_motus.export import export
from janus_motus.export_unpack import unpack

PART = 40_000  # bytes: small parts, so the test files are chunked


def _tree(root: Path) -> dict[str, bytes]:
    files = {
        "runs/a/capture.h5": bytes(range(256)) * 300,  # 76,800 bytes: split
        "runs/a/result.json": b'{"ok": true}',
        "runs/b/sub/small.npz": b"x" * 700,
        "runs/b/big.h5": b"\x01\x02\x03" * 40000,  # 120,000 bytes: chunks
    }
    for rel, data in files.items():
        p = root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)
    (root / "runs/latest").symlink_to(root / "runs/a")
    return files


def test_round_trip_with_parts_and_chunks(tmp_path: Path) -> None:
    files = _tree(tmp_path / "src")
    out = tmp_path / "usb"
    manifest_path = export(
        [tmp_path / "src/runs"], out, part_bytes=PART, echo=lambda _: None
    )
    manifest = json.loads(manifest_path.read_text())
    # Every part is within the limit; the large files were chunked.
    assert all(p["bytes"] <= PART for p in manifest["parts"])
    assert all((out / p["name"]).stat().st_size <= PART for p in manifest["parts"])
    big = {e["path"]: e for e in manifest["files"]}
    assert len(big["runs/b/big.h5"]["chunks"]) >= 4
    assert "chunks" not in big["runs/a/result.json"]
    # The symlink was skipped, its target exported once.
    assert "runs/latest/capture.h5" not in big
    assert (out / "unpack.py").is_file()

    dest = tmp_path / "dest"
    assert unpack(out, dest, echo=lambda _: None) == []
    for rel, data in files.items():
        assert (dest / rel).read_bytes() == data
    assert not list(dest.rglob("*.janus-chunk*"))


def test_truncated_part_fails(tmp_path: Path) -> None:
    _tree(tmp_path / "src")
    out = tmp_path / "usb"
    manifest = json.loads(
        export(
            [tmp_path / "src/runs"], out, part_bytes=PART, echo=lambda _: None
        ).read_text()
    )
    victim = out / manifest["parts"][1]["name"]
    victim.write_bytes(victim.read_bytes()[:-1000])
    problems = unpack(out, tmp_path / "dest", echo=lambda _: None)
    assert problems and "expected" in problems[0]
    assert not (tmp_path / "dest").exists()  # nothing extracted


def test_corrupt_part_fails(tmp_path: Path) -> None:
    _tree(tmp_path / "src")
    out = tmp_path / "usb"
    manifest = json.loads(
        export(
            [tmp_path / "src/runs"], out, part_bytes=PART, echo=lambda _: None
        ).read_text()
    )
    victim = out / manifest["parts"][0]["name"]
    data = bytearray(victim.read_bytes())
    data[700] ^= 0xFF
    victim.write_bytes(bytes(data))
    assert any(
        "checksum" in p for p in unpack(out, tmp_path / "d", echo=lambda _: None)
    )


def test_standalone_unpack_script(tmp_path: Path) -> None:
    """unpack.py runs alone (python -I: no janus on the path)."""

    files = _tree(tmp_path / "src")
    out = tmp_path / "usb"
    export([tmp_path / "src/runs"], out, part_bytes=PART, echo=lambda _: None)
    dest = tmp_path / "dest"
    r = subprocess.run(
        [sys.executable, "-I", str(out / "unpack.py"), str(out), str(dest)],
        capture_output=True, text=True, check=False,
    )  # fmt: skip
    assert r.returncode == 0, r.stdout + r.stderr
    assert (dest / "runs/b/big.h5").read_bytes() == files["runs/b/big.h5"]


def test_nothing_to_export(tmp_path: Path) -> None:
    (tmp_path / "empty").mkdir()
    with pytest.raises(ValueError):
        export([tmp_path / "empty"], tmp_path / "out", echo=lambda _: None)


def test_chunks_fill_the_current_part(tmp_path: Path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    """A split file's first chunk uses the room left in the open part."""

    import janus_motus.export as ex

    monkeypatch.setattr(ex, "BLOCK", 1024)
    files = _tree(tmp_path / "src")
    out = tmp_path / "usb"
    manifest = json.loads(
        export(
            [tmp_path / "src/runs"], out, part_bytes=PART, echo=lambda _: None
        ).read_text()
    )
    entries = {e["path"]: e for e in manifest["files"]}
    first = entries["runs/a/capture.h5"]["chunks"][0]
    # capture.h5 sorts first: its first chunk shares part 1 with nothing yet,
    # and big.h5's first chunk lands in the part the small files left open.
    big_first = entries["runs/b/big.h5"]["chunks"][0]
    assert big_first["part"] == entries["runs/a/result.json"]["part"]
    assert first["bytes"] > 0
    assert all(p["bytes"] <= PART for p in manifest["parts"])
    assert unpack(out, tmp_path / "dest", echo=lambda _: None) == []
    for rel, data in files.items():
        assert (tmp_path / "dest" / rel).read_bytes() == data
