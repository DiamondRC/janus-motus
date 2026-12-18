"""
Unpack and verify a janus export (janus_motus.export): standard library
only, so it runs on a machine without janus. janus copies this file into
every export as unpack.py:

    python unpack.py <export dir> <destination>

Every part's checksum is checked first, then every file is extracted (a
file split across parts is reassembled) and its size and sha256 checked
against the manifest. Any mismatch is listed, nothing is silently kept,
and the exit status is 1. A copy truncated on the way (a 7.8 GB file
arriving as 3.8 GB) cannot pass.
"""

from __future__ import annotations

import hashlib
import json
import sys
import tarfile
from pathlib import Path, PurePosixPath

MANIFEST = "manifest.json"
BLOCK = 1 << 20


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(BLOCK):
            h.update(chunk)
    return h.hexdigest()


def _safe(name: str) -> PurePosixPath:
    p = PurePosixPath(name)
    if p.is_absolute() or ".." in p.parts:
        raise ValueError(f"refusing an unsafe path in the archive: {name}")
    return p


def unpack(src: Path, dest: Path, echo=print) -> list[str]:  # type: ignore[no-untyped-def]
    """
    Verify and extract; returns the problems (empty: every file verified).
    """

    manifest = json.loads((src / MANIFEST).read_text())
    problems: list[str] = []
    for part in manifest["parts"]:
        path = src / part["name"]
        if not path.is_file():
            problems.append(f"missing part {part['name']}")
            continue
        size = path.stat().st_size
        if size != part["bytes"]:
            problems.append(f"{part['name']}: {size} bytes, expected {part['bytes']}")
            continue
        if _sha256(path) != part["sha256"]:
            problems.append(f"{part['name']}: checksum mismatch")
    if problems:
        return problems
    echo(f"All {len(manifest['parts'])} parts present and verified; extracting...")

    dest.mkdir(parents=True, exist_ok=True)
    for part in manifest["parts"]:
        with tarfile.open(src / part["name"]) as tar:
            for member in tar.getmembers():
                if not member.isfile():
                    continue
                target = dest / _safe(member.name)
                target.parent.mkdir(parents=True, exist_ok=True)
                source = tar.extractfile(member)
                assert source is not None
                with source, target.open("wb") as out:
                    while chunk := source.read(BLOCK):
                        out.write(chunk)

    for entry in manifest["files"]:
        target = dest / _safe(entry["path"])
        chunks = entry.get("chunks")
        if chunks:
            # Reassembled in order from its chunk files, which are removed.
            with target.open("wb") as out:
                for chunk in chunks:
                    piece = dest / _safe(chunk["member"])
                    with piece.open("rb") as f:
                        while block := f.read(BLOCK):
                            out.write(block)
                    piece.unlink()
        if not target.is_file():
            problems.append(f"{entry['path']}: missing after extraction")
            continue
        if target.stat().st_size != entry["bytes"]:
            got = target.stat().st_size
            problems.append(f"{entry['path']}: {got} bytes, expected {entry['bytes']}")
        elif _sha256(target) != entry["sha256"]:
            problems.append(f"{entry['path']}: checksum mismatch")
    return problems


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print("usage: python unpack.py <export dir> <destination>")
        return 2
    problems = unpack(Path(argv[1]), Path(argv[2]))
    if problems:
        print(f"FAILED: {len(problems)} problem(s):")
        for p in problems:
            print(f"  {p}")
        return 1
    print("Every file extracted and verified (size and sha256).")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
