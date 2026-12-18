"""
Exporting runs for a machine that takes files at most 4 GB each (the
training machine's USB filesystem): numbered tar parts, each at most
part_bytes, with a manifest of every file's size and sha256 and every
part's, and unpack.py (export_unpack.py, standard library only) beside
them to verify and reassemble.

Files are kept whole within a part where they fit; a file larger than a
part is split into chunks (members "<path>.janus-chunkNNN") over
consecutive parts and reassembled on unpacking. Checksums are taken while
the data streams, so each file is read once. Symlinks (a run folder's
'latest') are skipped: the run they name is exported as itself.
"""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import tarfile
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any, BinaryIO

from janus_motus import export_unpack
from janus_motus.export_unpack import MANIFEST

PART_BYTES = 3_900_000_000  # under 4 GiB and 4 GB, with room for headers
TAR_BLOCK = 512
# The end-of-archive blocks, and tarfile pads the archive to a whole record.
TAR_END = 2 * TAR_BLOCK + tarfile.RECORDSIZE
BLOCK = 1 << 20


def _member_bytes(size: int) -> int:
    """A member's footprint in a tar: header plus its data padded to a block."""

    # PAX headers for long names add up to 3 blocks; count them always.
    return 4 * TAR_BLOCK + -(-size // TAR_BLOCK) * TAR_BLOCK


class _Hashing:
    """
    Reads (or writes) through, taking a sha256 and counting bytes; 'limit'
    caps what reads return (a chunk of a file), 'also' is a second hash fed
    the same bytes (the whole file's, across its chunks).
    """

    def __init__(self, f: BinaryIO, limit: int | None = None, also: Any = None):
        self.f = f
        self.h = hashlib.sha256()
        self.also = also
        self.n = 0
        self.limit = limit

    def read(self, size: int = -1) -> bytes:
        if self.limit is not None:
            left = self.limit - self.n
            size = left if size < 0 else min(size, left)
        data = self.f.read(size)
        self.h.update(data)
        if self.also is not None:
            self.also.update(data)
        self.n += len(data)
        return data

    def write(self, data: bytes) -> int:
        self.h.update(data)
        self.n += len(data)
        return self.f.write(data)

    def tell(self) -> int:
        return self.n


class _Parts:
    """Numbered tar parts, each at most part_bytes, hashed as written."""

    def __init__(self, dest: Path, stem: str, part_bytes: int):
        self.dest, self.stem, self.limit = dest, stem, part_bytes
        self.parts: list[dict[str, Any]] = []
        self.tar: tarfile.TarFile | None = None
        self.used = 0

    def _open(self) -> None:
        self.close()
        name = f"{self.stem}.part{len(self.parts) + 1:03d}.tar"
        self.raw = (self.dest / name).open("wb")
        self.hashing = _Hashing(self.raw)  # type: ignore[arg-type]
        self.tar = tarfile.open(
            fileobj=self.hashing, mode="w", format=tarfile.PAX_FORMAT
        )  # type: ignore[arg-type]
        self.parts.append({"name": name})
        self.used = TAR_END

    def room(self) -> int:
        return self.limit - self.used if self.tar is not None else 0

    @property
    def current(self) -> str:
        return self.parts[-1]["name"]

    def add(self, name: str, source: BinaryIO, size: int) -> str:
        """Add one member of 'size' bytes, opening a new part if it won't fit."""

        if self.tar is None or _member_bytes(size) > self.room():
            self._open()
        assert self.tar is not None
        info = tarfile.TarInfo(name)
        info.size = size
        info.mtime = int(time.time())
        self.tar.addfile(info, source)
        self.used += _member_bytes(size)
        return self.current

    def close(self) -> None:
        if self.tar is not None:
            self.tar.close()
            self.raw.close()
            self.parts[-1]["bytes"] = (self.dest / self.current).stat().st_size
            self.parts[-1]["sha256"] = self.hashing.h.hexdigest()
            self.tar = None


def files_of(sources: Sequence[Path]) -> list[Path]:
    out: list[Path] = []
    for s in sources:
        if s.is_symlink():
            continue  # e.g. 'latest': the run it names is exported as itself
        if s.is_dir():
            out += sorted(p for p in s.rglob("*") if p.is_file() and not p.is_symlink())
        elif s.is_file():
            out.append(s)
    return out


def export(
    sources: Sequence[Path],
    dest: Path,
    root: Path | None = None,
    part_bytes: int = PART_BYTES,
    echo: Callable[[str], None] = print,
) -> Path:
    """
    Pack 'sources' (run directories or files) into dest: parts, manifest.json,
    unpack.py and README.txt. Paths are kept relative to 'root' (default:
    the sources' common parent). Returns the manifest's path.
    """

    sources = [Path(s).resolve() for s in sources]
    if root is None:
        root = Path(os.path.commonpath([s.parent for s in sources]))
    root = Path(root).resolve()
    files = files_of(sources)
    if not files:
        raise ValueError("Nothing to export")
    dest.mkdir(parents=True, exist_ok=True)
    stem = f"janus-export-{time.strftime('%Y%m%d-%H%M%S')}"
    parts = _Parts(dest, stem, part_bytes)
    entries: list[dict[str, Any]] = []
    total = sum(f.stat().st_size for f in files)
    echo(f"Exporting {len(files)} files, {total / 1e9:.2f} GB, in parts of at most "
         f"{part_bytes / 1e9:.2f} GB, to {dest}")  # fmt: skip
    chunk_bytes = part_bytes - TAR_END - 8 * TAR_BLOCK
    for path in files:
        rel = path.relative_to(root).as_posix()
        size = path.stat().st_size
        with path.open("rb") as f:
            if _member_bytes(size) <= part_bytes - TAR_END:
                src = _Hashing(f)  # type: ignore[arg-type]
                part = parts.add(rel, src, size)  # type: ignore[arg-type]
                entries.append({"path": rel, "bytes": size, "sha256": src.h.hexdigest(),
                                "part": part})  # fmt: skip
                continue
            # Larger than a part: chunks over consecutive parts.
            whole = hashlib.sha256()
            chunks: list[dict[str, Any]] = []
            done = 0
            while done < size:
                # Fill what is left of the current part, else a whole new one.
                room = parts.room() - _member_bytes(0) - TAR_BLOCK
                n = min(room if room >= BLOCK else chunk_bytes, size - done)
                member = f"{rel}.janus-chunk{len(chunks) + 1:03d}"
                src = _Hashing(f, limit=n, also=whole)  # type: ignore[arg-type]
                part = parts.add(member, src, n)  # type: ignore[arg-type]
                chunks.append({"member": member, "part": part, "bytes": n,
                               "sha256": src.h.hexdigest()})  # fmt: skip
                done += n
            entries.append({"path": rel, "bytes": size, "sha256": whole.hexdigest(),
                            "chunks": chunks})  # fmt: skip
    parts.close()
    manifest = {
        "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "root": str(root),
        "part_bytes": part_bytes,
        "parts": parts.parts,
        "files": entries,
    }
    path = dest / MANIFEST
    path.write_text(json.dumps(manifest, indent=1))
    shutil.copyfile(export_unpack.__file__, dest / "unpack.py")
    (dest / "README.txt").write_text(
        "janus export: verify and extract on the receiving machine with\n"
        "    python unpack.py <this folder> <destination>\n"
        "It checks every part's and every file's sha256 and size, reassembles\n"
        "files split across parts, and exits 1 listing any problem.\n"
    )
    biggest = max(p["bytes"] for p in parts.parts)
    echo(f"{len(parts.parts)} part(s), the largest {biggest / 1e9:.2f} GB")
    echo(f"Manifest: {path}")
    echo("On the receiving machine: python unpack.py <this folder> <destination>")
    return path
