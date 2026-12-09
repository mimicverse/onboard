# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Shared SHA-256, ELF header, and SHA256SUMS integrity primitives."""

from hashlib import file_digest, sha256
from pathlib import Path
import re
import struct


ELF64_LE_PREFIX = b"\x7fELF\x02\x01\x01"
ELF_MACHINE_X86_64 = 62


def sha256_bytes(data: bytes) -> str:
    return sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def hex_digest(value: object, size: int) -> bool:
    return isinstance(value, str) and re.fullmatch(rf"[0-9a-f]{{{size}}}", value) is not None


def is_linux_x86_64_elf(data: bytes) -> bool:
    return (
        data.startswith(ELF64_LE_PREFIX)
        and len(data) >= 64
        and struct.unpack_from("<H", data, 18)[0] == ELF_MACHINE_X86_64
    )


def require_elf64(header: bytes, machine: int, label: str) -> None:
    if (
        not header.startswith(ELF64_LE_PREFIX)
        or len(header) < 20
        or int.from_bytes(header[18:20], "little") != machine
    ):
        raise ValueError(f"Archive executable architecture differs: {label}")


def parse_sha256sums(text: str, *, strict: bool = False) -> dict[str, str]:
    sums: dict[str, str] = {}
    for line in text.splitlines():
        digest, _, name = line.partition("  ")
        if strict:
            if not hex_digest(digest, 64) or not name:
                raise ValueError("Invalid entry in native SHA256SUMS")
            if name in sums:
                raise ValueError(f"Duplicate entry in native SHA256SUMS: {name}")
            sums[name] = digest
        elif name:
            sums[name] = digest
    return sums


def read_sha256sums(path: Path, *, strict: bool = False) -> dict[str, str]:
    return parse_sha256sums(path.read_text(encoding="utf-8"), strict=strict)


def format_sha256sums(entries: dict[str, str]) -> str:
    return "".join(f"{digest}  {name}\n" for name, digest in entries.items())
