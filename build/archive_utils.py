# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Shared archive checksum and Cargo crate extraction helpers."""

from io import BytesIO
import json
import os
from pathlib import Path
import tarfile
import tomllib

from build.integrity import sha256_bytes, sha256_file


def release_sdk_dir() -> Path:
    location = os.environ.get("ONBOARD_SDK_DIR")
    if not location or not Path(location).is_absolute():
        raise ValueError("Set ONBOARD_SDK_DIR to the absolute path of the release SDK directory")
    return Path(location)


def extract_crate(source, destination, name, version, checksum, *, source_commit=None):
    data = source.read_bytes()
    if sha256_bytes(data) != checksum:
        raise ValueError(f"SHA-256 differs for {source}")

    stem = f"{name}-{version}"
    with tarfile.open(fileobj=BytesIO(data), mode="r:gz") as archive:
        members = archive.getmembers()
        if any(
            not (item.isdir() or item.isfile())
            or Path(item.name).parts[:1] != (stem,)
            or ".." in Path(item.name).parts
            for item in members
        ):
            raise ValueError(f"Unexpected archive member in {source}")
        archive.extractall(destination, members=members, filter="data")

    package = destination / stem
    identity = tomllib.loads((package / "Cargo.toml").read_text())["package"]
    if (identity["name"], identity["version"]) != (name, version):
        raise ValueError(f"Cargo package identity differs for {source}")
    if source_commit is not None:
        git = json.loads((package / ".cargo_vcs_info.json").read_bytes())["git"]
        if git != {"sha1": source_commit}:
            raise ValueError(f"Cargo source identity differs for {source}")
    return package
