# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Verify the locked Linux simulation camera receipt before using its ELF."""

from build.integrity import hex_digest, sha256_bytes
from build.locked_json import json_object


CAMERA_EXECUTABLE = "onboard-simulation-camera"
CAMERA_BUILD_RECORD = "camera-build.json"
CAMERA_REPOSITORY = "mimicverse/onboard"
CAMERA_TARGET = "x86_64-unknown-linux-gnu"


def read_camera_receipt(data, selected):
    if sha256_bytes(data) != selected.get("source_build_record_sha256"):
        raise ValueError("Simulation camera build record SHA-256 differs")
    receipt = json_object(data)
    python = receipt.get("python")
    if (
        receipt.keys()
        != {
            "repository",
            "role",
            "target",
            "source_commit",
            "source_tree",
            "artifact_sha256",
            "version",
            "cargo_lock_sha256",
            "archives",
            "python",
        }
        or selected.get("repository") != CAMERA_REPOSITORY
        or receipt.get("repository") != CAMERA_REPOSITORY
        or receipt.get("role") != CAMERA_EXECUTABLE
        or receipt.get("target") != CAMERA_TARGET
        or not hex_digest(selected.get("sha256"), 64)
        or receipt.get("artifact_sha256") != selected["sha256"]
        or any(
            not hex_digest(receipt.get(key), 40) or receipt[key] != selected.get(key)
            for key in ("source_commit", "source_tree")
        )
        or not isinstance(python, dict)
        or python.keys() != {"version"}
        or not isinstance(python["version"], str)
        or not python["version"].startswith("3.12.")
    ):
        raise ValueError("Simulation camera does not match the selected Onboard build identity")
    return receipt


def stage_camera_executable(executable, destination):
    source = executable.parent.parent
    release = source / "release.json"
    if release.is_file():
        manifest = json_object(release.read_bytes())
        selected = manifest["executables"]["camera_provider"]
        if (
            selected.get("path") != f"bin/{CAMERA_EXECUTABLE}"
            or any(
                selected.get(key) != manifest["onboard"].get(key)
                for key in ("source_commit", "source_tree")
            )
        ):
            raise ValueError("Simulation camera does not match the installed Onboard release")
    else:
        selected = json_object((source / "camera-material.json").read_bytes())
    receipt = read_camera_receipt(executable.with_name(CAMERA_BUILD_RECORD).read_bytes(), selected)
    data = executable.read_bytes()
    if sha256_bytes(data) != receipt["artifact_sha256"]:
        raise ValueError("Installed simulation camera executable differs from the selected supplier")
    with destination.open("xb") as output:
        output.write(data)
