# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Validate the published Linux simulation Control receipt."""

from build.integrity import hex_digest, sha256_bytes, sha256_file
from build.locked_json import json_object


CONTROL_REPOSITORY = "mimicverse/onboard-robot-control"
CONTROL_EXECUTABLE = "onboard-simulation-control"
CONTROL_TARGET = "x86_64-unknown-linux-gnu"
REQUIREMENTS = "simulation/mujoco/requirements-linux-x86_64-cp312.txt"
PYTHON_DIRECTORY = "python"
PYTHON_MAGIC = "cb0d0d0a"
BYTECODE_HEADER = bytes.fromhex(PYTHON_MAGIC) + b"\x01\x00\x00\x00"
RUNTIME_FILES = {
    REQUIREMENTS,
    "simulation/mujoco/actuator.pyc",
    "simulation/mujoco/plant.pyc",
    "simulation/mujoco/world.pyc",
    "simulation/mujoco/gimbal.pyc",
    "simulation/mujoco/scene_assets.pyc",
}


def valid_archive(name, pin):
    if not isinstance(pin, dict) or not hex_digest(pin.get("sha256"), 64):
        return False
    if name == "onboard-hardware-sdk":
        return set(pin) == {"version", "sha256"} and isinstance(pin["version"], str) and bool(pin["version"].strip())
    return hex_digest(pin.get("source_commit"), 40)


def read_control_build(data, selected):
    if sha256_bytes(data) != selected.get("source_build_record_sha256"):
        raise ValueError("Simulation Control build record SHA-256 differs")
    build = json_object(data)
    repository = selected.get("repository")
    if (
        repository != CONTROL_REPOSITORY
        or build.get("repository") != repository
        or build.get("role") != CONTROL_EXECUTABLE
        or build.get("target") != CONTROL_TARGET
        or not isinstance(build.get("version"), str)
        or not build["version"].strip()
        or build.get("artifact_sha256") != selected.get("sha256")
        or not hex_digest(selected.get("sha256"), 64)
        or any(
            not hex_digest(build.get(key), 40) or build[key] != selected.get(key)
            for key in ("source_commit", "source_tree")
        )
    ):
        raise ValueError("Simulation Control does not match the selected supplier build identity")
    archives = build.get("archives")
    if (
        not isinstance(archives, dict)
        or "onboard-robot-control-sdk" not in archives
        or any(not valid_archive(name, pin) for name, pin in archives.items())
    ):
        raise ValueError("Invalid simulation Control SDK archive inventory")
    python = build.get("python")
    if (
        not isinstance(python, dict)
        or "base_prefix" in python
        or python.get("bytecode_magic") != PYTHON_MAGIC
        or not isinstance(python.get("version"), str)
        or not python["version"].startswith("3.12.")
    ):
        raise ValueError("Simulation Control requires a sourceless CPython 3.12 build record")
    files = build.get("runtime_files")
    if not isinstance(files, dict) or files.keys() != RUNTIME_FILES or any(
        not hex_digest(pin, 64) for pin in files.values()
    ):
        raise ValueError("Invalid simulation Control runtime file inventory")
    return build


def stage_control_runtime(source, target, build):
    for name, pin in build["runtime_files"].items():
        path = (source / name).resolve(strict=True)
        if not path.is_relative_to(source) or not path.is_file():
            raise ValueError(f"Simulation Control runtime file escapes its supplier package: {name}")
        data = path.read_bytes()
        if sha256_bytes(data) != pin:
            raise ValueError(f"Simulation release digest differs: {path}")
        if path.suffix == ".pyc" and not data.startswith(BYTECODE_HEADER):
            raise ValueError(f"Invalid simulation bytecode header: {name}")
        member = target / name
        member.parent.mkdir(parents=True, exist_ok=True)
        with member.open("xb") as file:
            file.write(data)


def stage_installed_control_runtime(executable, target):
    source = executable.parent.parent
    material = source / "control-material.json"
    if material.is_file():
        selected = json_object(material.read_bytes())
    else:
        selected = json_object((source / "release.json").read_bytes())["executables"]["control"]
    build = read_control_build(executable.with_name("build.json").read_bytes(), selected)
    if sha256_file(executable) != build["artifact_sha256"]:
        raise ValueError("Installed Simulation Control executable differs from the selected supplier")
    stage_control_runtime(source, target, build)
