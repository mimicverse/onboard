# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Build and verify an optional Linux simulation camera supply."""

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import tomllib

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build.archive_utils import release_sdk_dir
from build.cargo_manifest import CHECKOUT, REGISTRY, checkout_identity
from build.integrity import format_sha256sums, is_linux_x86_64_elf, sha256_bytes, sha256_file
from simulation.camera_identity import (
    CAMERA_BUILD_RECORD,
    CAMERA_EXECUTABLE,
    CAMERA_REPOSITORY,
    CAMERA_TARGET,
    read_camera_receipt,
)


WORKSPACE = CHECKOUT / "simulation/camera"


def camera_build_inputs():
    lock = (WORKSPACE / "Cargo.lock").read_bytes()
    packages = tomllib.loads(lock.decode())["package"]
    camera, = [item for item in packages if item["name"] == CAMERA_EXECUTABLE and "source" not in item]
    hardware, = [item for item in packages if item["name"] == "onboard-hardware-sdk"]
    archive = release_sdk_dir() / f'onboard-hardware-sdk-{hardware["version"]}.crate'
    if hardware["source"] != REGISTRY or sha256_file(archive) != hardware["checksum"]:
        raise ValueError("Simulation camera must use the Onboard Hardware Interface SDK archive")
    return {
        "version": camera["version"],
        "cargo_lock_sha256": sha256_bytes(lock),
        "archives": {
            "onboard-hardware-sdk": {
                "version": hardware["version"],
                "sha256": hardware["checksum"],
            }
        },
    }


def read_camera_build(data, selected, identity):
    build = read_camera_receipt(data, selected)
    inputs = camera_build_inputs()
    if (build["source_commit"], build["source_tree"]) != identity or any(
        build.get(key) != value for key, value in inputs.items()
    ):
        raise ValueError("Simulation camera does not match the selected Onboard build identity")
    return build


def build_camera(output):
    if (
        sys.platform != "linux"
        or os.uname().machine != "x86_64"
        or sys.implementation.name != "cpython"
        or sys.version_info[:2] != (3, 12)
    ):
        raise ValueError("Simulation camera build requires Linux x86-64 CPython 3.12")
    if output.exists() or output.is_symlink():
        raise FileExistsError(output)
    commit, tree = checkout_identity()
    inputs = camera_build_inputs()
    with TemporaryDirectory(prefix="onboard-simulation-camera-", dir=output.parent) as temporary:
        work = Path(temporary)
        subprocess.run(
            [
                sys.executable,
                "-B",
                CHECKOUT / "build/archives.py",
                "prepare",
                WORKSPACE / "Cargo.lock",
                work,
            ],
            check=True,
            stdout=sys.stderr,
        )
        target = work / "target"
        cargo_home = Path(os.environ.get("CARGO_HOME", Path.home() / ".cargo")).resolve()
        encoded_rustflags = "\x1f".join(
            (
                f"--remap-path-prefix={WORKSPACE}=/build/simulation-camera",
                f"--remap-path-prefix={work / 'registry'}=/build/cargo",
                f"--remap-path-prefix={target}=/build/target",
                f"--remap-path-prefix={cargo_home}=/build/cargo-home",
            )
        )
        subprocess.run(
            [
                "cargo",
                "--config",
                work / "cargo.toml",
                "build",
                "--manifest-path",
                WORKSPACE / "Cargo.toml",
                "--frozen",
                "--release",
                "--target",
                CAMERA_TARGET,
            ],
            check=True,
            stdout=sys.stderr,
            env=os.environ
            | {
                "PYO3_PYTHON": sys.executable,
                "CARGO_TARGET_DIR": str(target),
                "CARGO_INCREMENTAL": "0",
                "CARGO_ENCODED_RUSTFLAGS": encoded_rustflags,
            },
        )
        source = target / CAMERA_TARGET / "release" / CAMERA_EXECUTABLE
        if not is_linux_x86_64_elf(source.read_bytes()):
            raise ValueError("Simulation camera build did not produce a Linux x86-64 ELF")
        stage = work / "supply"
        (stage / "bin").mkdir(parents=True)
        executable = stage / "bin" / CAMERA_EXECUTABLE
        shutil.copyfile(source, executable)
        executable.chmod(0o755)
        shutil.copyfile(CHECKOUT / "LICENSE", stage / "LICENSE")
        material = {"repository": CAMERA_REPOSITORY, "source_commit": commit, "source_tree": tree}
        receipt = material | inputs | {
            "artifact_sha256": sha256_file(executable),
            "role": CAMERA_EXECUTABLE,
            "target": CAMERA_TARGET,
            "python": {"version": ".".join(map(str, sys.version_info[:3]))},
        }
        build = stage / "bin" / CAMERA_BUILD_RECORD
        build.write_text(json.dumps(receipt, indent=2, sort_keys=True) + "\n")
        material.update(sha256=receipt["artifact_sha256"], source_build_record_sha256=sha256_file(build))
        (stage / "camera-material.json").write_text(json.dumps(material, indent=2, sort_keys=True) + "\n")
        entries = {
            path.relative_to(stage).as_posix(): sha256_file(path)
            for path in sorted(stage.rglob("*"))
            if path.is_file()
        }
        (stage / "SHA256SUMS").write_text(format_sha256sums(entries))
        if checkout_identity() != (commit, tree):
            raise ValueError("Onboard source changed during the simulation camera build")
        if output.exists() or output.is_symlink():
            raise FileExistsError(output)
        stage.rename(output)
    return material


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    try:
        print(json.dumps(build_camera(parser.parse_args().output), indent=2, sort_keys=True))
    except (KeyError, OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Onboard simulation camera: {error}\n")
