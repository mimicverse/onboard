#!/usr/bin/env python3.12
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only
"""Canonical public Linux x86-64 source-to-tarball rebuild verifier for Onboard releases.

Resolves the active CPython 3.12 executable once and propagates ``PYTHON`` to all child
build scripts so Ubuntu 22.04 hosts with system Python 3.10 + standalone Python 3.12 build
deterministically without falling back to bare ``python3``.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import sysconfig
import tarfile
import tempfile
import tomllib
import urllib.request
import zipfile


def sha256_file(path: Path) -> str:
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


def run(cmd: list[str], *, cwd: Path | None = None, env: dict[str, str] | None = None) -> None:
    subprocess.run(cmd, cwd=cwd, env=env, check=True)


def checkout_repo(
    repo_name: str,
    url: str,
    commit: str,
    expected_tree: str | None,
    dst: Path,
    local_sources_dir: Path | None,
    *,
    offline: bool,
) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if local_sources_dir is not None and (local_sources_dir / repo_name).is_dir():
        run(["git", "clone", "--quiet", "--no-hardlinks", str(local_sources_dir / repo_name), str(dst)])
        run(["git", "-C", str(dst), "remote", "set-url", "origin", url])
    elif offline:
        raise RuntimeError(
            f"--offline requires local checkout for {repo_name} under --sources-dir"
        )
    else:
        run(["git", "clone", "--quiet", url, str(dst)])
    run(["git", "-C", str(dst), "checkout", "--quiet", commit])
    head = subprocess.check_output(["git", "-C", str(dst), "rev-parse", "HEAD"], text=True).strip()
    tree = subprocess.check_output(["git", "-C", str(dst), "rev-parse", "HEAD^{tree}"], text=True).strip()
    if head != commit:
        raise RuntimeError(f"{repo_name}: HEAD {head} != expected {commit}")
    if expected_tree and tree != expected_tree:
        raise RuntimeError(f"{repo_name}: tree {tree} != expected {expected_tree}")


FIRST_PARTY_SDK_CRATES = frozenset(
    {
        "onboard-hardware-sdk",
        "onboard-robot-control-sdk",
        "onboard-task-api",
        "onboard-skill-execution-sdk",
    }
)
CRATES_IO_SOURCE = "registry+https://github.com/rust-lang/crates.io-index"
WHEEL_FILENAME_RE = re.compile(
    r"^(?P<dist>[A-Za-z0-9](?:[A-Za-z0-9._]*[A-Za-z0-9])?)"
    r"-(?P<ver>[A-Za-z0-9_.!+]+)"
    r"(?:-(?P<build>[0-9][A-Za-z0-9_.]*))?"
    r"-(?P<py>[A-Za-z0-9_.]+)"
    r"-(?P<abi>[A-Za-z0-9_.]+)"
    r"-(?P<plat>[A-Za-z0-9_.]+)\.whl$"
)


@dataclass(frozen=True)
class OfflineResolvedInputs:
    """Single authoritative manifest of verified local wheel and crate paths consumed by --offline."""

    wheels: dict[str, Path]
    crates: dict[str, Path]


def _norm_dist(name: str) -> str:
    return re.sub(r"[-_.]+", "_", name).lower()


def _wheel_matches_requirement(whl_name: str, req_label: str) -> bool:
    """Verify PEP 427 wheel filename syntax and exact pinned distribution/version match."""
    match = WHEEL_FILENAME_RE.fullmatch(whl_name)
    if not match:
        return False
    if "==" not in req_label:
        return True
    req_name, req_ver = (part.strip() for part in req_label.split("==", 1))
    return _norm_dist(match.group("dist")) == _norm_dist(req_name) and match.group("ver") == req_ver


def _parse_locked_requirements(text: str) -> list[tuple[str, set[str]]]:
    """Parse pip --require-hashes requirements into (label, {sha256,...}) entries."""
    entries: list[tuple[str, set[str]]] = []
    joined_lines: list[str] = []
    buf = ""
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if line.endswith("\\"):
            buf += line[:-1].strip() + " "
        else:
            joined_lines.append((buf + line).strip())
            buf = ""
    if buf.strip():
        joined_lines.append(buf.strip())
    for entry in joined_lines:
        if entry.startswith("-"):
            continue
        hashes = set(re.findall(r"--hash=sha256:([0-9a-fA-F]{64})", entry))
        if hashes:
            label = entry.split("--hash=", 1)[0].strip()
            entries.append((label, {h.lower() for h in hashes}))
    return entries


def _git_show_bytes(repo_dir: Path, commit: str, rel_path: str) -> bytes | None:
    proc = subprocess.run(
        ["git", "-C", str(repo_dir), "show", f"{commit}:{rel_path}"],
        capture_output=True,
        check=False,
    )
    return proc.stdout if proc.returncode == 0 else None


def _collect_locked_crates(lock_bytes: bytes) -> list[tuple[str, str, str]]:
    data = tomllib.loads(lock_bytes.decode("utf-8"))
    crates: list[tuple[str, str, str]] = []
    for pkg in data.get("package", []):
        if pkg.get("source") != CRATES_IO_SOURCE:
            continue
        name = pkg.get("name")
        version = pkg.get("version")
        checksum = pkg.get("checksum")
        if name and version and checksum:
            crates.append((name, version, checksum))
    return crates


def preflight_offline(
    assets: Path,
    ri: dict,
    source_map: dict,
    sources_dir: Path | None,
    wheelhouse: Path | None,
    ort_wheel: Path | None,
    ort_members_dir: Path | None,
    env: dict[str, str],
) -> OfflineResolvedInputs:
    """Validate every locked local dependency upfront and return the exact files to consume."""
    missing: list[str] = []
    resolved_wheels: dict[str, Path] = {}
    resolved_crates: dict[str, Path] = {}
    for name, info in ri.get("assets", {}).items():
        path = assets / name
        if not path.is_file():
            missing.append(f"asset {path}")
        elif isinstance(info, dict) and info.get("sha256") and sha256_file(path) != info["sha256"]:
            missing.append(f"asset SHA-256 mismatch for {path}")

    verified_repos: dict[str, tuple[Path, str]] = {}
    if sources_dir is None or not sources_dir.is_dir():
        missing.append("--sources-dir containing local Git checkouts")
    else:
        for full_name in (
            "mimicverse/onboard-robot-control",
            "mimicverse/onboard-skill-execution",
            "mimicverse/onboard",
        ):
            repo_name = full_name.split("/")[-1]
            repo_dir = sources_dir / repo_name
            commit = source_map.get(full_name, {}).get("commit")
            if not repo_dir.is_dir():
                missing.append(f"local repository {repo_dir}")
            elif commit and subprocess.run(
                ["git", "-C", str(repo_dir), "cat-file", "-e", f"{commit}^{{commit}}"],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            ).returncode != 0:
                missing.append(f"commit {commit} in {repo_dir}")
            elif commit:
                verified_repos[repo_name] = (repo_dir, commit)

    if wheelhouse is None or not wheelhouse.is_dir():
        missing.append("--wheelhouse containing locked CPython 3.12 wheels")
    else:
        runtime_wheels = ri.get("runtime_wheels")
        if not isinstance(runtime_wheels, dict) or not runtime_wheels:
            missing.append("release-inputs.json runtime_wheels locked wheel manifest")
        else:
            verified_wheel_digests: dict[str, tuple[Path, str]] = {}
            for whl_name, expected_sha in sorted(runtime_wheels.items()):
                if (
                    not isinstance(whl_name, str)
                    or "/" in whl_name
                    or "\\" in whl_name
                    or not WHEEL_FILENAME_RE.fullmatch(whl_name)
                    or not isinstance(expected_sha, str)
                    or not expected_sha
                ):
                    missing.append(f"invalid locked runtime_wheels entry {whl_name!r}")
                    continue
                candidate = wheelhouse / whl_name
                if not candidate.is_file():
                    missing.append(f"locked wheel {whl_name} in {wheelhouse}")
                elif sha256_file(candidate) != expected_sha:
                    missing.append(f"locked wheel SHA-256 mismatch for {candidate}")
                else:
                    verified_wheel_digests[whl_name] = (candidate, expected_sha)
                    resolved_wheels[whl_name] = candidate
            if "onboard-robot-control" in verified_repos:
                rc_dir, rc_commit = verified_repos["onboard-robot-control"]
                req_bytes = _git_show_bytes(
                    rc_dir, rc_commit, "simulation/mujoco/requirements-linux-x86_64-cp312.txt"
                )
                if req_bytes is not None:
                    for label, allowed in _parse_locked_requirements(req_bytes.decode("utf-8")):
                        matched = any(
                            digest in allowed and _wheel_matches_requirement(whl_name, label)
                            for whl_name, (_path, digest) in verified_wheel_digests.items()
                        )
                        if not matched:
                            missing.append(f"locked wheel {label} in {wheelhouse}")

    if ort_members_dir is not None:
        for out_name, info in ri.get("inference_runtime_members", {}).items():
            member_path = ort_members_dir / out_name
            if not member_path.is_file():
                missing.append(f"ONNX Runtime member {member_path}")
            elif isinstance(info, dict) and info.get("sha256") and sha256_file(member_path) != info["sha256"]:
                missing.append(f"ONNX Runtime member SHA-256 mismatch for {member_path}")
    elif ort_wheel is not None:
        if not ort_wheel.is_file():
            missing.append(f"--ort-wheel file {ort_wheel}")
        else:
            ort_spec = next(
                (v for k, v in ri.get("upstream", {}).items() if k.startswith("onnxruntime-")),
                None,
            )
            if ort_spec and ort_spec.get("sha256") and sha256_file(ort_wheel) != ort_spec["sha256"]:
                missing.append(f"--ort-wheel SHA-256 mismatch for {ort_wheel}")
    else:
        missing.append("--ort-wheel or --ort-members-dir for ONNX Runtime")

    cargo_cache = Path(env.get("CARGO_HOME", str(Path.home() / ".cargo"))) / "registry/cache"
    cached_by_name: dict[str, list[Path]] = {}
    if cargo_cache.is_dir():
        for crate_path in sorted(cargo_cache.glob("*/*.crate")):
            cached_by_name.setdefault(crate_path.name, []).append(crate_path)
    if not cached_by_name:
        missing.append(f"populated local Cargo crate cache at {cargo_cache}")
    else:
        locked_crates: set[tuple[str, str, str]] = set()
        lock_sources = (
            ("onboard-robot-control", ("Cargo.lock", "simulation/control/Cargo.lock")),
            ("onboard-skill-execution", ("Cargo.lock", "runtime/Cargo.lock")),
            ("onboard", ("apps/operator-console/Cargo.lock", "apps/realtime-relay/Cargo.lock")),
        )
        for repo_name, lock_paths in lock_sources:
            if repo_name not in verified_repos:
                continue
            repo_dir, commit = verified_repos[repo_name]
            for rel_lock in lock_paths:
                lock_bytes = _git_show_bytes(repo_dir, commit, rel_lock)
                if lock_bytes is not None:
                    locked_crates.update(_collect_locked_crates(lock_bytes))
        wasm_archive = assets / "m3.2-skill-wasm-source.tar.gz"
        if wasm_archive.is_file():
            try:
                with tarfile.open(wasm_archive, "r:gz") as tf:
                    for member in tf.getmembers():
                        if member.isfile() and member.name.endswith("/Cargo.lock"):
                            extracted = tf.extractfile(member)
                            if extracted is not None:
                                locked_crates.update(_collect_locked_crates(extracted.read()))
            except tarfile.TarError:
                missing.append(f"readable wasm source archive {wasm_archive}")

        checked_sha: dict[Path, str] = {}
        missing_crates: list[str] = []
        for name, version, checksum in sorted(locked_crates):
            if name in FIRST_PARTY_SDK_CRATES:
                continue
            crate_file = f"{name}-{version}.crate"
            candidates = cached_by_name.get(crate_file, [])
            selected_crate: Path | None = None
            for candidate in candidates:
                digest = checked_sha.get(candidate)
                if digest is None:
                    digest = sha256_file(candidate)
                    checked_sha[candidate] = digest
                if digest == checksum:
                    selected_crate = candidate
                    break
            if selected_crate is None:
                missing_crates.append(f"locked Cargo crate {crate_file} ({checksum[:12]}...)")
            else:
                resolved_crates[crate_file] = selected_crate
        if len(missing_crates) > 10:
            missing.extend(missing_crates[:10])
            missing.append(f"... and {len(missing_crates) - 10} more missing locked Cargo crates")
        else:
            missing.extend(missing_crates)

    if missing:
        raise SystemExit("Offline preflight failed; missing required local inputs:\n  - " + "\n  - ".join(missing))
    return OfflineResolvedInputs(wheels=resolved_wheels, crates=resolved_crates)


def main() -> int:
    if sys.version_info < (3, 12):
        raise SystemExit(
            f"Python 3.12+ is required (running {sys.version_info.major}.{sys.version_info.minor}); "
            "invoke with python3.12."
        )

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--assets-dir",
        type=Path,
        required=True,
        help="Absolute directory containing all downloaded release assets (including release-inputs.json).",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Optional directory to copy the verified rebuilt tarball and sealed manifest into.",
    )
    parser.add_argument(
        "--sources-dir",
        type=Path,
        default=None,
        help="Optional local directory containing onboard-robot-control, onboard-skill-execution, and onboard clones.",
    )
    parser.add_argument(
        "--wheelhouse",
        type=Path,
        default=None,
        help="Optional pre-downloaded wheelhouse directory (otherwise downloaded via pip with --require-hashes).",
    )
    parser.add_argument(
        "--ort-wheel",
        type=Path,
        default=None,
        help="Optional pre-downloaded locked ONNX Runtime wheel path.",
    )
    parser.add_argument(
        "--ort-members-dir",
        type=Path,
        default=None,
        help="Optional directory containing pre-extracted ort.so, ort-license, ort-notices verified against release-inputs.json.",
    )
    parser.add_argument(
        "--offline",
        action="store_true",
        help="Do not fetch Cargo crates or wheels over the network; use local Cargo cache and provided directories.",
    )
    parser.add_argument(
        "--candidate",
        action="store_true",
        help="Pass --candidate to onboard-skill-execution ci/release_intake.py (development/pre-merge builds only).",
    )
    args = parser.parse_args()

    assets = args.assets_dir.resolve()
    ri_path = assets / "release-inputs.json"
    if not ri_path.is_file():
        raise SystemExit(f"Missing release-inputs.json in {assets}")
    ri = json.loads(ri_path.read_bytes())

    release_version = ri["publication"]["tag"].lstrip("v")
    tarball_name = ri["publication"]["runtime"]["name"]
    expected_tarball_sha = ri["publication"]["runtime"]["sha256"]
    source_map = ri.get("source_revisions") or ri.get("source_candidates") or {}

    python_exe = str(Path(sys.executable).resolve())
    env = dict(os.environ)
    env["PYTHON"] = python_exe
    env["ONBOARD_SDK_DIR"] = str(assets)
    env["TZ"] = "UTC"
    env["LC_ALL"] = "C.UTF-8"
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    libdir = sysconfig.get_config_var("LIBDIR")
    if libdir and (Path(libdir) / "libpython3.12.so.1.0").is_file():
        existing = env.get("LIBRARY_PATH", "")
        env["LIBRARY_PATH"] = f"{libdir}:{existing}" if existing else str(libdir)
    if args.offline:
        env["CARGO_ARCHIVES_FETCH"] = "0"
        env["CARGO_NET_OFFLINE"] = "true"
        env["PIP_NO_INDEX"] = "1"
    else:
        env["CARGO_ARCHIVES_FETCH"] = "1"

    rc_sdk = next(assets.glob("onboard-robot-control-sdk-*.crate"), None)
    if rc_sdk is None:
        raise SystemExit(f"Missing onboard-robot-control-sdk-*.crate in {assets}")

    local_sources = args.sources_dir.resolve() if args.sources_dir else None
    local_wheelhouse = args.wheelhouse.resolve() if args.wheelhouse else None
    local_ort_wheel = args.ort_wheel.resolve() if args.ort_wheel else None
    local_ort_members = args.ort_members_dir.resolve() if args.ort_members_dir else None

    offline_resolved: OfflineResolvedInputs | None = None
    if args.offline:
        offline_resolved = preflight_offline(
            assets,
            ri,
            source_map,
            local_sources,
            local_wheelhouse,
            local_ort_wheel,
            local_ort_members,
            env,
        )

    with tempfile.TemporaryDirectory(prefix="onboard-rebuild-") as tmp:
        root = Path(tmp)
        src_root = root / "src"
        bins = root / "bins"
        bins.mkdir(parents=True)

        rc_info = source_map["mimicverse/onboard-robot-control"]
        se_info = source_map["mimicverse/onboard-skill-execution"]
        ob_info = source_map["mimicverse/onboard"]

        rc_src = src_root / "onboard-robot-control"
        se_src = src_root / "onboard-skill-execution"
        ob_src = src_root / "onboard"

        checkout_repo(
            "onboard-robot-control",
            "https://github.com/mimicverse/onboard-robot-control.git",
            rc_info["commit"],
            rc_info.get("tree"),
            rc_src,
            local_sources,
            offline=args.offline,
        )
        checkout_repo(
            "onboard-skill-execution",
            "https://github.com/mimicverse/onboard-skill-execution.git",
            se_info["commit"],
            se_info.get("tree"),
            se_src,
            local_sources,
            offline=args.offline,
        )
        checkout_repo(
            "onboard",
            "https://github.com/mimicverse/onboard.git",
            ob_info["commit"],
            ob_info.get("tree"),
            ob_src,
            local_sources,
            offline=args.offline,
        )

        # 1. Wheelhouse + onboard-simulation-control
        if offline_resolved is not None and offline_resolved.wheels:
            # Stage ONLY the exact verified wheel files selected by preflight_offline so build
            # consumption matches preflight 1:1.
            wheelhouse = root / "verified-wheelhouse"
            wheelhouse.mkdir()
            for whl_path in offline_resolved.wheels.values():
                shutil.copyfile(whl_path, wheelhouse / whl_path.name)
        elif local_wheelhouse is not None:
            wheelhouse = local_wheelhouse
        else:
            wheelhouse = root / "wheelhouse"
            wheelhouse.mkdir()
            run(
                [
                    python_exe,
                    "-m",
                    "pip",
                    "download",
                    "--only-binary=:all:",
                    "--require-hashes",
                    "-r",
                    str(rc_src / "simulation/mujoco/requirements-linux-x86_64-cp312.txt"),
                    "-d",
                    str(wheelhouse),
                ],
                env=env,
            )

        run(["bash", "ci/prepare.sh"], cwd=rc_src, env=env)
        if not args.offline:
            run(["cargo", "fetch", "--locked", "--manifest-path", "simulation/control/Cargo.toml"], cwd=rc_src, env=env)
        run(
            [
                python_exe,
                "-I",
                "-B",
                "ci/build_simulation.py",
                "--python",
                python_exe,
                "--control-sdk",
                str(rc_sdk),
                "--wheelhouse",
                str(wheelhouse),
                "--target-dir",
                str(root / "rc-target"),
                "--destination",
                str(root / "rc-out"),
            ],
            cwd=rc_src,
            env=env,
        )

        # 2. onboard-skill-execution-runtime
        if not args.offline:
            run(["cargo", "fetch", "--locked"], cwd=se_src, env=env)
        run([python_exe, "-B", "ci/prepare.py"], cwd=se_src, env=env)
        if not args.offline:
            run(["cargo", "fetch", "--locked", "--manifest-path", "runtime/Cargo.toml"], cwd=se_src, env=env)
        intake_cmd = [
            python_exe,
            "-B",
            "ci/release_intake.py",
            "--control-sdk",
            str(rc_sdk),
            "--build-release",
            str(root / "skill-out"),
            "--linux-x86-64-only",
        ]
        if args.candidate:
            intake_cmd.append("--candidate")
        run(intake_cmd, cwd=se_src, env=env)

        # 3. onboard-console + onboard-realtime-relay
        run(
            [
                "bash",
                "-euo",
                "pipefail",
                "-c",
                (
                    'source apps/build/application.sh\n'
                    'for prod in console realtime-relay; do\n'
                    '  select_application "$prod"\n'
                    '  stage="$1/stage-$prod"\n'
                    '  mkdir -p "$stage"\n'
                    '  prepare_application "$stage"\n'
                    '  build_stage_release "$stage"\n'
                    '  install -m755 "$stage/target/release/$app_package" "$2/$app_package"\n'
                    'done\n'
                ),
                "_",
                str(root / "ob-work"),
                str(bins),
            ],
            cwd=ob_src,
            env=env,
        )

        # 4. WebAssembly skill guests
        wasm_src = root / "wasm-src"
        wasm_crates = root / "wasm-crates"
        wasm_src.mkdir()
        wasm_crates.mkdir()
        with tarfile.open(assets / "m3.2-skill-wasm-source.tar.gz", "r:gz") as tf:
            tf.extractall(wasm_src, filter="data")
        wasm_env = dict(env)
        wasm_env["CARGO_CRATE_DIR"] = str(wasm_crates)
        if args.offline:
            assert offline_resolved is not None
            # Consume ONLY the exact SHA-256-verified `.crate` files selected by preflight_offline
            # (never re-scanning cache subdirectories where an unverified duplicate might appear first).
            for crate_name, crate_path in sorted(offline_resolved.crates.items()):
                shutil.copyfile(crate_path, wasm_crates / crate_name)
        else:
            run(
                [python_exe, "-B", str(wasm_src / "m3.2-skill-wasm-source/fetch-crates.py"), str(wasm_crates)],
                env=wasm_env,
            )
        built_wasms = root / "built-wasms"
        run(
            [
                python_exe,
                "-B",
                str(wasm_src / "m3.2-skill-wasm-source/rebuild.py"),
                str(ri_path),
                str(built_wasms),
            ],
            env=wasm_env,
        )

        # 5. Project URDF/MJCF, stage public assembly inputs + ONNX Runtime, export, and seal
        proj = root / "projected-description"
        proj_sha = subprocess.check_output(
            [
                python_exe,
                "-B",
                "-m",
                "build.release_assets",
                "project-model-packages",
                "--urdf",
                str(assets / "m3.2-urdf.tar.gz"),
                "--urdf-sha256",
                ri["assets"]["m3.2-urdf.tar.gz"]["sha256"],
                "--mjcf",
                str(assets / "m3.2-mjcf.tar.gz"),
                "--mjcf-sha256",
                ri["assets"]["m3.2-mjcf.tar.gz"]["sha256"],
                "--output",
                str(proj),
            ],
            cwd=ob_src,
            env=env,
            text=True,
        ).strip()

        stage = root / "export-stage"
        stage.mkdir()
        with tarfile.open(assets / "assembly-inputs.tar.gz", "r:gz") as tf:
            tf.extractall(stage, filter="data")
        exp = stage / "export"
        payload = exp / "payload"
        with tarfile.open(assets / "simulation-motion-runtime.tar.gz", "r:gz") as tf:
            tf.extractall(payload, filter="data")

        (payload / "scene/actuator").mkdir(parents=True, exist_ok=True)
        shutil.copyfile(stage / "actuator/parameters.json", payload / "scene/actuator/parameters.json")
        shutil.copytree(proj, payload / "description")
        for sub in ("urdf", "mjcf", "meshes"):
            (payload / "scene" / sub).mkdir(parents=True, exist_ok=True)
        shutil.copyfile(proj / "urdf/robot.urdf", payload / "scene/urdf/robot.urdf")
        shutil.copyfile(proj / "mjcf/robot.xml", payload / "scene/mjcf/robot.xml")
        shutil.copytree(proj / "meshes/visual", payload / "scene/meshes/visual")
        (payload / "head").mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ob_src / "simulation/inputs/head-actuators.json", payload / "head/actuators.json")
        for skill in ri["wasm_guests"]["guests"]:
            shutil.copyfile(assets / f"{skill}.onnx", payload / f"models/{skill}/model.onnx")
        shutil.copyfile(stage / "licenses/THIRD-PARTY-RUST-LICENSES.txt", payload / "THIRD-PARTY-RUST-LICENSES.txt")

        if local_ort_members is not None:
            ort_dir = local_ort_members
            for out_name, info in ri["inference_runtime_members"].items():
                data = (ort_dir / out_name).read_bytes()
                if hashlib.sha256(data).hexdigest() != info["sha256"]:
                    raise RuntimeError(f"ONNX Runtime member SHA-256 mismatch: {out_name}")
                (payload / out_name).write_bytes(data)
        else:
            ort_spec = next(v for k, v in ri["upstream"].items() if k.startswith("onnxruntime-"))
            if local_ort_wheel is not None:
                ort_whl = local_ort_wheel
            else:
                ort_whl = root / "onnxruntime.whl"
                urllib.request.urlretrieve(ort_spec["url"], ort_whl)
            if sha256_file(ort_whl) != ort_spec["sha256"]:
                raise RuntimeError("ONNX Runtime wheel SHA-256 mismatch")
            with zipfile.ZipFile(ort_whl) as zf:
                for out_name, info in ri["inference_runtime_members"].items():
                    data = zf.read(info["member"])
                    if hashlib.sha256(data).hexdigest() != info["sha256"]:
                        raise RuntimeError(f"ONNX Runtime member SHA-256 mismatch: {out_name}")
                    (payload / out_name).write_bytes(data)

        for name, spec in ri["wasm_guests"]["guests"].items():
            shutil.copyfile(built_wasms / f"{name}.wasm", exp / f"skills/{spec['wasm_sha256']}.wasm")

        mat_path = exp / "export-materials.json"
        mat_sha = sha256_file(mat_path)
        out_dir = root / "exported"
        out_dir.mkdir()
        run(
            [
                python_exe,
                "-B",
                str(ob_src / "simulation/export_release.py"),
                "--profile",
                str(exp / "profile.json"),
                "--materials",
                str(mat_path),
                "--materials-sha256",
                mat_sha,
                "--wheelhouse",
                str(wheelhouse),
                "--output-directory",
                str(out_dir),
                "--release-version",
                release_version,
                "--executable",
                "control",
                str(root / "rc-out/bin/onboard-simulation-control"),
                "--executable",
                "skill",
                str(root / "skill-out/x86_64/onboard-skill-execution-runtime"),
                "--executable",
                "console",
                str(bins / "onboard-console"),
                "--executable",
                "realtime_relay",
                str(bins / "onboard-realtime-relay"),
                "--description",
                str(proj),
                "--description-sha256",
                proj_sha,
            ],
            cwd=ob_src,
            env=env,
        )

        sim_tar = out_dir / tarball_name
        rebuilt_sha = sha256_file(sim_tar)
        if rebuilt_sha != expected_tarball_sha:
            raise RuntimeError(
                f"Rebuilt runtime tarball SHA-256 mismatch: {rebuilt_sha} != {expected_tarball_sha}"
            )

        handoff_json = root / "skill-out/handoff.json"
        handoff_sha = sha256_file(handoff_json)
        sealed_dir = root / "sealed"
        run(
            [
                python_exe,
                "-B",
                "-m",
                "build.release_assets",
                "seal",
                "--description",
                str(proj),
                "--description-sha256",
                proj_sha,
                "--simulation",
                str(sim_tar),
                "--skill-handoff",
                str(handoff_json),
                "--skill-handoff-sha256",
                handoff_sha,
                "--simulation-materials",
                str(mat_path),
                "--simulation-materials-sha256",
                mat_sha,
                "--release-version",
                release_version,
                "--output",
                str(sealed_dir),
            ],
            cwd=ob_src,
            env=env,
        )

        if args.output_dir is not None:
            args.output_dir.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(sim_tar, args.output_dir / tarball_name)
            shutil.copyfile(sealed_dir / "release-manifest.json", args.output_dir / "release-manifest.json")

        print(f"Verified byte-identical rebuild: {rebuilt_sha} ({tarball_name})")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
