#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Mandatory 5-Layer Zero-Simulation-Bytes + ELF Arch/ABI Verification Gate.

Proves that a real-robot `--no-default-features` build of `robot-app` and the
packaged 4-binary `onboard-runtime` release archive contain strictly ZERO simulation
crates, assets, symbols, strings, or files across all 5 independent layers, AND
verifies ELF64 target architecture and Linux ABI consistency:
  Layer 1: Cargo dependency tree closure (`cargo tree --no-default-features`) —
           verifies zero simulation/MuJoCo/PyO3 crates in the real-robot dependency graph.
  Layer 2: Static asset manifest (`ingress/assets.rs` cfg-gating) & non-sim web assets —
           forbids simulation identifiers (including `"simulation"`) outside `web/sim/` & `web/vendor/`.
  Layer 3: ELF symbol table (`nm` / `readelf`, failing closed on tool error!) + ELF arch/ABI —
           verifies zero simulation symbols in the `--no-default-features` `robot-app` ELF.
  Layer 4: Stripped ELF `strings` scan (failing closed if strip/strings unavailable!) —
           verifies zero simulation route/binary/asset strings (including `"simulation"` routes/symbols)
           in the stripped real-robot `robot-app` ELF.
  Layer 5: Mandatory packaged `onboard-runtime` release archive scan —
           verifies all 4 real-robot binaries share identical ELF64 arch/ABI, zero simulation/skill-pack
           files are packaged, and `bin/robot-app` inside the tarball passes Layer 4.

Note on scope: Layers 1-5 intentionally audit compiled real-robot artifacts (`--no-default-features`),
non-sim web assets, and the packaged release tarball; the neutral `SceneGateway` compile-time façade
(`apps/robot-app/src/simulation/mod.rs`) compiles to zero-sized no-op stubs under `--no-default-features`
so `apps/robot-app` source stays free of scattered `#[cfg(feature = "simulation")]` branches.
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import re
import shutil
import struct
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

if sys.version_info < (3, 11):
    raise SystemExit(
        f"verify_zero_sim.py requires Python 3.11+, got {sys.version_info.major}.{sys.version_info.minor}"
    )

_REPO_ROOT = str(Path(__file__).resolve().parents[1])
if _REPO_ROOT not in sys.path:
    sys.path.insert(0, _REPO_ROOT)

from build.package_runtime import (
    FORBIDDEN_RUNTIME_BINARIES_ORDERED,
    REQUIRED_RUNTIME_BINARIES,
    SIM_DAEMON_BINARIES,
)

FORBIDDEN_TREE_PATTERNS = (
    "onboard-sim-hald",
    "onboard-sim-mediad",
    "onboard-sim-launch",
    "onboard-sim-engine",
    "onboard-sim-mujoco",
    "onboard-sim-scenario",
    "onboard-sim-seqpacket",
    "pyo3",
    "mujoco",
)

FORBIDDEN_SYMBOL_RE = re.compile(
    r"(sim_world|SimWorldProxy|world_view|mujoco|sim_hald|sim_mediad|sim_launch|sim_engine|sim_scenario|interactive_sandbox|SimulationRun|FollowReflex)",
    re.IGNORECASE,
)

FORBIDDEN_ELF_STRINGS = (
    "world-view.js",
    "world-scene.json",
    "sim-world",
    "SimWorldProxy",
    "interactive_sandbox",
    "/api/simulation/",
    "mujoco",
    "SimulationRun",
    "FollowReflex",
    *SIM_DAEMON_BINARIES,
)

# Non-sim web assets (outside `web/sim/` and `web/vendor/`) must also forbid `"simulation"`.
FORBIDDEN_WEB_ASSET_STRINGS = (*FORBIDDEN_ELF_STRINGS, "simulation")

FORBIDDEN_ARCHIVE_PATTERNS = tuple(
    dict.fromkeys(
        (
            "simulation/",
            "world-view.js",
            "world-scene.json",
            "mujoco",
            *FORBIDDEN_RUNTIME_BINARIES_ORDERED,
        )
    )
)

REQUIRED_ARCHIVE_BINARIES = tuple(f"bin/{name}" for name in REQUIRED_RUNTIME_BINARIES)

ELF_MACHINES = {
    62: "x86_64",
    183: "aarch64",
}

ALLOWED_LINUX_OSABI = {
    0: "ELFOSABI_NONE(SysV)",
    3: "ELFOSABI_GNU(Linux)",
}


def inspect_elf_header(header: bytes, label: str, expected_arch: str | None = None) -> dict:
    """Verifies ELF64 little-endian header bytes, target `e_machine`, and Linux/SysV ABI."""
    if len(header) < 20 or header[:4] != b"\x7fELF":
        raise AssertionError(f"ELF arch/ABI violation: {label} is not a valid ELF binary")
    ei_class = header[4]
    ei_data = header[5]
    ei_osabi = header[7]
    if ei_class != 2:
        raise AssertionError(f"ELF arch/ABI violation: {label} must be ELF64 (class={ei_class})")
    if ei_data != 1:
        raise AssertionError(f"ELF arch/ABI violation: {label} must be little-endian (data={ei_data})")
    if ei_osabi not in ALLOWED_LINUX_OSABI:
        raise AssertionError(
            f"ELF arch/ABI violation: {label} has unsupported OSABI {ei_osabi}"
        )
    e_type, e_machine = struct.unpack("<HH", header[16:20])
    if e_type not in (2, 3):  # ET_EXEC or ET_DYN (PIE / shared library / .node addon)
        raise AssertionError(f"ELF arch/ABI violation: {label} is not an executable/shared ELF (e_type={e_type})")
    arch = ELF_MACHINES.get(e_machine)
    if arch is None:
        raise AssertionError(f"ELF arch/ABI violation: {label} has unsupported e_machine={e_machine}")
    if expected_arch is not None and arch != expected_arch:
        raise AssertionError(
            f"ELF arch/ABI violation: {label} arch={arch}, expected {expected_arch}"
        )
    return {
        "arch": arch,
        "osabi": ALLOWED_LINUX_OSABI[ei_osabi],
        "elf_type": "ET_DYN(PIE)" if e_type == 3 else "ET_EXEC",
    }


def inspect_elf_arch_abi(binary_path: Path, expected_arch: str | None = None) -> dict:
    """Verifies ELF64 little-endian header, target `e_machine`, and Linux/SysV ABI."""
    if not binary_path.is_file():
        raise AssertionError(f"ELF arch/ABI violation: binary not found: {binary_path}")
    with binary_path.open("rb") as fobj:
        header = fobj.read(20)
    return inspect_elf_header(header, str(binary_path), expected_arch=expected_arch)


def _agent_host_rel(member_name: str) -> str | None:
    norm = member_name.lstrip("./")
    if norm.startswith("agent-host/"):
        return norm[len("agent-host/") :]
    marker = "/agent-host/"
    idx = norm.find(marker)
    return norm[idx + len(marker) :] if idx >= 0 else None


def check_layer1_cargo_tree(repo_root: Path, env: dict[str, str]) -> dict:
    out = subprocess.check_output(
        [
            "cargo",
            "tree",
            "-p",
            "onboard-robot-app",
            "--no-default-features",
            "--offline",
        ],
        cwd=repo_root,
        env=env,
        text=True,
    )
    hits = [pat for pat in FORBIDDEN_TREE_PATTERNS if pat in out.lower()]
    if hits:
        raise AssertionError(f"Layer 1 Cargo tree violation: {hits}")
    return {"layer": 1, "name": "cargo_tree_closure", "ok": True, "lines": len(out.splitlines())}


def _assert_no_forbidden_web_strings(text: str, *, error_prefix: str, target_label: str) -> None:
    lower = text.lower()
    for pat in FORBIDDEN_WEB_ASSET_STRINGS:
        if pat.lower() in lower:
            raise AssertionError(f"{error_prefix}: {pat!r} in {target_label}")


def check_layer2_static_assets(repo_root: Path) -> dict:
    assets_rs_path = repo_root / "apps/robot-app/src/ingress/assets.rs"
    if not assets_rs_path.is_file():
        raise AssertionError(f"Layer 2 violation: missing {assets_rs_path}")
    assets_rs = assets_rs_path.read_text(encoding="utf-8")
    if '#[cfg(feature = "simulation")]' not in assets_rs:
        raise AssertionError(
            'Layer 2 violation: ingress/assets.rs must gate simulation assets with cfg(feature = "simulation")'
        )
    web_root = repo_root / "apps/robot-app/web"
    checked = 0
    for path in sorted(web_root.rglob("*")):
        if not path.is_file():
            continue
        rel = path.relative_to(web_root).as_posix()
        if rel.startswith(("sim/", "vendor/")):
            continue
        _assert_no_forbidden_web_strings(
            path.read_text(encoding="utf-8", errors="ignore"),
            error_prefix="Layer 2 non-sim asset violation",
            target_label=rel,
        )
        checked += 1
    agent_host_src = repo_root / "apps/agent-host/src"
    if agent_host_src.is_dir():
        for path in sorted(agent_host_src.rglob("*")):
            if not path.is_file() or path.suffix.lower() not in {".js", ".mjs", ".cjs"}:
                continue
            rel = path.relative_to(repo_root).as_posix()
            _assert_no_forbidden_web_strings(
                path.read_text(encoding="utf-8", errors="ignore"),
                error_prefix="Layer 2 agent-host asset violation",
                target_label=rel,
            )
            checked += 1
    return {"layer": 2, "name": "static_asset_manifest", "ok": True, "files_checked": checked}


def check_layer3_symbol_table(binary_path: Path, expected_arch: str | None = None) -> dict:
    elf_info = inspect_elf_arch_abi(binary_path, expected_arch=expected_arch)
    nm_bin = shutil.which("nm")
    readelf_bin = shutil.which("readelf")
    if not nm_bin and not readelf_bin:
        raise AssertionError("Layer 3 violation: neither 'nm' nor 'readelf' is installed")

    raw_chunks: list[str] = []
    if nm_bin:
        proc = subprocess.run([nm_bin, "-C", str(binary_path)], capture_output=True, text=True, check=False)
        if proc.returncode == 0:
            raw_chunks.append(proc.stdout)
        elif not readelf_bin:
            raise AssertionError(
                f"Layer 3 violation: nm failed (exit={proc.returncode}): {proc.stderr.strip()}"
            )
    if readelf_bin:
        proc = subprocess.run([readelf_bin, "-sW", str(binary_path)], capture_output=True, text=True, check=False)
        if proc.returncode != 0:
            raise AssertionError(
                f"Layer 3 violation: readelf failed (exit={proc.returncode}): {proc.stderr.strip()}"
            )
        raw_chunks.append(proc.stdout)

    combined = "\n".join(raw_chunks)
    if not combined.strip():
        raise AssertionError(f"Layer 3 violation: empty symbol table output for {binary_path}")
    matches = [line.strip() for line in combined.splitlines() if FORBIDDEN_SYMBOL_RE.search(line)]
    if matches:
        raise AssertionError(f"Layer 3 symbol table violation: {matches[:5]}")
    return {
        "layer": 3,
        "name": "symbol_table",
        "ok": True,
        "symbol_lines": len(combined.splitlines()),
        "elf": elf_info,
    }


def _resolve_strip_for_arch(arch: str) -> str:
    host = platform.machine().lower()
    candidates: list[str] = []
    if arch == "aarch64" and host not in {"aarch64", "arm64"}:
        candidates.extend(["aarch64-linux-gnu-strip", "llvm-strip", "strip"])
    elif arch == "x86_64" and host not in {"x86_64", "amd64"}:
        candidates.extend(["x86_64-linux-gnu-strip", "llvm-strip", "strip"])
    else:
        candidates.extend(["strip", "llvm-strip"])
    for tool in candidates:
        found = shutil.which(tool)
        if found:
            return found
    raise AssertionError(
        f"Layer 4 violation: no suitable strip tool found for ELF arch={arch} (tried {candidates})"
    )


def check_layer4_stripped_elf_strings(binary_path: Path, *, strip_binary: bool = True) -> dict:
    if not binary_path.is_file():
        raise AssertionError(f"Layer 4 violation: binary not found: {binary_path}")
    elf_info = inspect_elf_arch_abi(binary_path)
    strings_bin = shutil.which("strings")
    if not strings_bin:
        raise AssertionError("Layer 4 violation: 'strings' tool is required")
    with tempfile.TemporaryDirectory(prefix="ob-strip-") as tmp:
        stripped = Path(tmp) / binary_path.name
        shutil.copy2(binary_path, stripped)
        if strip_binary:
            strip_bin = _resolve_strip_for_arch(elf_info["arch"])
            subprocess.check_call([strip_bin, "--strip-all", str(stripped)])
        strings_out = subprocess.check_output([strings_bin, "-a", str(stripped)], text=True)
        lower = strings_out.lower()
        hits = [pat for pat in FORBIDDEN_ELF_STRINGS if pat.lower() in lower]
        if hits:
            raise AssertionError(f"Layer 4 stripped ELF strings violation: {hits}")
        return {
            "layer": 4,
            "name": "stripped_elf_strings",
            "ok": True,
            "stripped_bytes": stripped.stat().st_size,
        }


def _check_agent_host_member(
    tf: tarfile.TarFile,
    member: tarfile.TarInfo,
    ah_rel: str,
    *,
    expected_arch: str | None,
) -> tuple[bool, tuple[str, str] | None]:
    fobj = tf.extractfile(member)
    if fobj is None:
        raise AssertionError(f"Layer 5 violation: could not extract {member.name}")
    ah_lower = ah_rel.lower()
    checked_source = False
    with fobj:
        if ah_lower.startswith("src/") and ah_lower.endswith((".js", ".mjs", ".cjs")):
            raw = fobj.read()
            _assert_no_forbidden_web_strings(
                raw.decode("utf-8", errors="ignore"),
                error_prefix="Layer 5 agent-host source violation",
                target_label=member.name,
            )
            checked_source = True
            header = raw[:20]
        else:
            header = fobj.read(20)
    if ah_lower.endswith(".node") or header[:4] == b"\x7fELF":
        elf_info = inspect_elf_header(header, member.name, expected_arch=expected_arch)
        return checked_source, (f"agent-host/{ah_rel}", elf_info["arch"])
    return checked_source, None


def _check_archived_binary(
    fobj,
    member_name: str,
    *,
    strip_binary: bool,
    expected_arch: str | None,
) -> str:
    with tempfile.TemporaryDirectory(prefix="ob-arc-") as tmp:
        extracted = Path(tmp) / Path(member_name).name
        with extracted.open("wb") as out_f:
            shutil.copyfileobj(fobj, out_f)
        elf_info = inspect_elf_arch_abi(extracted, expected_arch=expected_arch)
        check_layer4_stripped_elf_strings(extracted, strip_binary=strip_binary)
        return elf_info["arch"]


def check_layer5_release_archive(
    archive_path: Path,
    *,
    strip_binary: bool = True,
    expected_arch: str | None = None,
) -> dict:
    if not archive_path.is_file():
        raise AssertionError(f"Layer 5 violation: release archive not found: {archive_path}")
    regular_members: list[str] = []
    saw_robot_app = False
    verified_archs: dict[str, str] = {}
    agent_host_elf_archs: dict[str, str] = {}
    agent_host_sources_checked = 0
    with tarfile.open(archive_path, "r:gz") as tf:
        for member in tf.getmembers():
            lower_name = member.name.lower()
            for pat in FORBIDDEN_ARCHIVE_PATTERNS:
                if pat in lower_name:
                    raise AssertionError(f"Layer 5 archive member violation: {member.name}")
            if not member.isfile():
                continue
            regular_members.append(member.name)
            ah_rel = _agent_host_rel(member.name)
            if ah_rel is not None:
                checked_src, elf_entry = _check_agent_host_member(
                    tf, member, ah_rel, expected_arch=expected_arch
                )
                if checked_src:
                    agent_host_sources_checked += 1
                if elf_entry is not None:
                    agent_host_elf_archs[elf_entry[0]] = elf_entry[1]
                continue
            matched_bin = next(
                (req for req in REQUIRED_ARCHIVE_BINARIES if member.name.endswith(f"/{req}") or member.name == req),
                None,
            )
            if matched_bin is None:
                continue
            fobj = tf.extractfile(member)
            if fobj is None:
                raise AssertionError(f"Layer 5 violation: could not extract {member.name}")
            with fobj:
                if matched_bin == "bin/robot-app":
                    saw_robot_app = True
                verified_archs[matched_bin] = _check_archived_binary(
                    fobj, member.name, strip_binary=strip_binary, expected_arch=expected_arch
                )
    if not saw_robot_app:
        raise AssertionError("Layer 5 violation: release archive missing bin/robot-app")
    for req_suffix in REQUIRED_ARCHIVE_BINARIES:
        if not any(m.endswith(f"/{req_suffix}") or m == req_suffix for m in regular_members):
            raise AssertionError(
                f"Layer 5 violation: incomplete 4-binary runtime archive missing regular file {req_suffix}"
            )
    for req_notice in ("LICENSE", "THIRD_PARTY_NOTICES"):
        if not any(m.endswith(f"/{req_notice}") or m == req_notice for m in regular_members):
            raise AssertionError(
                f"Layer 5 violation: runtime archive missing regular notice file {req_notice}"
            )
    all_archs = {**verified_archs, **agent_host_elf_archs}
    if len(set(all_archs.values())) != 1:
        raise AssertionError(
            f"Layer 5 violation: mixed ELF architectures in runtime archive: {all_archs}"
        )
    return {
        "layer": 5,
        "name": "release_archive",
        "ok": True,
        "binary_archs": verified_archs,
        "agent_host_elf_archs": agent_host_elf_archs,
        "agent_host_sources_checked": agent_host_sources_checked,
        "members": regular_members,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Mandatory 5-layer zero-simulation-bytes verification gate")
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parents[1],
        help="Path to the onboard repository root",
    )
    parser.add_argument("--binary", type=Path, required=True, help="Path to --no-default-features robot-app ELF")
    parser.add_argument(
        "--archive",
        type=Path,
        required=True,
        help="Mandatory 4-binary onboard-runtime .tar.gz archive (Layer 5)",
    )
    parser.add_argument(
        "--expected-arch",
        choices=("aarch64", "x86_64"),
        default=None,
        help="Optional required target ELF architecture",
    )
    args = parser.parse_args(argv)

    env = os.environ.copy()
    results = [
        check_layer1_cargo_tree(args.repo_root, env),
        check_layer2_static_assets(args.repo_root),
        check_layer3_symbol_table(args.binary, expected_arch=args.expected_arch),
        check_layer4_stripped_elf_strings(args.binary),
        check_layer5_release_archive(args.archive, expected_arch=args.expected_arch),
    ]
    print(json.dumps({"ok": True, "zero_simulation_bytes": True, "layers": results}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
