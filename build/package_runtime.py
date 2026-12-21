#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Package the complete 4-binary hardware-neutral `onboard-runtime` v0.6.0 release archive.

Includes strictly the 4 real-robot runtime binaries + tracked systemd units:
  - `robot-core`
  - `robot-app` (compiled `--no-default-features`, 0 simulation bytes, embedded `onboard-skill-sdk`)
  - `onboard-realtime-relay`
  - `onboard-deploy`

Excludes dev-only CLIs (`skill-pack`) and forbids ALL simulation/legacy binaries.
"""

from __future__ import annotations

import argparse
import hashlib
import sys
import tarfile
import tempfile
from pathlib import Path

if sys.version_info < (3, 11):
    raise SystemExit(
        f"package_runtime.py requires Python 3.11+, got {sys.version_info.major}.{sys.version_info.minor}"
    )

import tomllib

REQUIRED_RUNTIME_BINARIES: tuple[str, ...] = (
    "robot-core",
    "robot-app",
    "onboard-realtime-relay",
    "onboard-deploy",
)

SIM_DAEMON_BINARIES: tuple[str, ...] = (
    "sim-hald",
    "sim-mediad",
    "sim-launch",
)

FORBIDDEN_RUNTIME_BINARIES_ORDERED: tuple[str, ...] = (
    *SIM_DAEMON_BINARIES,
    "skill-runtime",
    "onboard-task",
    "skill-pack",
)

FORBIDDEN_RUNTIME_BINARIES: frozenset[str] = frozenset(FORBIDDEN_RUNTIME_BINARIES_ORDERED)

REQUIRED_SYSTEMD_FILES: tuple[str, ...] = (
    "onboard-sysusers.conf",
    "onboard-deploy-verify.service",
    "robot-core.service",
    "robot-app.service",
    "onboard-realtime-relay.service",
    "onboard-agent-host.service",
)


def resolve_workspace_version(repo_root: Path | None = None) -> str:
    """Read authoritative workspace version from root `Cargo.toml`."""
    root = repo_root if repo_root is not None else Path(__file__).resolve().parents[1]
    cargo_toml = root / "Cargo.toml"
    doc = tomllib.loads(cargo_toml.read_text(encoding="utf-8"))
    version = doc.get("workspace", {}).get("package", {}).get("version")
    if not isinstance(version, str) or not version.strip():
        raise ValueError(f"missing [workspace.package].version in {cargo_toml}")
    return version.strip()


def package_runtime_archive(
    output_tar_gz: Path,
    binaries: dict[str, Path],
    license_path: Path,
    version: str | None = None,
    systemd_dir: Path | None = None,
    agent_host_dir: Path | None = None,
    active_release: Path | None = None,
) -> Path:
    resolved_version = version if version is not None else resolve_workspace_version()
    missing_bins = [name for name in REQUIRED_RUNTIME_BINARIES if name not in binaries]
    if missing_bins:
        raise ValueError(f"incomplete runtime package: missing required binaries {missing_bins}")
    forbidden_bins = sorted(FORBIDDEN_RUNTIME_BINARIES.intersection(binaries))
    if forbidden_bins:
        raise ValueError(f"forbidden dev/sim binaries in runtime package: {forbidden_bins}")

    output_tar_gz.parent.mkdir(parents=True, exist_ok=True)
    prefix = f"onboard-runtime-{resolved_version}"
    checksums: list[str] = []

    with tempfile.TemporaryDirectory(prefix="ob-pkg-") as tmp:
        stage = Path(tmp) / prefix
        bin_dir = stage / "bin"
        bin_dir.mkdir(parents=True)
        for name, src in sorted(binaries.items()):
            if not src.is_file():
                raise ValueError(f"binary not found: {src}")
            raw = src.read_bytes()
            dst = bin_dir / name
            dst.write_bytes(raw)
            dst.chmod(0o755)
            checksums.append(f"{hashlib.sha256(raw).hexdigest()}  bin/{name}")
        if systemd_dir is not None:
            if not systemd_dir.is_dir():
                raise ValueError(f"systemd directory not found: {systemd_dir}")
            missing_units = [u for u in REQUIRED_SYSTEMD_FILES if not (systemd_dir / u).is_file()]
            if missing_units:
                raise ValueError(f"missing required systemd files: {missing_units}")
            unit_dst_dir = stage / "systemd"
            unit_dst_dir.mkdir(parents=True)
            for unit_src in sorted(systemd_dir.iterdir(), key=lambda p: p.name):
                if unit_src.is_file() and not unit_src.name.startswith("."):
                    raw = unit_src.read_bytes()
                    dst = unit_dst_dir / unit_src.name
                    dst.write_bytes(raw)
                    dst.chmod(0o644)
                    checksums.append(f"{hashlib.sha256(raw).hexdigest()}  systemd/{unit_src.name}")
        if agent_host_dir is not None:
            if not agent_host_dir.is_dir():
                raise ValueError(f"agent-host directory not found: {agent_host_dir}")
            ah_dst_root = stage / "agent-host"
            for src_item in sorted(agent_host_dir.rglob("*")):
                rel_item = src_item.relative_to(agent_host_dir)
                if any(part in {".git", "test", "__pycache__"} for part in rel_item.parts):
                    continue
                if src_item.is_symlink() or not src_item.is_file():
                    continue
                raw = src_item.read_bytes()
                dst = ah_dst_root / rel_item
                dst.parent.mkdir(parents=True, exist_ok=True)
                dst.write_bytes(raw)
                mode = src_item.stat().st_mode & 0o777
                dst.chmod(0o755 if (mode & 0o111) else 0o644)
                checksums.append(f"{hashlib.sha256(raw).hexdigest()}  agent-host/{rel_item.as_posix()}")
        if active_release is not None:
            if active_release.is_symlink() or not active_release.is_file():
                raise ValueError(f"active-release.bin must be a regular file: {active_release}")
            rel_bytes = active_release.read_bytes()
            dst = stage / "active-release.bin"
            dst.write_bytes(rel_bytes)
            dst.chmod(0o644)
            checksums.append(f"{hashlib.sha256(rel_bytes).hexdigest()}  active-release.bin")
        lic_bytes = license_path.read_bytes()
        (stage / "LICENSE").write_bytes(lic_bytes)
        (stage / "LICENSE").chmod(0o644)
        checksums.append(f"{hashlib.sha256(lic_bytes).hexdigest()}  LICENSE")
        three_lic = license_path.parent / "apps" / "robot-app" / "web" / "vendor" / "three" / "LICENSE"
        if three_lic.is_file():
            notices_text = (
                "Third-Party Notices (Onboard Runtime)\n"
                "=====================================\n\n"
                "This runtime package embeds Three.js 0.174.0 (three.module.min.js, OrbitControls.js)\n"
                "inside `bin/robot-app`, redistributed under the MIT License:\n\n"
                + three_lic.read_text(encoding="utf-8").strip()
                + "\n"
            )
            notices_bytes = notices_text.encode("utf-8")
            (stage / "THIRD_PARTY_NOTICES").write_bytes(notices_bytes)
            (stage / "THIRD_PARTY_NOTICES").chmod(0o644)
            checksums.append(f"{hashlib.sha256(notices_bytes).hexdigest()}  THIRD_PARTY_NOTICES")
        (stage / "SHA256SUMS").write_text("\n".join(checksums) + "\n", encoding="utf-8")

        with tarfile.open(output_tar_gz, "w:gz") as tf:
            for item in sorted(stage.rglob("*")):
                arcname = f"{prefix}/{item.relative_to(stage).as_posix()}"
                tf.add(item, arcname=arcname, recursive=False)
    return output_tar_gz


def resolve_required_binaries(search_dirs: list[Path]) -> dict[str, Path]:
    found: dict[str, Path] = {}
    for name in REQUIRED_RUNTIME_BINARIES:
        for d in search_dirs:
            candidate = d / name
            if candidate.is_file():
                found[name] = candidate
                break
    return found


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Package onboard-runtime 4-binary release archive")
    parser.add_argument("--output", type=Path, required=True, help="Output .tar.gz release archive path")
    parser.add_argument("--bin-dir", type=Path, required=True, help="Primary directory containing compiled runtime binaries")
    parser.add_argument(
        "--extra-bin-dir",
        type=Path,
        action="append",
        default=[],
        help="Additional binary search directory (e.g. onboard-robot-control release dir)",
    )
    parser.add_argument(
        "--license",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "LICENSE",
        help="Path to LICENSE file to include in the archive",
    )
    parser.add_argument(
        "--systemd-dir",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "deploy" / "systemd",
        help="Directory containing tracked systemd unit and sysusers files",
    )
    parser.add_argument(
        "--agent-host-dir",
        type=Path,
        default=None,
        help="Optional self-contained offline ARM64 agent-host directory to bundle into the archive",
    )
    parser.add_argument(
        "--active-release",
        type=Path,
        default=None,
        help="Optional sealed active-release.bin to embed in the release archive and SHA256SUMS",
    )
    parser.add_argument(
        "--version",
        default=None,
        help="Override release version string (default: workspace Cargo.toml version)",
    )
    args = parser.parse_args(argv)

    bins = resolve_required_binaries([args.bin_dir, *args.extra_bin_dir])
    missing = [name for name in REQUIRED_RUNTIME_BINARIES if name not in bins]
    if missing:
        raise SystemExit(
            f"Missing required real-robot runtime binaries ({', '.join(missing)}); "
            "all 4 binaries (robot-core, robot-app, onboard-realtime-relay, onboard-deploy) are mandatory"
        )
    package_runtime_archive(
        args.output,
        bins,
        args.license,
        version=args.version,
        systemd_dir=args.systemd_dir,
        agent_host_dir=args.agent_host_dir,
        active_release=args.active_release,
    )
    print(f"Packaged {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
