#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""End-to-end production board deployment CLI (build -> Zero-Sim 5-layer gate -> package -> apply).

Hardware-neutral orchestrator that discovers board daemon binaries, systemd units, and configs
mechanically from the sibling BSP repository (`--bsp-dir`), cross-compiles ARM64 release artifacts,
enforces all 5 layers of `build/verify_zero_sim.py`, packages the verified `onboard-runtime`
archive, and either stages it offline (`--package-only`) or pushes and atomically commits it to a
target board (`ssh://user@host[:port]` or `adb://serial`) via `onboard-deploy seal-release` and
`onboard-deploy apply`.
"""

from __future__ import annotations

import argparse
import dataclasses
import datetime
import json
import os
import shlex
import shutil
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from build import package_runtime, verify_zero_sim
from build.deploy_board_script import build_remote_apply_script

TARGET_TRIPLE = "aarch64-unknown-linux-gnu"
BOARD_TRIAL_MAX_JOINT_ERR_RAD = 0.35
BOARD_TRIAL_GRAVITY_ERR_RAD = 0.35


@dataclasses.dataclass(frozen=True)
class BspBoardSpec:
    board_name: str
    board_dir: Path
    install_script: Path
    hal_unit: str
    hal_bin: str
    hal_user: str
    hal_config_runtime: str
    media_unit: str
    media_bin: str
    media_user: str
    media_config_runtime: str
    topology_runtime: str
    limits_runtime: str
    extra_bins: tuple[str, ...]


@dataclasses.dataclass(frozen=True)
class DeployTarget:
    scheme: str  # "ssh" or "adb"
    host_or_serial: str
    user: str | None = None
    port: int | None = None


def _parse_unit_kv(unit_path: Path) -> dict[str, list[str]]:
    fields: dict[str, list[str]] = {}
    for raw in unit_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith(("#", ";", "[")) or "=" not in line:
            continue
        key, val = line.split("=", 1)
        fields.setdefault(key.strip(), []).append(val.strip())
    return fields


def _extract_exec_bin_and_config(exec_start: str, unit_name: str) -> tuple[str, str]:
    tokens = shlex.split(exec_start)
    if not tokens:
        raise ValueError(f"{unit_name}: empty ExecStart")
    binary = Path(tokens[0].lstrip("-+@!:")).name
    cfg = ""
    for idx, tok in enumerate(tokens):
        if tok == "--config" and idx + 1 < len(tokens):
            cfg = tokens[idx + 1]
            break
    if not binary or not cfg:
        raise ValueError(f"{unit_name}: ExecStart must specify binary and --config <PATH>: {exec_start!r}")
    return binary, cfg


def discover_bsp_board(bsp_dir: Path, board_name: str | None = None) -> BspBoardSpec:
    """Mechanically discover board binaries, users, and config paths from BSP systemd units."""
    boards_root = bsp_dir / "boards"
    if not boards_root.is_dir():
        raise FileNotFoundError(f"BSP boards directory not found: {boards_root}")

    candidates = sorted(
        p for p in boards_root.iterdir()
        if p.is_dir() and (p / "systemd" / "install-bsp-assets.sh").is_file()
    )
    if board_name:
        matches = [p for p in candidates if p.name == board_name]
        if not matches:
            raise FileNotFoundError(f"Board {board_name!r} not found under {boards_root}")
        board_dir = matches[0]
    else:
        if len(candidates) != 1:
            names = [p.name for p in candidates]
            raise ValueError(f"Expected 1 board under {boards_root}, found {names}; pass --board")
        board_dir = candidates[0]

    systemd_dir = board_dir / "systemd"
    hal_info: tuple[str, str, str, str] | None = None
    media_info: tuple[str, str, str, str] | None = None
    for unit_path in sorted(systemd_dir.glob("*.service")):
        kv = _parse_unit_kv(unit_path)
        aliases = set(kv.get("Alias", []))
        if "onboard-hal.service" in aliases:
            binary, cfg = _extract_exec_bin_and_config(kv.get("ExecStart", [""])[0], unit_path.name)
            user = kv.get("User", ["root"])[0]
            hal_info = (unit_path.name, binary, user, cfg)
        if "onboard-media.service" in aliases:
            binary, cfg = _extract_exec_bin_and_config(kv.get("ExecStart", [""])[0], unit_path.name)
            user = kv.get("User", ["root"])[0]
            media_info = (unit_path.name, binary, user, cfg)

    if hal_info is None or media_info is None:
        raise ValueError(
            f"BSP {board_dir} must define systemd units with Alias=onboard-hal.service and Alias=onboard-media.service"
        )

    hal_cfg_local = board_dir / "config" / Path(hal_info[3]).name
    if not hal_cfg_local.is_file():
        raise FileNotFoundError(f"Expected HAL config at {hal_cfg_local}")
    hal_cfg_doc = json.loads(hal_cfg_local.read_text(encoding="utf-8"))
    topology_runtime = str(hal_cfg_doc.get("topology_path", "")).strip()
    limits_runtime = str(hal_cfg_doc.get("limits_path", "")).strip()
    if not topology_runtime or not limits_runtime:
        raise ValueError(f"{hal_cfg_local} must declare topology_path and limits_path")

    # Discover optional maintenance CLI crates under boards/<board>/*-maint.
    extra_bins: list[str] = []
    for sub in sorted(board_dir.iterdir()):
        if sub.is_dir() and sub.name.endswith("-maint") and (sub / "Cargo.toml").is_file():
            extra_bins.append(sub.name)

    return BspBoardSpec(
        board_name=board_dir.name,
        board_dir=board_dir,
        install_script=systemd_dir / "install-bsp-assets.sh",
        hal_unit=hal_info[0],
        hal_bin=hal_info[1],
        hal_user=hal_info[2],
        hal_config_runtime=hal_info[3],
        media_unit=media_info[0],
        media_bin=media_info[1],
        media_user=media_info[2],
        media_config_runtime=media_info[3],
        topology_runtime=topology_runtime,
        limits_runtime=limits_runtime,
        extra_bins=tuple(extra_bins),
    )


def detect_aarch64_toolchain(env: dict[str, str] | None = None) -> dict[str, str]:
    """Resolve installed aarch64 cross-compiler environment variables without hardcoding versions."""
    base = dict(os.environ if env is None else env)
    gcc_candidates = (
        "aarch64-linux-gnu-gcc",
        "aarch64-linux-gnu-gcc-15",
        "aarch64-linux-gnu-gcc-14",
        "aarch64-linux-gnu-gcc-13",
        "aarch64-linux-gnu-gcc-12",
    )
    gcc = next((c for c in gcc_candidates if shutil.which(c)), None)
    if gcc is None:
        raise RuntimeError(f"No aarch64 cross C compiler found in PATH (tried {gcc_candidates})")
    suffix = gcc.removeprefix("aarch64-linux-gnu-gcc")
    gxx = shutil.which(f"aarch64-linux-gnu-g++{suffix}") or shutil.which("aarch64-linux-gnu-g++")
    ar = shutil.which("aarch64-linux-gnu-ar")
    if gxx is None or ar is None:
        raise RuntimeError("Missing aarch64-linux-gnu-g++ or aarch64-linux-gnu-ar in PATH")
    base["CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER"] = gcc
    base["CC_aarch64_unknown_linux_gnu"] = gcc
    base["CXX_aarch64_unknown_linux_gnu"] = gxx
    base["AR_aarch64_unknown_linux_gnu"] = ar
    return base


def parse_target(target_uri: str) -> DeployTarget:
    parsed = urlparse(target_uri)
    if parsed.scheme == "ssh":
        if not parsed.hostname:
            raise ValueError(f"Invalid SSH target (missing host): {target_uri!r}")
        return DeployTarget(
            scheme="ssh",
            host_or_serial=parsed.hostname,
            user=parsed.username,
            port=parsed.port,
        )
    if parsed.scheme == "adb":
        serial = parsed.netloc or parsed.path.lstrip("/")
        if not serial:
            raise ValueError(f"Invalid ADB target (missing serial): {target_uri!r}")
        return DeployTarget(scheme="adb", host_or_serial=serial)
    raise ValueError(f"Unsupported target scheme {parsed.scheme!r}; expected ssh:// or adb://")


def resolve_adb_binary() -> str:
    found = shutil.which("adb")
    if found:
        return found
    local_adb = Path.home() / ".local" / "share" / "android-platform-tools" / "adb"
    if local_adb.is_file() and os.access(local_adb, os.X_OK):
        return str(local_adb)
    raise RuntimeError("adb binary not found in PATH or ~/.local/share/android-platform-tools/adb")


def _load_skill_eval_passed(skills_dir: Path) -> dict[str, bool]:
    """Read per-skill `physical_effect_passed` verdicts from `library-release-*.json` when present."""
    verdicts: dict[str, bool] = {}
    for root in (skills_dir, skills_dir / "skills"):
        if not root.is_dir():
            continue
        for rel_path in sorted(root.glob("library-release-*.json")):
            if not rel_path.is_file():
                continue
            doc = json.loads(rel_path.read_text(encoding="utf-8"))
            for item in doc.get("skills", []):
                if not isinstance(item, dict):
                    continue
                sid = item.get("skill_id")
                passed = item.get("physical_effect_passed")
                if isinstance(sid, str) and isinstance(passed, bool):
                    verdicts[sid] = passed
    return verdicts


def build_board_trial_manifest(
    skills_dir: Path,
    output_path: Path,
    *,
    include_safety_reflex: bool = False,
    allow_unverified_skills: tuple[str, ...] | list[str] = (),
) -> dict[str, Any]:
    """Project an explicit operator-opted board-trial control-manifest.json without hardcoding names.

    Only skills that passed formal evaluation (`physical_effect_passed != False`) are included by
    default; any formally failing skill requires explicit per-skill opt-in via
    `allow_unverified_skills`.
    """
    src_path = skills_dir / "control-manifest.json"
    if not src_path.is_file():
        src_path = skills_dir / "skills" / "control-manifest.json"
    if not src_path.is_file():
        raise FileNotFoundError(f"control-manifest.json not found under {skills_dir}")

    doc = json.loads(src_path.read_text(encoding="utf-8"))
    eval_passed = _load_skill_eval_passed(skills_dir)
    raw_policies = doc.get("policies", [])
    known_ids = {str(p.get("policy_id", "")) for p in raw_policies if isinstance(p, dict)}
    allow_unverified = set(allow_unverified_skills)
    unknown_opt_ins = sorted(allow_unverified - known_ids)
    if unknown_opt_ins:
        raise ValueError(
            f"--allow-unverified-skill references unknown policy_id(s): {unknown_opt_ins}"
        )

    out_policies: list[dict[str, Any]] = []
    for raw in raw_policies:
        if raw.get("safety_reflex") and not include_safety_reflex:
            continue
        pid = str(raw.get("policy_id", ""))
        passed_flag = eval_passed.get(pid, raw.get("physical_effect_passed"))
        if passed_flag is False and pid not in allow_unverified:
            continue
        item = dict(raw)
        item["board_motion_allowed"] = True
        if item.get("channels") and isinstance(item.get("entry_gate"), dict):
            eg = dict(item["entry_gate"])
            eg["max_joint_error_rad"] = BOARD_TRIAL_MAX_JOINT_ERR_RAD
            eg["gravity_error_rad"] = BOARD_TRIAL_GRAVITY_ERR_RAD
            eg.pop("angular_speed_rad_per_s", None)
            item["entry_gate"] = eg
        out_policies.append(item)

    projected = {
        "approval_digest_sha256": doc["approval_digest_sha256"],
        "catalog_generation": doc["catalog_generation"],
        "policies": out_policies,
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(projected, indent=2) + "\n", encoding="utf-8")
    return projected


def cross_compile_all(
    *,
    bsp_dir: Path,
    bsp_spec: BspBoardSpec,
    rc_dir: Path,
    onboard_dir: Path,
    env: dict[str, str],
    offline: bool = False,
) -> dict[str, Path]:
    """Cross-compile all real-robot ARM64 release binaries across BSP, RC, and Onboard."""
    lock_flags = ["--locked", "--offline"] if offline else ["--locked"]
    bsp_bins = [bsp_spec.hal_bin, bsp_spec.media_bin, *bsp_spec.extra_bins]
    bsp_cmd = ["cargo", "build", "--release", *lock_flags, "--target", TARGET_TRIPLE]
    for b in bsp_bins:
        bsp_cmd.extend(["--bin", b])
    subprocess.check_call(bsp_cmd, cwd=bsp_dir, env=env)

    subprocess.check_call(
        ["cargo", "build", "--release", *lock_flags, "--target", TARGET_TRIPLE, "--bin", "robot-core"],
        cwd=rc_dir,
        env=env,
    )
    subprocess.check_call(
        [
            "cargo", "build", "--release", *lock_flags, "--target", TARGET_TRIPLE,
            "--no-default-features", "-p", "onboard-robot-app", "--bin", "robot-app",
        ],
        cwd=onboard_dir,
        env=env,
    )
    subprocess.check_call(
        [
            "cargo", "build", "--release", *lock_flags, "--target", TARGET_TRIPLE,
            "-p", "onboard-realtime-relay", "--bin", "onboard-realtime-relay",
            "-p", "onboard-deploy", "--bin", "onboard-deploy",
        ],
        cwd=onboard_dir,
        env=env,
    )
    return resolve_compiled_binaries(bsp_dir=bsp_dir, bsp_spec=bsp_spec, rc_dir=rc_dir, onboard_dir=onboard_dir)


def resolve_compiled_binaries(
    *,
    bsp_dir: Path,
    bsp_spec: BspBoardSpec,
    rc_dir: Path,
    onboard_dir: Path,
) -> dict[str, Path]:
    bsp_out = bsp_dir / "target" / TARGET_TRIPLE / "release"
    rc_out = rc_dir / "target" / TARGET_TRIPLE / "release"
    ob_out = onboard_dir / "target" / TARGET_TRIPLE / "release"
    bins: dict[str, Path] = {
        bsp_spec.hal_bin: bsp_out / bsp_spec.hal_bin,
        bsp_spec.media_bin: bsp_out / bsp_spec.media_bin,
        "robot-core": rc_out / "robot-core",
        "robot-app": ob_out / "robot-app",
        "onboard-realtime-relay": ob_out / "onboard-realtime-relay",
        "onboard-deploy": ob_out / "onboard-deploy",
    }
    for extra in bsp_spec.extra_bins:
        bins[extra] = bsp_out / extra
    missing = [f"{k} ({v})" for k, v in bins.items() if not v.is_file()]
    if missing:
        raise FileNotFoundError(f"Missing compiled ARM64 binaries: {', '.join(missing)}")
    return bins


def package_and_verify_release(
    *,
    onboard_dir: Path,
    binaries: dict[str, Path],
    output_archive: Path,
    env: dict[str, str],
    agent_host_dir: Path | None = None,
) -> dict[str, Any]:
    """Package the 4-binary runtime archive and enforce all 5 Zero-Sim + ELF arch/ABI layers."""
    runtime_bins = {name: binaries[name] for name in package_runtime.REQUIRED_RUNTIME_BINARIES}
    package_runtime.package_runtime_archive(
        output_archive,
        runtime_bins,
        onboard_dir / "LICENSE",
        systemd_dir=onboard_dir / "deploy" / "systemd",
        agent_host_dir=agent_host_dir,
    )
    layers = [
        verify_zero_sim.check_layer1_cargo_tree(onboard_dir, env),
        verify_zero_sim.check_layer2_static_assets(onboard_dir),
        verify_zero_sim.check_layer3_symbol_table(binaries["robot-app"], expected_arch="aarch64"),
        verify_zero_sim.check_layer4_stripped_elf_strings(binaries["robot-app"]),
        verify_zero_sim.check_layer5_release_archive(output_archive, expected_arch="aarch64"),
    ]
    return {"ok": True, "zero_simulation_bytes": True, "layers": layers}


def _create_dir_tar(src_dir: Path, dst_tar: Path) -> None:
    with tarfile.open(dst_tar, "w") as tf:
        for item in sorted(src_dir.iterdir(), key=lambda p: p.name):
            tf.add(item, arcname=item.name)


def _create_board_staging_bundle(
    *,
    runtime_archive: Path,
    bsp_spec: BspBoardSpec,
    binaries: dict[str, Path],
    skills_dir: Path,
    description_dir: Path | None,
    trial_manifest: Path | None,
    apply_script: str,
    dst_tar_gz: Path,
) -> None:
    with tempfile.TemporaryDirectory(prefix="ob-board-stage-") as td:
        stage = Path(td)
        shutil.copy2(runtime_archive, stage / "onboard-runtime.tar.gz")
        bsp_bin_dir = stage / "bsp-bin"
        bsp_bin_dir.mkdir()
        for b in (bsp_spec.hal_bin, bsp_spec.media_bin, *bsp_spec.extra_bins):
            shutil.copy2(binaries[b], bsp_bin_dir / b)

        bsp_assets_dir = stage / "bsp"
        shutil.copytree(bsp_spec.board_dir / "systemd", bsp_assets_dir / "systemd")
        shutil.copytree(bsp_spec.board_dir / "config", bsp_assets_dir / "config")
        shutil.copy2(bsp_spec.board_dir / "topology.json", bsp_assets_dir / "topology.json")

        _create_dir_tar(skills_dir, stage / "skills.tar")
        if description_dir is not None:
            _create_dir_tar(description_dir, stage / "description.tar")
        if trial_manifest is not None:
            shutil.copy2(trial_manifest, stage / "board-control-manifest.json")
        script_path = stage / "apply.sh"
        script_path.write_text(apply_script, encoding="utf-8")
        script_path.chmod(0o755)

        with tarfile.open(dst_tar_gz, "w:gz") as tf:
            for item in sorted(stage.rglob("*")):
                tf.add(item, arcname=item.relative_to(stage).as_posix(), recursive=False)


_ADB_EXIT_SENTINEL = "__ONBOARD_ADB_RC__="


def _parse_adb_exit_code(output: str) -> int | None:
    for line in reversed(output.splitlines()):
        stripped = line.strip()
        if stripped.startswith(_ADB_EXIT_SENTINEL):
            raw = stripped[len(_ADB_EXIT_SENTINEL):].strip()
            if raw.isdigit():
                return int(raw)
    return None


def _push_and_apply_remote(target: DeployTarget, bundle_tar_gz: Path) -> None:
    remote_tar = "/tmp/onboard-deploy-bundle.tar.gz"
    remote_cmd = (
        "rm -rf /tmp/onboard-deploy-stage && mkdir -p /tmp/onboard-deploy-stage && "
        f"tar -xzf {remote_tar} -C /tmp/onboard-deploy-stage && rm -f {remote_tar} && "
        "chmod +x /tmp/onboard-deploy-stage/apply.sh && /tmp/onboard-deploy-stage/apply.sh"
    )
    if target.scheme == "ssh":
        dest = f"{target.user}@{target.host_or_serial}" if target.user else target.host_or_serial
        scp_cmd = ["scp", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]
        ssh_cmd = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10"]
        if target.port is not None:
            scp_cmd.extend(["-P", str(target.port)])
            ssh_cmd.extend(["-p", str(target.port)])
        subprocess.check_call([*scp_cmd, str(bundle_tar_gz), f"{dest}:{remote_tar}"])
        subprocess.check_call([*ssh_cmd, dest, f"sudo -n bash -c {shlex.quote(remote_cmd)}"])
    elif target.scheme == "adb":
        adb = resolve_adb_binary()
        base = [adb, "-s", target.host_or_serial]
        subprocess.check_call([*base, "push", str(bundle_tar_gz), remote_tar])
        wrapped = f"({remote_cmd}); rc=$?; printf '\\n{_ADB_EXIT_SENTINEL}%d\\n' \"$rc\""
        proc = subprocess.run(
            [*base, "shell", wrapped],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            check=False,
        )
        if proc.stdout:
            sys.stdout.write(proc.stdout)
            sys.stdout.flush()
        rc = _parse_adb_exit_code(proc.stdout or "")
        if proc.returncode != 0 or rc != 0:
            raise RuntimeError(
                f"Remote ADB deployment failed (adb_rc={proc.returncode}, remote_rc={rc})"
            )
    else:
        raise ValueError(f"Unsupported transport scheme: {target.scheme}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="One-command production ARM64 build, 5-layer Zero-Sim gate, package, and atomic board deploy"
    )
    parser.add_argument(
        "--workspace-root",
        type=Path,
        default=_REPO_ROOT.parent,
        help="Parent workspace directory containing sibling BSP and onboard-robot-control repos",
    )
    parser.add_argument(
        "--bsp-dir",
        type=Path,
        default=None,
        help="Path to board support package (BSP) repository (or set ONBOARD_BSP_DIR)",
    )
    parser.add_argument(
        "--rc-dir",
        type=Path,
        default=None,
        help="Path to sibling onboard-robot-control repository (default: <workspace-root>/onboard-robot-control)",
    )
    parser.add_argument("--board", default=None, help="Board directory name under <bsp-dir>/boards/")
    parser.add_argument("--skills-dir", type=Path, required=True, help="Verified skill catalog directory")
    parser.add_argument("--description-dir", type=Path, default=None, help="Optional CAD robot-preview.json directory")
    parser.add_argument(
        "--agent-host-dir",
        type=Path,
        default=None,
        help="Optional self-contained offline ARM64 agent-host directory to bundle into the runtime archive",
    )
    parser.add_argument("--target", default=None, help="Target board URI: ssh://user@host[:port] or adb://serial")
    parser.add_argument("--package-only", action="store_true", help="Build, verify, and stage locally without pushing")
    parser.add_argument("--output-dir", type=Path, default=None, help="Output directory for --package-only")
    parser.add_argument("--bootstrap", action="store_true", help="Install BSP + systemd + sysusers + disable legacy units")
    parser.add_argument(
        "--board-trial",
        action="store_true",
        help="Project board-trial manifest (formally passing non-reflex skills enabled)",
    )
    parser.add_argument("--include-safety-reflex", action="store_true", help="Include safety_reflex policies in --board-trial")
    parser.add_argument(
        "--allow-unverified-skill",
        action="append",
        default=[],
        help="Explicitly opt a single formally-failing/unverified skill into --board-trial (repeatable)",
    )
    parser.add_argument(
        "--ort-library-path",
        default="/opt/onboard/lib/libonnxruntime.so",
        help="Runtime path to libonnxruntime.so on the target board",
    )
    parser.add_argument("--disable-service", action="append", default=[], help="Legacy systemd unit(s) to disable during --bootstrap")
    parser.add_argument("--skip-build", action="store_true", help="Reuse existing ARM64 release binaries")
    parser.add_argument("--offline", action="store_true", help="Pass --offline alongside --locked to Cargo cross-compiles")
    parser.add_argument("--dry-run", action="store_true", help="Validate and seal on board without mutating live services")
    args = parser.parse_args(argv)

    if not args.package_only and not args.target:
        parser.error("Either --target <ssh://...|adb://...> or --package-only is required")
    if args.package_only and args.output_dir is None:
        parser.error("--package-only requires --output-dir <DIR>")
    if args.allow_unverified_skill and not args.board_trial:
        parser.error("--allow-unverified-skill requires --board-trial")
    if not args.skills_dir.is_dir():
        raise SystemExit(f"skills-dir not found: {args.skills_dir}")

    if args.agent_host_dir is not None and not args.agent_host_dir.is_dir():
        raise SystemExit(f"agent-host-dir not found: {args.agent_host_dir}")

    bsp_env = os.environ.get("ONBOARD_BSP_DIR", "").strip()
    if args.bsp_dir is not None:
        bsp_dir = args.bsp_dir.resolve()
    elif bsp_env:
        bsp_dir = Path(bsp_env).resolve()
    else:
        parser.error("BSP directory required: pass --bsp-dir <PATH> or set ONBOARD_BSP_DIR")
    rc_dir = (args.rc_dir or (args.workspace_root / "onboard-robot-control")).resolve()
    onboard_dir = _REPO_ROOT.resolve()
    bsp_spec = discover_bsp_board(bsp_dir, args.board)
    version = package_runtime.resolve_workspace_version(onboard_dir)
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    release_id = f"onboard-{version}-{stamp}"

    env = dict(os.environ)
    if args.skip_build:
        binaries = resolve_compiled_binaries(bsp_dir=bsp_dir, bsp_spec=bsp_spec, rc_dir=rc_dir, onboard_dir=onboard_dir)
    else:
        env = detect_aarch64_toolchain(env)
        binaries = cross_compile_all(
            bsp_dir=bsp_dir,
            bsp_spec=bsp_spec,
            rc_dir=rc_dir,
            onboard_dir=onboard_dir,
            env=env,
            offline=args.offline,
        )

    with tempfile.TemporaryDirectory(prefix="ob-deploy-") as td:
        work = Path(td)
        runtime_archive = work / f"onboard-runtime-{version}.tar.gz"
        zero_sim_report = package_and_verify_release(
            onboard_dir=onboard_dir,
            binaries=binaries,
            output_archive=runtime_archive,
            env=env,
            agent_host_dir=args.agent_host_dir.resolve() if args.agent_host_dir is not None else None,
        )
        allow_unverified_skills = tuple(args.allow_unverified_skill)
        trial_manifest: Path | None = None
        if args.board_trial:
            trial_manifest = work / "board-control-manifest.json"
            build_board_trial_manifest(
                args.skills_dir,
                trial_manifest,
                include_safety_reflex=args.include_safety_reflex,
                allow_unverified_skills=allow_unverified_skills,
            )

        disable_services = tuple(args.disable_service)
        apply_script = build_remote_apply_script(
            bsp_spec=bsp_spec,
            release_id=release_id,
            bootstrap=args.bootstrap,
            dry_run=args.dry_run,
            has_trial_manifest=trial_manifest is not None,
            has_description=args.description_dir is not None,
            ort_library_path=args.ort_library_path,
            disable_services=disable_services,
            allow_unverified_skills=allow_unverified_skills,
        )
        bundle_tar = work / f"{release_id}-board-bundle.tar.gz"
        _create_board_staging_bundle(
            runtime_archive=runtime_archive,
            bsp_spec=bsp_spec,
            binaries=binaries,
            skills_dir=args.skills_dir,
            description_dir=args.description_dir,
            trial_manifest=trial_manifest,
            apply_script=apply_script,
            dst_tar_gz=bundle_tar,
        )

        if args.package_only:
            out_dir = args.output_dir.resolve()
            out_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(runtime_archive, out_dir / runtime_archive.name)
            shutil.copy2(bundle_tar, out_dir / bundle_tar.name)
            summary = {
                "ok": True,
                "mode": "package_only",
                "board": bsp_spec.board_name,
                "release_id": release_id,
                "runtime_archive": str(out_dir / runtime_archive.name),
                "board_bundle": str(out_dir / bundle_tar.name),
                "zero_sim": zero_sim_report,
            }
            print(json.dumps(summary, indent=2))
            return 0

        target = parse_target(args.target)
        _push_and_apply_remote(target, bundle_tar)
        print(
            json.dumps(
                {
                    "ok": True,
                    "mode": "dry_run" if args.dry_run else "deployed",
                    "target": args.target,
                    "board": bsp_spec.board_name,
                    "release_id": release_id,
                    "zero_sim_layers": len(zero_sim_report.get("layers", [])),
                },
                indent=2,
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
