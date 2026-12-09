# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Simulation Profile loading, overlay inheritance, validation, and payload staging."""

from copy import deepcopy
import json
import os
from pathlib import Path
import re
import stat
import sys

from build.integrity import read_sha256sums, sha256_bytes
from build.locked_json import json_object


DEFAULT_POSE_FALLBACK = "default"
POSE_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]*$")
SCENE_MEMBER = Path("scene/scene.json")
RELAY_MEMBER = "bin/onboard-realtime-relay"


def write_json(path: Path, value: object) -> Path:
    path.write_text(json.dumps(value, indent=2) + "\n")
    return path


def duration_ns(duration: dict[str, int]) -> int:
    return duration["secs"] * 1_000_000_000 + duration["nanos"]


def milliseconds(value: object) -> float:
    if type(value) is not int or value <= 0:
        raise ValueError("A launch timeout must be positive")
    return value / 1000


def address(port: object) -> str:
    if type(port) is not int or not 0 < port < 65536:
        raise ValueError("A simulation listener requires a fixed TCP port")
    return f"127.0.0.1:{port}"


def merge_profile_overlay(base: dict, overlay: dict) -> dict:
    if not isinstance(base, dict) or not isinstance(overlay, dict):
        raise ValueError("Simulation Profile overlay must be a JSON object")
    if "extends" in base:
        raise ValueError("Simulation Profile inheritance cannot chain multiple base profiles")
    merged = deepcopy(base)
    for key, value in overlay.items():
        if key == "extends":
            continue
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = merge_profile_overlay(merged[key], value)
        else:
            merged[key] = deepcopy(value)
    return merged


def resolve_extends_path(extends: object, directory: Path) -> tuple[Path, Path]:
    if not isinstance(extends, str) or not extends:
        raise ValueError("Simulation Profile extends must name a relative base profile")
    relative = Path(extends)
    if relative.is_absolute() or not relative.parts or ".." in relative.parts or "\\" in extends:
        raise ValueError("Simulation Profile extends must stay within the Profile root")
    candidate = (directory / relative).resolve(strict=True)
    if not candidate.is_relative_to(directory):
        raise ValueError("Simulation Profile extends resolves outside the Profile root")
    return relative, candidate


def default_pose_name(base_profile: Path) -> str:
    try:
        profile = json.loads(base_profile.read_bytes().decode("utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError):
        return DEFAULT_POSE_FALLBACK
    name = profile.get("pose_name") if isinstance(profile, dict) else None
    if isinstance(name, str) and POSE_NAME.fullmatch(name):
        return name
    return DEFAULT_POSE_FALLBACK


def available_poses(root: Path) -> list[str]:
    poses = set()
    base = root / "profile.json"
    if base.is_file():
        poses.add(default_pose_name(base))
    directory = root / "payload" / "start-profiles"
    if directory.is_dir():
        for entry in directory.iterdir():
            if entry.is_dir() and not entry.is_symlink() and (entry / "profile.json").is_file():
                poses.add(entry.name)
    return sorted(poses)


def resolve_pose_profile(base_profile: Path, pose: object) -> Path:
    if not isinstance(pose, str) or not POSE_NAME.fullmatch(pose):
        raise ValueError(f"Invalid start pose name: {pose}")
    if base_profile.is_file() and pose == default_pose_name(base_profile):
        return base_profile
    root = base_profile.parent
    candidate = root / "payload" / "start-profiles" / pose / "profile.json"
    if not candidate.is_file():
        poses = available_poses(root)
        available = ", ".join(poses) if poses else "none"
        raise ValueError(f"Unknown start pose '{pose}'; available poses: {available}")
    return candidate


def require_deployment_voice(profile: dict) -> None:
    if "realtime" in profile or "realtime_relay" in profile.get("executables", {}):
        raise ValueError("Configure Voice with --voice-config; the relay belongs to the release")


def validate_skill_profile(skill: object) -> None:
    if not isinstance(skill, dict):
        raise ValueError("Invalid simulation Skill configuration")
    if {"bounded_simulation", "bounded_motion_window"} & skill.keys():
        raise ValueError("The Simulation Profile cannot supply a bounded motion authorization")
    if any("locomotion_session" in method for method in skill.get("task_methods", ())):
        raise ValueError("Simulation Task methods must use independent motion actions")


def resolve_profile_paths(
    profile: dict,
    directory: Path,
    *,
    allow_unavailable_skill: bool = False,
    prepare_request: bool = False,
) -> dict:
    skill = profile.get("skill")
    if skill is None and "operator_joint" not in profile:
        raise ValueError("The simulation Profile requires a Skill configuration or single-motor control")

    def resolve(value):
        path = Path(value)
        if path.is_absolute():
            return value
        if not path.parts or ".." in path.parts:
            raise ValueError("Invalid Profile-relative path")
        resolved = (directory / path).resolve()
        if not resolved.is_relative_to(directory):
            raise ValueError("Profile-relative path resolves outside the Profile directory")
        return str(resolved)

    require_deployment_voice(profile)
    executable_paths = profile["executables"]
    profile["executables"] = {name: resolve(value) for name, value in executable_paths.items() if name != "skill"}
    profile["payload"]["directory"] = resolve(profile["payload"]["directory"])
    for field in ("runtime_directory", "state_directory"):
        profile[field] = resolve(profile[field])
    if skill is not None:
        try:
            validate_skill_profile(skill)
            library = skill["library"]
            if not prepare_request:
                library["manifest"] = resolve(library["manifest"])
            for entry in library["entries"]:
                entry["artifact"] = resolve(entry["artifact"])
                if not prepare_request:
                    entry["verification"] = resolve(entry["verification"])
            profile["executables"]["skill"] = resolve(executable_paths["skill"])
        except (KeyError, TypeError, ValueError, OSError, RuntimeError) as error:
            if not allow_unavailable_skill or "operator_joint" not in profile:
                raise
            profile.pop("skill")
            print(f"Skill Runtime unavailable: {error}", file=sys.stderr, flush=True)
    return profile


def load_profile_document(
    path: Path,
    *,
    checkout: Path,
    packaged: bool,
    packaged_sums: dict[str, str] | None = None,
    require_checksum: bool = False,
    _depth: int = 0,
    _visited: frozenset[Path] = frozenset(),
) -> tuple[dict, Path]:
    requested = Path(os.path.abspath(path))
    expected = None
    member = None
    if packaged and (
        (
            requested.parts[-4:-2] == ("payload", "start-profiles")
            and requested.name == "profile.json"
            and requested.parents[3].resolve() == checkout
        )
        or (requested.name == "profile.json" and requested.parent.resolve() == checkout)
    ):
        # Resolve installation aliases without following links within the profile member.
        member = (
            Path(*requested.parts[-4:])
            if requested.parts[-4:-2] == ("payload", "start-profiles")
            else Path("profile.json")
        )
        if packaged_sums is None:
            packaged_sums = read_sha256sums(checkout / "SHA256SUMS")
        expected = packaged_sums.get(member.as_posix())
    if require_checksum and expected is None:
        raise ValueError("Bundled Simulation Profile is missing from SHA256SUMS")
    resolved = path.resolve(strict=True)
    if resolved in _visited:
        raise ValueError("Simulation Profile inheritance cycle detected")
    if expected is not None and resolved != checkout / member:
        raise ValueError("Bundled Simulation Profile cannot use a symbolic link")
    data = resolved.read_bytes()
    if expected is not None and expected != sha256_bytes(data):
        raise ValueError("Bundled Simulation Profile SHA-256 differs")
    profile = json_object(data)
    base_dir = checkout if expected is not None else resolved.parent
    if "extends" in profile:
        if _depth >= 1:
            raise ValueError("Simulation Profile inheritance cannot chain multiple base profiles")
        require_deployment_voice(profile)
        relative, base_path = resolve_extends_path(profile["extends"], base_dir)
        if expected is not None:
            if (checkout / relative).is_symlink() or base_path != checkout / relative:
                raise ValueError("Bundled Simulation Profile base cannot use a symbolic link")
        base_profile, _ = load_profile_document(
            base_path,
            checkout=checkout,
            packaged=packaged,
            packaged_sums=packaged_sums,
            require_checksum=expected is not None,
            _depth=_depth + 1,
            _visited=_visited | {resolved},
        )
        profile = merge_profile_overlay(base_profile, profile)
    return profile, base_dir


def desktop_browser(profile: dict) -> list[str] | None:
    if "browser" not in profile:
        return None
    command = profile["browser"]
    if (
        not isinstance(command, list)
        or not command
        or any(not isinstance(arg, str) or not arg or "\0" in arg for arg in command)
        or not Path(command[0]).is_absolute()
    ):
        raise ValueError("The Simulation Profile requires an absolute desktop browser command")
    return command


def console_media_arguments(groups: object) -> list[str]:
    sizes = {
        "--camera-preview": 5,
        "--tactile-preview": 5,
        "--tactile-state": 6,
        "--tactile-electrode": 4,
    }
    if not isinstance(groups, list):
        raise ValueError("Console media must be a list of sensor argument groups")
    arguments = []
    for group in groups:
        if (
            not isinstance(group, list)
            or not group
            or not all(isinstance(arg, str) for arg in group)
            or sizes.get(group[0]) != len(group)
        ):
            raise ValueError("Invalid Console sensor argument group")
        arguments.extend(group)
    return arguments


def head_asset(profile: dict) -> str | None:
    selected = profile.get("head_axes")
    if selected is not None and (not isinstance(selected, str) or not selected):
        raise ValueError("Simulation head axes require a staged payload member")
    return selected


def camera_provider_settings(profile: dict) -> dict | None:
    settings = profile.get("camera_provider")
    if (settings is not None) != ("camera_provider" in profile.get("executables", {})):
        raise ValueError("A simulation camera requires both an executable and a configuration")
    if settings is None:
        return None
    if (
        not isinstance(settings, dict)
        or set(settings) != {"config", "uid"}
        or not isinstance(settings["config"], str)
    ):
        raise ValueError("Invalid simulation camera provider settings")
    path = Path(settings["config"])
    if (
        path.is_absolute()
        or ".." in path.parts
        or not path.is_relative_to("payload")
        or path.relative_to("payload").as_posix() not in profile["payload"]["sha256"]
    ):
        raise ValueError("The simulation camera configuration must be a locked payload member")
    return settings


def packaged_realtime_relay(root: Path) -> Path:
    release = json_object((root / "release.json").read_bytes())
    record = release["executables"]["realtime_relay"]
    relay = root / RELAY_MEMBER
    if record["path"] != RELAY_MEMBER or sha256_bytes(relay.read_bytes()) != record["sha256"]:
        raise ValueError("Realtime relay differs from the installed release")
    return relay


def realtime_settings(settings: object) -> dict:
    required = {"relay_uid", "credential_directory", "settings"}
    if not isinstance(settings, dict) or not required <= settings.keys() <= required | {
        "retained_turns",
        "retention_ms",
    }:
        raise ValueError("Invalid simulation Realtime settings")
    if not isinstance(settings["settings"], dict) or (
        {"version", "socket", "console_uid"} & settings["settings"].keys()
    ):
        raise ValueError("Realtime relay version, socket and Console UID are derived settings")
    return settings


def realtime_credentials(path: str, uid: int) -> Path:
    directory = Path(path)
    if not directory.is_absolute():
        raise ValueError("Realtime credential directory must be absolute")
    directory = directory.resolve(strict=True)
    metadata = directory.stat()
    if not stat.S_ISDIR(metadata.st_mode) or metadata.st_uid != uid or metadata.st_mode & 0o077:
        raise ValueError("Realtime credential directory must be private to the relay UID")
    if not (directory / "qwen-realtime").is_file():
        raise ValueError("Realtime service credential is missing")
    return directory


def payload_members(profile: dict) -> dict[Path, str]:
    pins = profile["payload"]["sha256"]
    if Path(profile["scene"]) != Path("payload") / SCENE_MEMBER or SCENE_MEMBER.as_posix() not in pins:
        raise ValueError("The simulation payload requires a locked scene manifest")
    members = {}
    for name, digest in pins.items():
        path = Path(name)
        if (
            path.is_absolute()
            or not path.parts
            or ".." in path.parts
            or "\\" in name
            or path.as_posix() != name
        ):
            raise ValueError(f"Invalid simulation payload member: {name}")
        if path != SCENE_MEMBER and path.is_relative_to(SCENE_MEMBER.parent):
            raise ValueError("Simulation scene members are declared by the scene manifest")
        if path in members:
            raise ValueError(f"Duplicate simulation payload member: {name}")
        members[path] = digest
    return members


def stage_payload(profile: dict, run: Path, *, stage_scene=None, description_manifest=None, required=None):
    if stage_scene is None:
        from simulation.mujoco.scene_assets import stage_scene

    payload = profile["payload"]
    inventory = payload_members(profile)
    if required is not None:
        if not required <= inventory.keys():
            raise ValueError("The single-motor simulation requires locked scene, pose and device inputs")
        inventory = {path: digest for path, digest in inventory.items() if path in required}
    source_input = Path(payload["directory"])
    try:
        source_identity = os.lstat(source_input)
    except OSError as error:
        raise ValueError(f"Simulation payload directory is unavailable: {source_input}") from error
    if stat.S_ISLNK(source_identity.st_mode) or not stat.S_ISDIR(source_identity.st_mode):
        raise ValueError("Simulation payload directory must be a real directory")
    source = source_input.resolve(strict=True)
    staged_scene = None
    for path, expected in inventory.items():
        target = run / "payload" / path
        if path == Path("description/manifest.json") and description_manifest is not None:
            data = description_manifest
        else:
            installed = source / path
            try:
                resolved = installed.resolve(strict=True)
            except OSError as error:
                raise ValueError(f"Simulation payload member is unavailable: {path}") from error
            if not resolved.is_relative_to(source):
                raise ValueError(f"Simulation payload member resolves outside its source: {path}")
            cursor = source
            for part in path.parts:
                cursor = cursor / part
                if cursor.is_symlink():
                    raise ValueError(f"Simulation payload member cannot be opened safely: {path}")
            if path == SCENE_MEMBER:
                target.parent.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
                staged_scene = stage_scene(resolved, expected, target)
                continue
            data = resolved.read_bytes()
        if sha256_bytes(data) != expected:
            raise ValueError(f"Simulation payload digest mismatch: {path}")
        target.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        with target.open("xb") as member:
            member.write(data)
    return staged_scene
