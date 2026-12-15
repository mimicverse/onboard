# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Simulation Profile loading, overlay inheritance, validation, and payload staging."""

from copy import deepcopy
import json
import os
from pathlib import Path, PurePosixPath
import re
import stat

from build.integrity import read_sha256sums, sha256_bytes
from build.locked_json import json_object


DEFAULT_POSE_FALLBACK = "default"
POSE_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]*$")
SCENE_MEMBER = Path("scene/scene.json")
RELAY_MEMBER = "bin/onboard-realtime-relay"


def read_strict_checksums(path: Path) -> dict[str, str]:
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"Checksum manifest cannot be opened safely: {path}")
    return read_sha256sums(path, strict=True)


def profile_bundle_location(path: Path) -> tuple[bool, Path, Path]:
    requested = Path(os.path.abspath(path))
    is_start_profile = (
        len(requested.parts) >= 4
        and requested.parts[-4:-2] == ("payload", "start-profiles")
        and requested.name == "profile.json"
    )
    bundle_root = requested.parents[3].resolve() if is_start_profile else requested.parent.resolve()
    member = Path(*requested.parts[-4:]) if is_start_profile else Path(requested.name)
    return is_start_profile, bundle_root, member


def resolve_payload_member(raw: object, *, label: str, allow_scene_json: bool = False) -> Path:
    if not isinstance(raw, str) or not raw or "\\" in raw:
        raise ValueError(f"{label} must be a canonical payload/ relative path: {raw!r}")
    posix = PurePosixPath(raw)
    if (
        posix.is_absolute()
        or posix.as_posix() != raw
        or len(posix.parts) < 2
        or posix.parts[0] != "payload"
        or any(part in ("", ".", "..") for part in posix.parts)
    ):
        raise ValueError(f"{label} must stay cleanly inside payload/: {raw!r}")
    relative = Path(*posix.parts[1:])
    if relative == SCENE_MEMBER:
        if not allow_scene_json:
            raise ValueError(f"{label} cannot override the locked scene manifest")
        return relative
    if relative.parts[0] == SCENE_MEMBER.parts[0]:
        raise ValueError(f"{label} cannot target sealed scene assets: {raw!r}")
    return relative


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


def validate_payload_section(profile: dict) -> Path:
    payload = profile.get("payload")
    if not isinstance(payload, dict) or not isinstance(payload.get("directory"), str) or not payload["directory"]:
        raise ValueError("The Simulation Profile requires payload.directory")
    if "sha256" in payload:
        raise ValueError(
            "Simulation Profile must not duplicate payload.sha256; top-level SHA256SUMS is the sole integrity manifest"
        )
    return Path(payload["directory"])


def resolve_profile_paths(
    profile: dict,
    directory: Path,
    *,
    single_joint_only: bool = False,
    prepare_request: bool = False,
) -> dict:
    require_deployment_voice(profile)
    validate_payload_section(profile)
    if single_joint_only:
        if "operator_joint" not in profile:
            raise ValueError("--single-joint-only requires an operator_joint configuration in the Profile")
        profile.pop("skill", None)
    skill = profile.get("skill")
    if not single_joint_only and skill is None:
        raise ValueError(
            "Full-skill launch requires a Skill configuration; pass --single-joint-only for single-motor control"
        )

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

    executable_paths = profile["executables"]
    profile["executables"] = {name: resolve(value) for name, value in executable_paths.items() if name != "skill"}
    profile["payload"]["directory"] = resolve(profile["payload"]["directory"])
    for field in ("runtime_directory", "state_directory"):
        profile[field] = resolve(profile[field])
    if skill is not None:
        validate_skill_profile(skill)
        library = skill["library"]
        if not prepare_request:
            library["manifest"] = resolve(library["manifest"])
        for entry in library["entries"]:
            entry["artifact"] = resolve(entry["artifact"])
            if not prepare_request:
                entry["verification"] = resolve(entry["verification"])
        profile["executables"]["skill"] = resolve(executable_paths["skill"])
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
    is_start_profile, bundle_root, member = profile_bundle_location(path)
    expected = None
    if require_checksum:
        if packaged_sums is None:
            packaged_sums = read_strict_checksums(bundle_root / "SHA256SUMS")
        expected = packaged_sums.get(member.as_posix())
        if expected is None:
            raise ValueError("Bundled Simulation Profile is missing from SHA256SUMS")
    resolved = path.resolve(strict=True)
    if resolved in _visited:
        raise ValueError("Simulation Profile inheritance cycle detected")
    bundled_profile = is_start_profile or (packaged and bundle_root == checkout and member == Path("profile.json"))
    if (require_checksum or bundled_profile) and resolved != bundle_root / member:
        raise ValueError("Bundled Simulation Profile cannot use a symbolic link")
    data = resolved.read_bytes()
    if expected is not None and expected != sha256_bytes(data):
        raise ValueError("Bundled Simulation Profile SHA-256 differs")
    profile = json_object(data)
    if expected is not None or (bundled_profile and resolved == bundle_root / member and (bundle_root / "profile.json").is_file()):
        base_dir = bundle_root
    else:
        base_dir = resolved.parent
    if "extends" in profile:
        if _depth >= 1:
            raise ValueError("Simulation Profile inheritance cannot chain multiple base profiles")
        require_deployment_voice(profile)
        relative, base_path = resolve_extends_path(profile["extends"], base_dir)
        if require_checksum or bundled_profile:
            if (base_dir / relative).is_symlink() or base_path != base_dir / relative:
                raise ValueError("Bundled Simulation Profile base cannot use a symbolic link")
        base_profile, _ = load_profile_document(
            base_path,
            checkout=checkout,
            packaged=packaged,
            packaged_sums=packaged_sums,
            require_checksum=require_checksum,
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


ALLOWED_CONSOLE_MEDIA_KEYS = frozenset(
    {"camera", "tactile_previews", "tactile_states", "vision_tactile"}
)


def console_media_config(media: object) -> dict:
    if media is None:
        return {}
    if not isinstance(media, dict):
        raise ValueError("Console media must be a JSON object of external sensor settings")
    unknown = set(media) - ALLOWED_CONSOLE_MEDIA_KEYS
    if unknown:
        raise ValueError(
            f"Unsupported Console media setting(s): {', '.join(sorted(unknown))}"
        )
    if "camera" in media and not isinstance(media["camera"], dict):
        raise ValueError("Console media.camera must be a JSON object")
    if "tactile_previews" in media and not isinstance(media["tactile_previews"], dict):
        raise ValueError("Console media.tactile_previews must be a JSON object")
    if "tactile_states" in media and (
        not isinstance(media["tactile_states"], list)
        or any(not isinstance(item, dict) for item in media["tactile_states"])
    ):
        raise ValueError("Console media.tactile_states must be a list of JSON objects")
    if "vision_tactile" in media and not isinstance(media["vision_tactile"], dict):
        raise ValueError("Console media.vision_tactile must be a JSON object")
    return deepcopy(media)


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
        or path == Path("payload")
    ):
        raise ValueError("The simulation camera configuration must be a payload member")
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
    if not (directory / "realtime-api-token").is_file():
        raise ValueError("Realtime service credential is missing")
    return directory


def _check_confined_regular(root: Path, relative: Path, label: str) -> Path:
    if (
        relative.is_absolute()
        or not relative.parts
        or ".." in relative.parts
        or "\\" in relative.as_posix()
    ):
        raise ValueError(f"Invalid {label}: {relative}")
    cursor = root
    for part in relative.parts:
        cursor = cursor / part
        if cursor.is_symlink():
            raise ValueError(f"{label} cannot be opened safely: {relative}")
    try:
        resolved = cursor.resolve(strict=True)
    except OSError as error:
        raise ValueError(f"{label} is unavailable: {relative}") from error
    if not resolved.is_relative_to(root) or not resolved.is_file():
        raise ValueError(f"{label} resolves outside its source: {relative}")
    return resolved


def _discover_model_overrides(profile: dict, models_dir: Path) -> tuple[dict[Path, Path], list[str]]:
    try:
        root_stat = os.lstat(models_dir)
    except OSError as error:
        raise ValueError(f"Model override directory is unavailable: {models_dir}") from error
    if stat.S_ISLNK(root_stat.st_mode) or not stat.S_ISDIR(root_stat.st_mode):
        raise ValueError("Model override directory must be a real directory")
    root = models_dir.resolve(strict=True)
    modes = (profile.get("control") or {}).get("control", {}).get("modes", [])
    policy_modes = {
        mode["name"]: mode["tracking"]["policy"]
        for mode in modes
        if isinstance(mode, dict) and isinstance((mode.get("tracking") or {}).get("policy"), dict)
    }
    if not policy_modes:
        raise ValueError("--models-dir requires at least one configured Control policy mode")

    def _record_override(dest_raw: object, src: Path, label: str) -> None:
        dest = resolve_payload_member(dest_raw, label=label, allow_scene_json=False)
        existing = overrides.get(dest)
        if existing is not None and existing != src:
            raise ValueError(f"Conflicting --models-dir overrides target payload/{dest.as_posix()}")
        overrides[dest] = src

    overrides: dict[Path, Path] = {}
    swapped: list[str] = []
    for mode_name, policy in sorted(policy_modes.items()):
        if not isinstance(mode_name, str) or not POSE_NAME.fullmatch(mode_name):
            raise ValueError(f"Invalid Control policy mode name for --models-dir: {mode_name!r}")
        nested_dir = root / mode_name
        flat_model = root / f"{mode_name}.onnx"
        flat_manifest = root / f"{mode_name}.manifest.json"
        has_flat = os.path.lexists(flat_model) or os.path.lexists(flat_manifest)
        has_nested = os.path.lexists(nested_dir)
        if has_flat and has_nested:
            raise ValueError(f"Ambiguous model override for {mode_name}: found both flat and nested layouts")
        if not has_flat and not has_nested:
            continue
        if has_flat:
            model_src = _check_confined_regular(root, Path(f"{mode_name}.onnx"), f"Model override for {mode_name}")
            manifest_src = _check_confined_regular(
                root, Path(f"{mode_name}.manifest.json"), f"Manifest override for {mode_name}"
            )
            ref_candidates = (Path(f"{mode_name}.reference.json"), Path("reference.json"))
            entry_poses_candidate = Path(f"{mode_name}.entry_poses.json")
        else:
            if nested_dir.is_symlink() or not nested_dir.is_dir():
                raise ValueError(f"Model override subdirectory cannot be opened safely: {mode_name}")
            model_src = _check_confined_regular(
                root, Path(mode_name) / "model.onnx", f"Model override for {mode_name}"
            )
            manifest_src = _check_confined_regular(
                root, Path(mode_name) / "manifest.json", f"Manifest override for {mode_name}"
            )
            ref_candidates = (Path(mode_name) / "reference.json", Path("reference.json"))
            entry_poses_candidate = Path(mode_name) / "entry_poses.json"

        _record_override(policy.get("model"), model_src, f"Policy model target for {mode_name}")
        _record_override(policy.get("manifest"), manifest_src, f"Policy manifest target for {mode_name}")
        if (transition := policy.get("transition")) and "reference" in transition:
            for candidate in ref_candidates:
                if os.path.lexists(root / candidate):
                    ref_src = _check_confined_regular(root, candidate, f"Transition reference override for {mode_name}")
                    _record_override(
                        transition.get("reference"), ref_src, f"Transition reference target for {mode_name}"
                    )
                    break
        if (entry := policy.get("entry")) and isinstance(entry, dict) and "poses_file" in entry:
            if os.path.lexists(root / entry_poses_candidate):
                poses_src = _check_confined_regular(
                    root, entry_poses_candidate, f"Entry poses override for {mode_name}"
                )
                _record_override(
                    entry.get("poses_file"), poses_src, f"Entry poses target for {mode_name}"
                )
        swapped.append(mode_name)
    if not swapped:
        raise ValueError(
            f"No matching policy overrides found in {models_dir} "
            f"(expected <mode>.onnx + <mode>.manifest.json or <mode>/model.onnx + <mode>/manifest.json)"
        )
    return overrides, swapped


def stage_payload(
    profile: dict,
    run: Path,
    *,
    stage_scene=None,
    description_manifest=None,
    required=None,
    checksums: dict[str, str] | None = None,
    models_dir: Path | None = None,
):
    if stage_scene is None:
        from simulation.mujoco.scene_assets import stage_scene

    if checksums is not None and models_dir is not None:
        raise ValueError("--sealed cannot be combined with --models-dir")
    if Path(profile["scene"]) != Path("payload") / SCENE_MEMBER:
        raise ValueError("The simulation payload requires a locked scene manifest at payload/scene/scene.json")
    source_input = validate_payload_section(profile)
    try:
        source_identity = os.lstat(source_input)
    except OSError as error:
        raise ValueError(f"Simulation payload directory is unavailable: {source_input}") from error
    if stat.S_ISLNK(source_identity.st_mode) or not stat.S_ISDIR(source_identity.st_mode):
        raise ValueError("Simulation payload directory must be a real directory")
    source = source_input.resolve(strict=True)

    discovered: list[Path] = []
    for current, dirs, files in os.walk(source, followlinks=False):
        current_path = Path(current)
        for directory in sorted(dirs):
            child = current_path / directory
            if child.is_symlink():
                raise ValueError(f"Simulation payload member cannot be opened safely: {child.relative_to(source)}")
        dirs[:] = sorted(dirs)
        for filename in sorted(files):
            child = current_path / filename
            rel = child.relative_to(source)
            if child.is_symlink():
                raise ValueError(f"Simulation payload member cannot be opened safely: {rel}")
            if rel.parts[:1] == ("scene",) and rel != SCENE_MEMBER:
                continue
            discovered.append(rel)

    if description_manifest is not None and Path("description/manifest.json") not in discovered:
        discovered.append(Path("description/manifest.json"))
    discovered_set = set(discovered)
    if SCENE_MEMBER not in discovered_set:
        raise ValueError("The simulation payload requires a locked scene manifest at payload/scene/scene.json")

    if required is not None:
        members = sorted(
            resolve_payload_member(
                f"payload/{path.as_posix()}", label="Required simulation payload member", allow_scene_json=True
            )
            for path in required
        )
        for path in members:
            if path not in discovered_set:
                _check_confined_regular(source, path, "Simulation payload member")
    else:
        members = sorted(discovered_set)

    overrides: dict[Path, Path] = {}
    if models_dir is not None:
        overrides, swapped = _discover_model_overrides(profile, models_dir)
        for rel in overrides:
            if rel not in discovered_set:
                members.append(rel)
        members = sorted(set(members))
        print(f"Model overrides from {models_dir}: {', '.join(swapped)}", flush=True)

    if checksums is not None:
        expected_payload_keys = {
            Path(key).relative_to("payload")
            for key in checksums
            if Path(key).is_relative_to("payload")
            and not (Path(key).relative_to("payload").parts[:1] == ("scene",) and Path(key).relative_to("payload") != SCENE_MEMBER)
        }
        if required is None:
            missing = expected_payload_keys - set(members)
            if missing:
                raise ValueError(f"Simulation payload member is unavailable: {sorted(missing)[0]}")

    staged_scene = None
    staged_digests: dict[str, str] = {}
    for path in members:
        target = run / "payload" / path
        expected = None
        if checksums is not None:
            sum_key = (Path("payload") / path).as_posix()
            expected = checksums.get(sum_key)
            if expected is None:
                raise ValueError(f"Simulation payload member is missing from SHA256SUMS: {path}")
        if path == SCENE_MEMBER:
            resolved = _check_confined_regular(source, path, "Simulation payload member")
            scene_bytes = resolved.read_bytes()
            actual = sha256_bytes(scene_bytes)
            if expected is not None and actual != expected:
                raise ValueError(f"Simulation payload digest mismatch: {path}")
            target.parent.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            staged_scene = stage_scene(resolved, actual, target)
            staged_digests[path.as_posix()] = actual
            continue
        if path in overrides:
            data = overrides[path].read_bytes()
        elif path == Path("description/manifest.json") and description_manifest is not None:
            data = description_manifest
        else:
            resolved = _check_confined_regular(source, path, "Simulation payload member")
            data = resolved.read_bytes()
        actual = sha256_bytes(data)
        if expected is not None and actual != expected:
            raise ValueError(f"Simulation payload digest mismatch: {path}")
        target.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        with target.open("xb") as member:
            member.write(data)
        staged_digests[path.as_posix()] = actual
    return staged_scene, staged_digests
