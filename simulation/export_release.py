# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Export the Linux simulation release from an approved Profile and build inputs."""

import argparse
from functools import partial
from gzip import GzipFile
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
from tempfile import TemporaryDirectory

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build.cargo_manifest import CHECKOUT, checkout_identity
from build.integrity import format_sha256sums, hex_digest, is_linux_x86_64_elf, sha256_bytes, sha256_file
from build.locked_json import json_object
from build.motion_profile import direct_motion_actions
from build.release_assets import (
    LINUX_SIMULATION_TARGET,
    confined_file,
    linux_release_names,
    read_description_projection,
    scene_matches_description,
    skill_ids,
)
from simulation.camera_supply import CAMERA_BUILD_RECORD, CAMERA_EXECUTABLE, read_camera_build
from simulation.control_supply import (
    CONTROL_EXECUTABLE,
    PYTHON_DIRECTORY,
    REQUIREMENTS,
    read_control_build,
    stage_control_runtime,
)
from simulation.identities import simulation_identities
from simulation.profiles import (
    RELAY_MEMBER,
    SCENE_MEMBER,
    camera_provider_settings,
    console_media_config,
    desktop_browser,
    head_asset,
    merge_profile_overlay,
    require_deployment_voice,
    resolve_extends_path,
    resolve_payload_member,
    resolve_profile_paths,
    stage_payload,
    validate_payload_section,
)
from simulation.python_runtime import compile_modules, stage_python_dependencies, verify_sourceless_tree


ARCHIVE_ROOT = "onboard-simulation"
SCENE_FILES = {"urdf": "urdf/robot.urdf", "mjcf": "mjcf/robot.xml",
               "actuator_parameters": "actuator/parameters.json"}
SCENE_MESHES = {"visual_meshes": ("meshes/visual", ".stl"),
                "collision_meshes": ("mjcf/collision", ".obj")}
RUNTIME_ASSETS = (
    "LICENSE",
    "apps/docs/realtime-voice.md",
    "docs/simulation.md",
    "build/integrity.py",
    "build/locked_json.py",
    "build/motion_profile.py",
    "simulation/camera_identity.py",
    "simulation/control_supply.py",
    "simulation/identities.py",
    "simulation/launch.py",
    "simulation/profiles.py",
    "simulation/projection.py",
    "simulation/qualification.py",
    "simulation/supervisor.py",
)
BINARIES = {
    "control": CONTROL_EXECUTABLE,
    "console": "onboard-console",
    "skill": "onboard-skill-execution-runtime",
    "realtime_relay": Path(RELAY_MEMBER).name,
    "camera_provider": CAMERA_EXECUTABLE,
    "task": "onboard-task",
}


def read_locked(path, expected):
    raw = path.read_bytes()
    if sha256_bytes(raw) != expected:
        raise ValueError(f"Simulation release digest differs: {path}")
    return raw


def stage_file(root, member, content):
    path = root / member
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as file:
        file.write(content)
    return path


def stage_code(root):
    tracked = subprocess.check_output(["git", "ls-files", "-z", "--", *RUNTIME_ASSETS], cwd=CHECKOUT)
    modules = []
    for member in tracked.decode().split("\0")[:-1]:
        stage_file(root, member, (CHECKOUT / member).read_bytes())
        if member.endswith(".py"):
            modules.append(root / member)
    compile_modules(root, modules)


def validate_desktop_browser(profile):
    browser = desktop_browser(profile)
    if browser is None:
        return
    profiles = []
    for argument in browser[1:]:
        if argument == "--":
            raise ValueError("Simulation release browser options must precede the launcher URL")
        if not argument.startswith("-"):
            continue
        flag, _, value = argument.lstrip("-").partition("=")
        if (flag in {"headless", "no-startup-window", "silent-launch", "start-minimized"}
                or flag in {"ozone-platform", "ozone-platform-hint"} and value == "headless"):
            raise ValueError("Simulation release browser must open a visible window")
        if flag == "user-data-dir":
            profiles.append(argument)
    if profiles != ["--user-data-dir={profile}"]:
        raise ValueError("Simulation release browser must use the private launcher profile")


def download_wheels(root, wheelhouse, destination):
    subprocess.run([
        sys.executable, "-m", "pip", "--isolated", "--disable-pip-version-check", "download",
        "--no-index", "--no-cache-dir", "--find-links", wheelhouse.resolve(strict=True),
        "--only-binary=:all:", "--require-hashes", "-r", root / REQUIREMENTS,
        "--dest", destination,
    ], check=True, stdout=sys.stderr, env=os.environ | {"PIP_CONFIG_FILE": os.devnull})


def stage_binaries(root, profile, expected, *, identity=None, executable_paths=()):
    active = BINARIES.copy()
    if not isinstance(expected, dict):
        raise ValueError("Simulation materials must identify the Linux executables")
    require_deployment_voice(profile)
    if camera_provider_settings(profile) is None:
        del active["camera_provider"]
    if "task" not in profile["executables"] and "task" not in expected:
        del active["task"]
    if expected.keys() != active.keys():
        raise ValueError("Simulation materials must identify exactly the configured Linux executables")
    executables = profile["executables"]
    overrides = {}
    for role, path in executable_paths:
        if role not in active or (role not in ("realtime_relay", "task") and role not in executables):
            raise ValueError(f"Cannot set the build path of an unconfigured simulation executable: {role}")
        if role in overrides:
            raise ValueError(f"Duplicate simulation executable build path: {role}")
        overrides[role] = Path(path).resolve(strict=True)
    artifacts = {}
    for key, name in active.items():
        record = expected[key]
        fields = {"repository", "source_commit", "source_tree", "sha256"}
        if key in ("control", "camera_provider"):
            fields.add("source_build_record_sha256")
        if (not isinstance(record, dict) or record.keys() != fields
                or not isinstance(record["repository"], str) or not record["repository"].strip()
                or not hex_digest(record["source_commit"], 40) or not hex_digest(record["source_tree"], 40)
                or not hex_digest(record["sha256"], 64)):
            raise ValueError(f"Invalid simulation build identity: {key}")
        if key not in overrides and key not in executables:
            raise ValueError(f"Supply the build path with --executable {key} PATH")
        executable = overrides[key] if key in overrides else Path(executables[key])
        data = read_locked(executable, record["sha256"])
        if not is_linux_x86_64_elf(data):
            raise ValueError(f"Simulation release executable must be a Linux x86-64 ELF: {key}")
        member = f"bin/{name}"
        stage_file(root, member, data).chmod(0o755)
        if key == "control":
            build_path = executable.with_name("build.json")
            if build_path.parent.name != "bin":
                raise ValueError("Simulation Control supplier must place its executable and build record under bin/")
            build_bytes = build_path.read_bytes()
            build = read_control_build(build_bytes, record)
            supplier = build_path.parent.parent.resolve(strict=True)
            stage_file(root, "bin/build.json", build_bytes)
            stage_control_runtime(supplier, root, build)
        elif key == "camera_provider":
            build_path = executable.with_name(CAMERA_BUILD_RECORD)
            build_bytes = build_path.read_bytes()
            read_camera_build(build_bytes, record, identity or checkout_identity())
            stage_file(root, f"bin/{CAMERA_BUILD_RECORD}", build_bytes)
        if key in executables:
            executables[key] = member
        artifacts[key] = record | {"path": member}
    for key in BINARIES.keys() - active.keys():
        executables.pop(key, None)
    return artifacts


def stage_scene_files(source, expected, target, *, projection=None):
    """Copy the approved scene inventory without loading its runtime."""
    manifest = read_locked(source, expected)
    scene = json_object(manifest)
    assets = scene["assets"]
    required = SCENE_FILES.keys() | {"visual_meshes"}
    allowed = SCENE_FILES.keys() | SCENE_MESHES.keys()
    if (type(scene["schema_version"]) is not int or scene["schema_version"] != 1
            or not isinstance(assets, dict) or not required <= assets.keys() <= allowed):
        raise ValueError("Invalid simulation scene asset inventory")

    def asset(entry):
        if (not isinstance(entry, dict) or entry.keys() != {"path", "sha256"}
                or not isinstance(entry["path"], str) or not hex_digest(entry["sha256"], 64)):
            raise ValueError("Simulation scene assets require a path and SHA-256")
        return entry["path"], entry["sha256"]

    files = {}
    for key, canonical in SCENE_FILES.items():
        name, pin = asset(assets[key])
        if name != canonical:
            raise ValueError(f"Simulation scene asset must use the canonical path: {canonical}")
        files[name] = pin
    mesh_names = set()
    for key, (directory, suffix) in SCENE_MESHES.items():
        entries = assets.get(key, [])
        if not isinstance(entries, list):
            raise ValueError(f"Invalid simulation scene mesh inventory: {key}")
        for entry in entries:
            name, pin = asset(entry)
            member = Path(name)
            if (member.parent != Path(directory) or member.suffix != suffix or member.as_posix() != name
                    or "\\" in name or member.name in mesh_names):
                raise ValueError(f"Invalid or duplicate simulation scene mesh: {name}")
            mesh_names.add(member.name)
            files[name] = pin

    source_root = source.parent
    entries = list(source_root.rglob("*"))
    present = {item.relative_to(source_root).as_posix() for item in entries if item.is_file()}
    inventory = set(files) | {source.name}
    geometry = {}
    projection_root = source_root
    if projection is not None:
        projection_root, projection_bytes, geometry = projection
        description = scene["source"]["description"]
        projected_source = json_object(projection_bytes)["source"]
        if (not scene_matches_description(description, projected_source, sha256_bytes(projection_bytes))
                or geometry != {name: pin for name, pin in files.items() if name != SCENE_FILES["actuator_parameters"]}):
            raise ValueError("Simulation scene differs from the selected Description projection")
    if (not inventory - geometry.keys() <= present <= inventory
            or any(item.is_symlink() or not (item.is_file() or item.is_dir()) for item in entries)):
        raise ValueError("Simulation scene directory differs from its manifest inventory")

    for name, pin in files.items():
        directory = projection_root if name in geometry else source_root
        stage_file(target.parent, name, read_locked(confined_file(directory, name), pin))
    stage_file(target.parent, target.name, manifest)


def verify_exported_scene(root, digest):
    # Import only the selected runtime from the disposable archive tree.
    command = """
from pathlib import Path
import sys
root = Path(sys.argv[1])
sys.path[:0] = [str(root), str(root / sys.argv[3])]
from simulation.mujoco import plant
from simulation.mujoco.scene_assets import read_scene
read_scene(root / "payload/scene/scene.json", sys.argv[2])
"""
    subprocess.run([sys.executable, "-I", "-S", "-B", "-c", command, root, digest, PYTHON_DIRECTORY], check=True)


def validate_onnx_runtime_payload(root, profile, staged_digests):
    runtime = Path(profile["control"]["control"]["device"]["policy_setup"]["runtime"])
    member = runtime.relative_to("payload")
    if member.as_posix() not in staged_digests:
        raise ValueError("ONNX Runtime must be a staged simulation payload member")
    for filename in ("ort-license", "ort-notices"):
        notice = member.with_name(filename)
        if notice.as_posix() not in staged_digests or not (root / "payload" / notice).read_bytes().strip():
            raise ValueError(f"Simulation release requires a nonempty staged ONNX Runtime notice: {notice}")


def read_start_profile(root, path, *, base_profile=None):
    profile = json_object(path.read_bytes())
    require_deployment_voice(profile)
    if "extends" not in profile:
        return profile
    extends = profile["extends"]
    if base_profile is not None and extends == "profile.json":
        if (root / "profile.json").is_symlink():
            raise ValueError("Bundled start Profile base cannot use a symbolic link")
        base = base_profile
    else:
        relative, base_path = resolve_extends_path(extends, root)
        if (root / relative).is_symlink() or base_path != root / relative:
            raise ValueError("Bundled start Profile base cannot use a symbolic link")
        base = json_object(base_path.read_bytes())
    merged = merge_profile_overlay(base, profile)
    require_deployment_voice(merged)
    return merged


def stage_library(root, library, profile_directory, *, base_profile=None):
    member = "skills/library.pb"
    stage_file(root, member, read_locked(Path(library["manifest"]), library["sha256"]))
    library["manifest"] = member
    skill_ids(library["entries"])
    staged = set()
    for entry in library["entries"]:
        for field, suffix in (("artifact", ".wasm"), ("verification", ".verification.pb")):
            source = Path(entry[field]).resolve(strict=True)
            content = source.read_bytes()
            if source.is_relative_to(profile_directory / "skills"):
                member = source.relative_to(profile_directory).as_posix()
            else:
                member = f"skills/{sha256_bytes(content)}{suffix}"
            if member not in staged:
                stage_file(root, member, content)
                staged.add(member)
            entry[field] = member

    # Each start Profile may select a different Library or implementation.
    # Resolve its own archive references, including shared files already staged.
    for path in sorted((root / "payload/start-profiles").glob("*/profile.json")):
        selected = (read_start_profile(root, path, base_profile=base_profile).get("skill") or {}).get("library")
        if not selected:
            continue
        for value in (selected["manifest"], *(entry[field] for entry in selected["entries"]
                                               for field in ("artifact", "verification"))):
            reference = Path(value)
            if (not reference.is_relative_to("skills") or len(reference.parts) < 2
                    or (root / reference).is_file()):
                continue
            source = confined_file(profile_directory, value)
            stage_file(root, value, source.read_bytes())


def tree_inventory(root):
    return {
        file.relative_to(root).as_posix(): sha256_file(file)
        for file in sorted(root.rglob("*"))
        if file.is_file()
    }


def validate_start_profile_payloads(root, inventory):
    for path in sorted((root / "payload/start-profiles").glob("*/profile.json")):
        profile = read_start_profile(root, path)
        directory = validate_payload_section(profile)
        if directory != Path("payload"):
            raise ValueError("Bundled start Profile requires payload.directory == 'payload'")
        name = path.parent.name

        def _require_member(raw: object, label: str, *, allow_scene_json: bool = False) -> Path:
            rel = resolve_payload_member(raw, label=f"Bundled start Profile {name} {label}", allow_scene_json=allow_scene_json)
            key = (directory / rel).as_posix()
            if key not in inventory:
                raise ValueError(f"Bundled start Profile {name} payload is missing: {raw}")
            return rel

        if Path(profile.get("scene", "")) != Path("payload") / SCENE_MEMBER:
            raise ValueError(
                f"Bundled start Profile {name} requires a locked scene manifest at payload/scene/scene.json"
            )
        if (directory / SCENE_MEMBER).as_posix() not in inventory:
            raise ValueError(f"Bundled start Profile {name} is missing locked scene manifest")
        if initial_pose := profile.get("initial_pose"):
            _require_member(initial_pose, "initial_pose")
        if head := head_asset(profile):
            _require_member(head, "head_axes")
        if camera := camera_provider_settings(profile):
            _require_member(camera["config"], "camera_provider.config")
        for action in profile.get("motion_actions", ()):
            if action_pose := action.get("initial_pose"):
                _require_member(action_pose, f"motion_actions[{action.get('id', '?')}].initial_pose")
        device = ((profile.get("control") or {}).get("control") or {}).get("device") or {}
        if policy_setup := device.get("policy_setup"):
            runtime_rel = _require_member(policy_setup.get("runtime"), "policy_setup.runtime")
            for notice in ("ort-license", "ort-notices"):
                notice_key = (directory / runtime_rel.with_name(notice)).as_posix()
                if notice_key not in inventory:
                    raise ValueError(f"Bundled start Profile {name} is missing ONNX Runtime notice: {notice}")
        if s2 := profile.get("s2_host"):
            _require_member(s2.get("entry"), "s2_host.entry")
            settings = s2.get("settings") or {}
            _require_member(settings.get("authority_module"), "s2_host.settings.authority_module")
            for extra in s2.get("read_files", ()):
                _require_member(extra, "s2_host.read_files")
        for mode in (profile.get("control") or {}).get("control", {}).get("modes", ()):
            policy = (mode.get("tracking") or {}).get("policy")
            if not isinstance(policy, dict):
                continue
            for key in ("model", "manifest"):
                if key in policy:
                    _require_member(policy[key], f"policy.{key}")
            if (entry := policy.get("entry")) and isinstance(entry, dict) and "poses_file" in entry:
                _require_member(entry["poses_file"], "policy.entry.poses_file")
            if transition := policy.get("transition"):
                if "reference" in transition:
                    _require_member(transition["reference"], "policy.transition.reference")
        if library := (profile.get("skill") or {}).get("library"):
            if inventory.get(library["manifest"]) != library["sha256"]:
                raise ValueError(f"Bundled start Profile {name} Skill Library digest differs")
            for entry in library["entries"]:
                for field in ("artifact", "verification"):
                    if entry[field] not in inventory:
                        raise ValueError(f"Bundled start Profile {name} selects a missing {field}")
                if evidence := entry.get("evidence"):
                    _require_member(evidence, "evidence")


def write_archive(root, output):
    with output.open("xb") as file, GzipFile(fileobj=file, mode="wb", mtime=0, filename="") as compressed:
        with tarfile.open(fileobj=compressed, mode="w", format=tarfile.GNU_FORMAT) as archive:
            for item in (root, *sorted(root.rglob("*"))):
                name = (Path(ARCHIVE_ROOT) / item.relative_to(root)).as_posix()
                entry = archive.gettarinfo(str(item), name)
                entry.uid = entry.gid = entry.mtime = 0
                entry.uname = entry.gname = ""
                entry.mode = 0o755 if item.is_dir() or item.stat().st_mode & 0o111 else 0o644
                if entry.isfile():
                    with item.open("rb") as source:
                        archive.addfile(entry, source)
                else:
                    archive.addfile(entry)


def export(args):
    if (args.output_directory is None) != (args.release_version is None):
        raise ValueError("Supply --output-directory and --release-version together")
    names = linux_release_names(args.release_version) if args.release_version is not None else None
    output = args.output_directory / names["archive"] if names is not None else args.output
    if output.exists() or output.is_symlink():
        raise ValueError(f"Simulation release output already exists: {output}")
    commit, tree = checkout_identity()
    materials = json_object(read_locked(args.materials, args.materials_sha256))
    if (materials.keys() != {"schema_version", "profile_sha256", "executables"}
            or type(materials["schema_version"]) is not int or materials["schema_version"] != 1):
        raise ValueError("Unsupported simulation release materials")
    profile_path = args.profile.resolve(strict=True)
    profile = json_object(read_locked(profile_path, materials["profile_sha256"]))
    direct_motion_actions(profile)
    validate_desktop_browser(profile)
    require_deployment_voice(profile)
    simulation_identities(profile, None, launch_browser="browser" in profile)
    if camera_provider_settings(profile) is not None:
        media = console_media_config(profile["console"].get("media"))
        if "camera" in media:
            raise ValueError("The simulation camera and an external camera cannot both supply the main image")
    host_paths = (value for name, value in profile["executables"].items() if name not in BINARIES)
    if any(not Path(path).is_absolute() for path in host_paths):
        raise ValueError("Simulation release host executable paths must be absolute")
    working_paths = {field: profile[field] for field in ("runtime_directory", "state_directory")}
    resolve_profile_paths(profile, profile_path.parent)
    profile.update(working_paths)
    if (args.description is None) != (args.description_sha256 is None):
        raise ValueError("Supply the Description projection directory and manifest SHA-256 together")
    projection = None
    if args.description is not None:
        projection = (args.description, *read_description_projection(args.description, args.description_sha256))
    if (sys.platform != "linux" or os.uname().machine != "x86_64"
            or sys.implementation.name != "cpython" or sys.version_info[:2] != (3, 12)):
        raise ValueError("Simulation release export requires Linux x86-64 CPython 3.12")
    with TemporaryDirectory(prefix="onboard-simulation-export-", dir=output.parent) as temporary:
        root = Path(temporary) / ARCHIVE_ROOT
        root.mkdir()
        stage_code(root)
        artifacts = stage_binaries(root, profile, materials["executables"], identity=(commit, tree),
                                   executable_paths=args.executable)
        wheels = root.parent / "wheels"
        download_wheels(root, args.wheelhouse, wheels)
        build = json_object((root / "bin/build.json").read_bytes())
        if tree_inventory(wheels) != build["wheel_sha256"]:
            raise ValueError("Simulation release wheels differ from the Control supplier")
        stage_python_dependencies(root, wheels)
        _, staged_digests = stage_payload(
            profile,
            root,
            stage_scene=partial(stage_scene_files, projection=projection),
            description_manifest=projection[1] if projection is not None else None,
        )
        scene_rel = Path(profile["scene"]).relative_to("payload").as_posix()
        verify_exported_scene(root, staged_digests[scene_rel])
        validate_onnx_runtime_payload(root, profile, staged_digests)
        profile["payload"]["directory"] = "payload"
        stage_library(root, profile["skill"]["library"], profile_path.parent, base_profile=profile)
        profile_bytes = (json.dumps(profile, indent=2, sort_keys=True) + "\n").encode()
        stage_file(root, "profile.json", profile_bytes)
        release = {
            "schema_version": 1, "target": LINUX_SIMULATION_TARGET,
            "onboard": {"source_commit": commit, "source_tree": tree},
            "materials_sha256": args.materials_sha256,
            "source_profile_sha256": materials["profile_sha256"],
            "profile_sha256": sha256_bytes(profile_bytes),
            "executables": artifacts,
            "scene": {"path": profile["scene"],
                      "sha256": staged_digests[scene_rel]},
            "skill_library": {"path": profile["skill"]["library"]["manifest"],
                              "sha256": profile["skill"]["library"]["sha256"]},
        }
        if names is not None:
            release["release_names"] = names
        stage_file(root, "release.json", (json.dumps(release, indent=2, sort_keys=True) + "\n").encode())
        verify_sourceless_tree(root)
        inventory = tree_inventory(root)
        validate_start_profile_payloads(root, inventory)
        sums = format_sha256sums(inventory)
        stage_file(root, "SHA256SUMS", sums.encode())
        if checkout_identity() != (commit, tree):
            raise ValueError("Onboard source changed during simulation export")
        archive = Path(temporary) / "release.tar.gz"
        write_archive(root, archive)
        archive_sha256 = sha256_file(archive)
        os.link(archive, output)
    return {"archive": str(output), "sha256": archive_sha256} | release


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, required=True, help="Approved simulation profile JSON")
    parser.add_argument("--materials", type=Path, required=True, help="Matching export-materials.json")
    parser.add_argument("--materials-sha256", required=True, help="Approved SHA-256 of export-materials.json")
    parser.add_argument("--wheelhouse", type=Path, required=True, help="Wheel directory from the matching Robot Control build")
    destination = parser.add_mutually_exclusive_group(required=True)
    destination.add_argument("--output", type=Path, help="Explicit archive path for an unversioned export")
    destination.add_argument("--output-directory", type=Path,
                             help="Directory for the versioned Linux archive; requires --release-version")
    parser.add_argument("--release-version", help="Onboard release version without the v prefix")
    parser.add_argument("--executable", action="append", default=[], nargs=2, metavar=("ROLE", "PATH"),
                        help="Read a rebuilt executable from PATH without changing the approved Profile. Repeat per role.")
    parser.add_argument("--description", type=Path, help="Directory containing the verified runtime geometry")
    parser.add_argument("--description-sha256", help="Approved SHA-256 of the runtime geometry manifest")
    try:
        print(json.dumps(export(parser.parse_args()), indent=2, sort_keys=True))
    except (KeyError, OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Onboard simulation export: {error}\n")
