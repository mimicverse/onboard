# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Project Simulation Profile definitions into runtime Control, Skill, and S2 configurations."""

from copy import deepcopy
import json
import os
from pathlib import Path
import stat
from uuid import uuid4

from build.integrity import hex_digest, sha256_bytes
from build.motion_profile import resolve_motion_methods, task_method_id
from simulation.identities import service_directory, set_s2_acl
from simulation.profiles import duration_ns, head_asset, milliseconds, write_json


def project_joint_observations(profile, skill, control, paths, run_binding, uid, joints):
    sources = skill.get("observation_sources", {})
    settings = profile.get("control_observation")
    if settings is None and not sources:
        return {}
    if settings is None or not sources or set(settings) != {"capacity", "check_period"}:
        raise ValueError("Simulation joint observations require Control observation settings")
    if len(sources) > control["max_connections_per_endpoint"]:
        raise ValueError("Simulation joint observation demand exceeds Control endpoint capacity")

    socket_path = str(Path(paths["skill"]).with_name("observation.sock"))
    axis_ids = {joint["name"]: joint["id"] for joint in joints}
    result = {}
    for name, source in sources.items():
        if (
            source.get("kind") != "robot_control_joint"
            or {"axis", "socket_path", "run_binding"} & source.keys()
            or source.get("joint") not in axis_ids
        ):
            raise ValueError(f"Invalid simulation joint observation source: {name}")
        result[name] = source | {
            "axis": axis_ids[source["joint"]],
            "socket_path": socket_path,
            "run_binding": run_binding,
        }
    paths["observations"].append(
        settings | {"path": socket_path, "uid": uid, "feedback": True, "receipts": False}
    )
    control["control"]["observation_readers"] = len(result)
    return result


def project_motion_actions(profile, skill, modes, run_binding):
    selected = resolve_motion_methods(profile["motion_actions"], skill["task_methods"])
    entries = {entry["id"]: entry for entry in skill["library"]["entries"]}
    if len(entries) != len(skill["library"]["entries"]):
        raise ValueError("The installed Skill entries must have distinct IDs")
    resources = [axis["name"] for axis in profile["control"]["hardware"]["joints"]]
    actions, bindings, motion_bindings, reset_poses = {}, {}, {}, {}
    for work, action_id, method, step, mode, command in selected:
        entry_id = step["entry_id"]
        binding_id = step["binding_id"]
        binding, = (value for value in entries[entry_id]["bindings"] if value["id"] == binding_id)
        motion_kind = command["kind"].removeprefix("manual_")
        policy = modes[mode]["tracking"]["policy"]
        if ("transition" in policy) != (motion_kind == "transition"):
            raise ValueError(f"Motion command is incompatible with the selected Control policy: {action_id}")
        control_binding = {"run_binding": run_binding, "mode": mode, "resources": resources}
        motion_binding = {"source": binding["evidence_source"], "kind": motion_kind}
        if (
            bindings.setdefault(binding_id, control_binding) != control_binding
            or motion_bindings.setdefault(binding_id, motion_binding) != motion_binding
        ):
            raise ValueError(f"Motion binding has conflicting Control mode or evidence: {binding_id}")
        actions[action_id] = {
            "id": action_id,
            "entry_id": entry_id,
            "binding_id": binding_id,
            "control_mode": mode,
            "method_id": task_method_id(method),
            "method_version": method["version"],
            "goal": work["goal"],
            "object": binding["object"],
            "command": command,
        }
        if "initial_pose" in work:
            value = work["initial_pose"]
            pose = Path(value) if isinstance(value, str) else None
            if (
                pose is None
                or not pose.is_relative_to("payload")
                or ".." in pose.parts
                or pose.as_posix() != value
                or pose == Path("payload")
            ):
                raise ValueError(f"Invalid skill initial pose path: {action_id}")
            digest = profile["payload"]["sha256"].get(pose.relative_to("payload").as_posix())
            if not hex_digest(digest, 64):
                raise ValueError(f"Skill initial pose requires a locked payload member: {action_id}")
            poses = reset_poses.setdefault(mode, {})
            poses.setdefault(digest, {"path": value, "sha256": digest})
            actions[action_id]["reset_pose_sha256"] = digest
    # Preserve the serialized calibration of existing one-pose modes.
    reset_poses = {
        mode: next(iter(poses.values()))
        if len(poses) == 1
        else [poses[digest] for digest in sorted(poses)]
        for mode, poses in reset_poses.items()
    }
    return list(actions.values()), bindings, motion_bindings, reset_poses


def project(
    profile,
    run,
    state,
    uid,
    observer_cpus=None,
    *,
    robot_preview=None,
    enable_skill=True,
    skill_uid=None,
    socket_root=None,
    remap_console_principal=None,
):
    if skill_uid is None:
        skill_uid = uid
    if socket_root is None:
        socket_root = run
    control = deepcopy(profile["control"])
    skill = deepcopy(profile["skill"]) if enable_skill else None
    if skill is not None and remap_console_principal is not None:
        old_uid, new_uid = remap_console_principal
        principals = skill.get("principals")
        if isinstance(principals, dict) and str(old_uid) in principals and str(new_uid) not in principals:
            principals[str(new_uid)] = principals.pop(str(old_uid))
    hardware = control["hardware"]
    hardware["observer_cpus"] = observer_cpus
    if {"scene", "head_axes"} & hardware.keys() or not isinstance(hardware["scenario"], dict):
        raise ValueError("A simulation requires the staged scene and an explicit physical scenario")
    scene_path = Path(profile["scene"])
    scene_name = scene_path.relative_to("payload").as_posix()
    scene_digest = profile["payload"]["sha256"][scene_name]
    hardware["scene"] = {"path": scene_path.as_posix(), "sha256": scene_digest}
    configured_modes = control["control"]["modes"]
    modes = {configured["name"]: configured for configured in configured_modes}
    if not modes or len(modes) != len(configured_modes):
        raise ValueError("The simulation Profile requires distinct Control modes")
    if {"initial_pose", "reset_poses"} & hardware.keys() or "initial_pose" not in profile:
        raise ValueError("The simulation requires one top-level frozen initial pose")
    initial_path = Path(profile["initial_pose"])
    initial_digest = profile["payload"]["sha256"][initial_path.relative_to("payload").as_posix()]
    hardware["initial_pose"] = {"path": initial_path.as_posix(), "sha256": initial_digest}
    runtime_control = socket_root / "control"
    runtime_skill = socket_root / "skill"
    paths = {
        "lock": str(runtime_control / "lock"),
        "control": str(runtime_control / "control.sock"),
        "skill": str(runtime_control / "skill.sock"),
        "management": str(runtime_control / "manage.sock"),
        "observations": [],
    }
    control.update(
        sockets=paths,
        runtime_directory=str(runtime_control),
        persistent_directory=str(state / "control"),
        ledger=str(state / "control" / "originals.sqlite"),
        supervisor_uid=os.getuid(),
    )
    profile_binding = control["control"]["identity"]
    if not isinstance(profile_binding, str) or not profile_binding.strip():
        raise ValueError("The Simulation Profile requires a Control binding identity")
    # Each launch opens a new device. The Control ledger uses this binding to
    # distinguish historical grants from grants belonging to the new world.
    run_binding = f"{profile_binding}/{uuid4()}"
    control["control"]["identity"] = run_binding
    scene_inputs = [scene_digest, initial_digest, hardware["scenario"]]
    if head := head_asset(profile):
        path = Path(head)
        digest = profile["payload"]["sha256"][path.relative_to("payload").as_posix()]
        hardware["head_axes"] = {"path": path.as_posix(), "sha256": digest}
        scene_inputs.append({"head_axes_sha256": digest})
    if robot_preview is not None:
        scene, console_uid = robot_preview
        hardware["robot_pose"] = {
            "socket_path": str(runtime_control / "snapshots.sock"),
            "reader_uid": console_uid,
        }
        joints = [axis["name"] for axis in hardware["joints"]]
        if "head_axes" in hardware:
            joints.extend(scene.simulation.get("gimbal_joints", ()))
        write_json(run / "robot-preview.json", scene.preview_manifest("payload/scene", run_binding, joints))
    if skill is None:
        binding = control["control"]
        binding["modes"] = [modes[profile["operator_joint"]["mode"]]]
        binding["sources"] = []
        binding["device"].pop("policy_setup", None)
        binding["device"]["locomotion_session"] = False
        hardware.pop("motion", None)
        hardware["scenario"].pop("mode_actuation", None)
        return control, None, []

    actions, bindings, motion_bindings, reset_poses = project_motion_actions(profile, skill, modes, run_binding)
    if reset_poses:
        hardware["reset_poses"] = reset_poses
        scene_inputs.append({"reset_poses": reset_poses})
    if "head_axes" in hardware:
        for motion in bindings.values():
            mode = modes[motion["mode"]]
            scope = {"joints": {"resources": motion["resources"]}}
            if mode["scope"] not in ("body", scope):
                raise ValueError("Simulation locomotion requires the frozen body joint order")
            mode["scope"] = scope
    control["control"]["sources"] = [
        profile["control_source"]
        | {
            "uid": skill_uid,
            "role": "skill_runtime",
            "modes": sorted({binding["mode"] for binding in bindings.values()}),
        }
    ]
    observations = project_joint_observations(
        profile, skill, control, paths, run_binding, skill_uid, hardware["joints"]
    )
    sources = {binding["source"] for binding in motion_bindings.values()}
    if sources.intersection(observations):
        raise ValueError("Motion and joint observations require distinct evidence source names")
    motion = profile["motion"]
    ground = motion.get("transition_ground_geom")
    needs_ground = any(binding["kind"] == "transition" for binding in motion_bindings.values())
    if needs_ground and (not isinstance(ground, str) or not ground.strip()):
        raise ValueError("Transition evidence requires a scene ground plane geometry")
    if needs_ground:
        scene_inputs.append(ground)
    calibration_digest = sha256_bytes(
        json.dumps(scene_inputs, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    )
    basis = {
        key: motion[key]
        for key in ("machine", "reference_frame", "reference_point", "calibration_version")
    }
    motion_path = str(runtime_control / "motion.sock")
    io_timeout = skill["limits"]["io_timeout_ms"]
    milliseconds(io_timeout)
    hardware["motion"] = basis | {
        "socket_path": motion_path,
        "client_uid": skill_uid,
        "run_binding": run_binding,
        "bindings": motion_bindings,
        "max_age_ms": motion["max_age_ms"],
        "calibration_sha256": calibration_digest,
        "io_timeout": {"secs": io_timeout // 1000, "nanos": (io_timeout % 1000) * 1_000_000},
    }
    if needs_ground:
        hardware["motion"]["transition_ground_geom"] = ground
    source_settings = basis | {
        "kind": "walk_motion",
        "socket_path": motion_path,
        "provider_uid": uid,
        "calibration_sha256": calibration_digest,
    }
    manual_actions = [
        action for action in actions if action["command"]["kind"] in ("manual_walk", "manual_transition")
    ]
    if manual_actions:
        device = control["control"]["device"]
        stop = device["stop_confirmation"]
        duration = duration_ns(stop["minimum_duration"])
        velocity = device["stopped_velocity_rad_per_s"]
        for action in manual_actions:
            action["switch_feedback"] = {
                "joints": [axis["name"] for axis in hardware["joints"]],
                "stopped_velocity_rad_per_s": velocity,
                "window_ns": duration,
            }
        source_settings["stop_witness"] = {
            "scene_sha256": scene_digest,
            "max_feedback_age_ns": duration_ns(device["max_feedback_age"]),
            "max_sample_gap_ns": duration_ns(stop["max_sample_gap"]),
            "minimum_duration_ns": duration,
            "stopped_velocity_rad_per_s": velocity,
        }
    skill.update(
        socket_path=str(runtime_skill / "task.sock"),
        database_path=str(state / "skill" / "tasks.sqlite"),
        robot_control={
            "socket_path": paths["skill"],
            "readback": skill["robot_control"]["readback"],
            "bindings": bindings,
        },
        observation_sources=observations | {source: source_settings.copy() for source in sorted(sources)},
    )
    return control, skill, actions


def project_head_axes(control, run):
    from simulation.mujoco.scene_assets import read_simulation_settings

    hardware = control["hardware"]
    head = hardware["head_axes"]
    contents = (run / head["path"]).read_bytes()
    if sha256_bytes(contents) != head["sha256"]:
        raise ValueError("The simulation head axes do not match the staged payload")
    axes = json.loads(contents)
    scene = hardware["scene"]
    head_names = read_simulation_settings(run / scene["path"], scene["sha256"]).get("gimbal_joints")
    if (
        not isinstance(head_names, list)
        or len(head_names) != 3
        or not isinstance(axes, dict)
        or axes.keys() != {"schema_version", "pitch", "yaw", "roll"}
    ):
        raise ValueError("The simulation requires three declared head actuators")
    joints = hardware["joints"]
    joint_ids = {joint["id"] for joint in joints}
    available_ids = [axis for axis in range(256) if axis not in joint_ids][:3]
    if len(available_ids) != 3:
        raise ValueError("The simulation has no unused device IDs for the head axes")
    hardware["joints"] = [
        *joints,
        *(
            {"id": device_id, "name": name, "limits_rad": axes[axis]["range_rad"]}
            for device_id, name, axis in zip(available_ids, head_names, ("pitch", "yaw", "roll"), strict=True)
        ),
    ]
    return head_names


def project_operator_joint(settings, control, uid, head_names, *, allow_shared_role_uid=False):
    if not isinstance(settings, dict) or settings.keys() != {"mode", "source", "observation"}:
        raise ValueError("Invalid simulation operator joint settings")
    if uid is None:
        raise ValueError("Joint control requires a separate Console service identity")
    binding = control["control"]
    source, observation = settings["source"], settings["observation"]

    def duplicate_uid(item):
        return item["uid"] == uid and (not allow_shared_role_uid or item["role"] == "independent")

    if (
        not isinstance(source, dict)
        or source.keys() != {"identity", "generation"}
        or not isinstance(source["identity"], str)
        or not source["identity"].strip()
        or type(source["generation"]) is not int
        or source["generation"] <= 0
        or any(duplicate_uid(item) or item["identity"] == source["identity"] for item in binding["sources"])
    ):
        raise ValueError("Joint control requires an independent Console source")
    if not isinstance(observation, dict) or observation.keys() != {"capacity", "check_period"}:
        raise ValueError("Invalid Console joint observation settings")
    mode = next((mode for mode in binding["modes"] if mode["name"] == settings["mode"]), None)
    if mode is None or mode["scope"] != "joint" or mode.get("tracking") is not None:
        raise ValueError("Joint control requires a configured single-joint Control mode")
    sockets = control["sockets"]
    observation_socket = Path(sockets["control"]).with_name("console-observation.sock")
    sockets["observations"].append(
        observation | {"path": str(observation_socket), "uid": uid, "feedback": True, "receipts": False}
    )
    binding["sources"].append(source | {"uid": uid, "role": "independent", "modes": [mode["name"]]})
    binding["observation_readers"] = binding.get("observation_readers", 0) + 1
    argv = [
        "--control-scope",
        "joint",
        sockets["control"],
        binding["identity"],
        mode["name"],
        "--observation-socket",
        observation_socket,
    ]
    if head_names is not None:
        pitch, yaw, roll = head_names
        argv.extend(["--head-axes", yaw, pitch, roll])
    return argv


def project_s2_host(profile, skill, run, identity, *, socket_root=None):
    if socket_root is None:
        socket_root = run
    decisions = [
        method["decision"]
        for method in skill["task_methods"]
        if (method.get("decision") or {}).get("kind") == "s2"
    ]
    host = profile.get("s2_host")
    if host is None and not decisions:
        return None
    if (
        identity is None
        or not isinstance(host, dict)
        or not decisions
        or not {"entry", "settings"} <= host.keys() <= {"entry", "settings", "read_files"}
    ):
        raise ValueError("S2 task methods require one configured simulation S2 Host")
    uid = identity["user"]
    skill_uid = profile["services"]["skill_uid"]
    if any(int(principal) in (uid, skill_uid) for principal in skill["principals"]):
        raise ValueError("The S2 Host and Skill Runtime cannot be Task clients")

    def installed_path(value):
        path = Path(value)
        member = path.relative_to("payload").as_posix()
        if member not in profile["payload"]["sha256"]:
            raise ValueError("The S2 entry and authority must be locked simulation payload members")
        return run / path

    node = Path(profile["executables"]["s2_node"])
    if not node.is_absolute():
        raise ValueError("The simulation S2 Host requires an absolute Node executable")
    entry = installed_path(host["entry"])
    settings = dict(host["settings"])
    if {"socket_path", "release_digest"} & settings.keys():
        raise ValueError("The simulation S2 socket and Skill Library digest are derived settings")
    credential = Path(settings["credential_file"])
    if not credential.is_absolute() or credential.resolve(strict=True) != credential:
        raise ValueError("S2 requires a canonical external credential file")
    metadata = credential.stat()
    if (
        not stat.S_ISREG(metadata.st_mode)
        or metadata.st_uid != uid
        or stat.S_IMODE(metadata.st_mode) not in (0o400, 0o600)
        or credential.is_relative_to(Path(profile["payload"]["directory"]).resolve())
    ):
        raise ValueError("S2 credentials must be external and private to the Host UID")
    for parent in credential.parents:
        ancestor = parent.stat()
        if ancestor.st_uid not in (0, uid) or (ancestor.st_mode & 0o022 and not ancestor.st_mode & stat.S_ISVTX):
            raise ValueError("S2 credential directories must be controlled by root or the Host UID")
    authority = installed_path(settings["authority_module"])
    read_files = host.get("read_files", [])
    if not isinstance(read_files, list) or not all(isinstance(path, str) for path in read_files):
        raise ValueError("S2 read_files must list locked payload files")
    files = {entry, authority, *(installed_path(path) for path in read_files)}
    # The Host can traverse to its locked code without joining the group that
    # can reach the Task and Control sockets. Keep the outer bridge gate root-owned.
    gate = socket_root / "s2"
    gate.mkdir(mode=0o700)
    set_s2_acl(["-b", "-k", "-m", f"u:{uid}:--x,u:{skill_uid}:--x"], [gate])
    directory = gate / "runtime"
    service_directory(directory, identity, 0o710)
    bridge = {"socket_path": str(directory / "host.sock"), "frame_bytes": settings["frame_bytes"]}
    for decision in decisions:
        if bridge.keys() & decision.keys():
            raise ValueError("The simulation S2 bridge is configured once in the S2 Host")
        decision.update(bridge)
    settings.update(bridge, release_digest=skill["library"]["sha256"], authority_module=str(authority))
    config = write_json(gate / "host.json", settings)
    config.chmod(0o400)
    directories = {run, socket_root}
    for path in files:
        directories.update(parent for parent in path.parents if parent.is_relative_to(run))
    for access, paths in (("--x", directories), ("r--", files | {config})):
        set_s2_acl(["-m", f"u:{uid}:{access}"], paths)
    return [node, entry], config, directory


def assistant_descriptions(actions, skill, catalog):
    if catalog["library"]["sha256"] != skill["library"]["sha256"]:
        raise ValueError("Assistant capability Library differs from the installed Skill Library")
    entries = {entry["entry_id"]: entry for entry in catalog["entries"]}
    descriptions = []
    fields = ("role", "applicable_scenario", "predispatch_information", "exit_condition")
    for action in actions:
        contract = entries[action["entry_id"]]["contract"]
        if contract["id"] != action["contract_id"] or any(
            not isinstance(contract.get(field), str) or not contract[field].strip() for field in fields
        ):
            raise ValueError(f"Missing verified Assistant description for {action['id']}")
        descriptions.append(
            {
                "id": action["id"],
                "method_version": action["method_version"],
                "description": {field: contract[field] for field in fields},
            }
        )
    return descriptions
