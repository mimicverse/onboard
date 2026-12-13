# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Pre-launch configuration, camera, realtime, S2, and motion evidence qualification."""

import json
import os
from pathlib import Path
import subprocess

from build.integrity import is_linux_x86_64_elf, sha256_bytes
from simulation.camera_identity import CAMERA_EXECUTABLE, stage_camera_executable
from simulation.identities import service_directory, share
from simulation.profiles import write_json


DANGEROUS_ENV_VARS = frozenset(
    {
        "LD_PRELOAD",
        "LD_AUDIT",
        "LD_DEBUG",
        "LD_DYNAMIC_WEAK",
        "LD_ORIGIN_PATH",
        "LD_PROFILE",
        "LD_SHOW_AUXV",
        "LD_USE_LOAD_BIAS",
        "LD_CONFIG_FILE",
        "PYTHONSTARTUP",
        "PYTHONINSPECT",
        "BASH_ENV",
        "ENV",
        "GCONV_PATH",
        "LOCPATH",
    }
)


def sanitized_env(env=None) -> dict[str, str]:
    base = os.environ if env is None else env
    return {k: v for k, v in base.items() if k not in DANGEROUS_ENV_VARS}


def check_configuration(command, run, timeout, description, **options):
    env = sanitized_env(options.pop("env", None))
    try:
        result = subprocess.run(command, cwd=run, env=env, capture_output=True, timeout=timeout, **options)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError(f"{description} qualification exceeded the startup timeout") from error
    if result.returncode != 0:
        raise ValueError(f"{description} rejected: {result.stderr.decode(errors='replace').strip()}")
    return result.stdout


def check_configuration_captured(argv, run, timeout, label, *, env=None, **options):
    try:
        result = subprocess.run(
            argv,
            cwd=run,
            env=sanitized_env(env),
            stdin=subprocess.DEVNULL,
            capture_output=True,
            timeout=timeout,
            **options,
        )
    except subprocess.TimeoutExpired as error:
        raise RuntimeError(f"{label} check exceeded the startup timeout") from error
    if result.returncode != 0:
        detail = result.stderr.decode(errors="replace").strip() or f"exit status {result.returncode}"
        raise RuntimeError(f"{label} check failed: {detail}")
    return result.stdout, result.stderr


def qualify_managed_configuration(run, timeout, command, path, component, **options):
    checked = json.loads(
        check_configuration(
            [*command, "check-config", "--config", path],
            run,
            timeout,
            f"{component} configuration",
            **options,
        )
    )
    if checked["config_sha256"] != sha256_bytes(path.read_bytes()):
        raise ValueError(f"{component} configuration qualification digest differs")
    return checked


def qualify_camera_provider(
    profile,
    control,
    run,
    console_origin,
    console_uid,
    identity,
    timeout,
    env,
    *,
    socket_root=None,
    check_config_fn=check_configuration,
):
    if socket_root is None:
        socket_root = run
    camera = profile["camera_provider"]
    supplied = Path(profile["executables"]["camera_provider"]).resolve(strict=True)
    binary = run / CAMERA_EXECUTABLE
    stage_camera_executable(supplied, binary)
    if not is_linux_x86_64_elf(binary.read_bytes()):
        raise ValueError("The simulation camera provider must be a Linux x86-64 ELF")
    if identity is not None:
        share(binary, identity["group"], 0o550)
    else:
        binary.chmod(0o700)
    directory = socket_root / "camera"
    service_directory(directory, identity, 0o750 if identity is not None else 0o700)
    endpoint = directory / "camera.sock"
    scene = control["hardware"]["scene"]
    configuration = write_json(
        run / "camera.json",
        {
            "schema_version": 1,
            "camera_config": str(run / camera["config"]),
            "scene": {"path": str(run / scene["path"]), "sha256": scene["sha256"]},
            "head_axes_enabled": "head_axes" in control["hardware"],
            "world_binding": control["control"]["identity"],
            "console_origin": console_origin,
            "console_uid": console_uid,
            "io_timeout_ms": profile["console"]["io_timeout_ms"],
            "socket_path": str(endpoint),
        },
    )
    if identity is not None:
        share(configuration, identity["group"], 0o440)
    else:
        configuration.chmod(0o400)
    report = json.loads(
        check_config_fn(
            [binary, "check-config", "--config", configuration],
            run,
            timeout,
            "Simulation camera configuration",
            env=env,
            **(identity or {}),
        )
    )
    expected = {
        "config_sha256",
        "protocol",
        "socket_path",
        "console_uid",
        "stream",
        "sensor_entity",
        "max_frame_bytes",
    }
    if (
        not isinstance(report, dict)
        or report.keys() != expected
        or report["protocol"] != "ONBCAM01"
        or report["config_sha256"] != sha256_bytes(configuration.read_bytes())
        or report["socket_path"] != str(endpoint)
        or report["console_uid"] != console_uid
        or any(not isinstance(report[field], str) or not report[field] for field in ("stream", "sensor_entity"))
        or type(report["max_frame_bytes"]) is not int
        or not 0 < report["max_frame_bytes"] < 2**32
    ):
        raise ValueError("Simulation camera did not qualify its configured stream")
    argv = [
        "--camera-preview",
        str(endpoint),
        report["stream"],
        report["sensor_entity"],
        str(report["max_frame_bytes"]),
    ]
    return binary, configuration, endpoint, argv


def qualify_realtime(
    run,
    timeout,
    relay,
    config_path,
    relay_uid,
    console_uid,
    socket_path,
    console,
    *,
    identity=None,
    check_config_fn=check_configuration,
):
    report = json.loads(
        check_config_fn(
            [relay, "check-config", "--config", config_path, "--service-uid", str(relay_uid)],
            run,
            timeout,
            "Realtime configuration",
            **(identity or {}),
        )
    )
    protocol = report.get("protocol") if isinstance(report, dict) else None
    if (
        not isinstance(protocol, str)
        or not protocol
        or report
        != {
            "config_sha256": sha256_bytes(config_path.read_bytes()),
            "socket_path": str(socket_path),
            "console_uid": console_uid,
            "protocol": protocol,
        }
        or not isinstance(console, dict)
        or console.get("realtime_relay")
        != {"socket_path": str(socket_path), "uid": relay_uid, "protocol": protocol}
    ):
        raise ValueError("Console Realtime configuration does not match the approved relay")


def qualify_s2_host(
    run,
    timeout,
    skill_report,
    command,
    host_path,
    identity,
    *,
    qualify_fn=qualify_managed_configuration,
):
    required = skill_report["s2_bridge_requirements"]
    report = qualify_fn(
        run,
        timeout,
        command,
        host_path,
        "S2 Host",
        env={"PATH": os.defpath},
        stdin=subprocess.DEVNULL,
        **identity,
    )
    offered = report["s2_bridge_offer"]
    if required != [offered]:
        raise ValueError("The simulation S2 Host offer differs from the Skill Runtime requirement")


def collect_motion_selections(
    profile, control, skill, actions, run, timeout, env, *, capture_readbacks=None, control_identity=None
):
    modes = {mode["name"]: mode for mode in control["control"]["modes"]}
    hardware = control["hardware"]
    motion = hardware["motion"]
    inventory = profile["payload"]["sha256"]

    def payload_member(path):
        relative = Path(path).relative_to("payload").as_posix()
        return run / "payload" / relative, inventory[relative]

    executables = profile["executables"]
    binary = Path(executables["control"]).resolve(strict=True)
    build = json.loads(binary.with_name("build.json").read_bytes())
    control_bytes = binary.read_bytes()
    if not is_linux_x86_64_elf(control_bytes):
        raise ValueError("Simulation Control must be a Linux x86-64 ELF")
    control_sha256 = sha256_bytes(control_bytes)
    if build["target"] != "x86_64-unknown-linux-gnu" or control_sha256 != build["artifact_sha256"]:
        raise ValueError("Simulation Control does not match its build record")
    control_artifact = {"target": "linux-x86_64", "sha256": control_sha256}
    sdk = build["archives"]["onboard-robot-control-sdk"]
    runtime = {"target": "linux-x86_64", "sha256": sha256_bytes(Path(executables["skill"]).read_bytes())}
    control_path = write_json(run / "control.json", control)
    if control_identity is not None:
        share(control_path, control_identity["group"], 0o440)
    captured_world = {}
    captured_policy = {}
    if capture_readbacks is not None:
        capture_readbacks.mkdir(parents=True, exist_ok=True)
    motions = []
    for action in actions:
        binding_id = action["binding_id"]
        binding = skill["robot_control"]["bindings"][binding_id]
        mode = binding["mode"]
        world_out, world_err = check_configuration_captured(
            [binary, "check-world", "--config", control_path, "--mode", mode],
            run,
            timeout,
            f"MuJoCo world for {mode}",
            env=env,
            **(control_identity or {}),
        )
        policy = modes[mode]["tracking"]["policy"]
        runtime_path = control["control"]["device"]["policy_setup"]["runtime"]
        runtime_digest = payload_member(runtime_path)[1]
        manifest, manifest_digest = payload_member(policy["manifest"])
        model_digest = payload_member(policy["model"])[1]
        policy_out, policy_err = check_configuration_captured(
            [binary, "check-policy", "--config", control_path, "--mode", mode],
            run,
            timeout,
            f"Control policy for {mode}",
            env=env,
            **(control_identity or {}),
        )
        if capture_readbacks is not None:
            (capture_readbacks / f"check-world-{mode}.stdout").write_bytes(world_out)
            (capture_readbacks / f"check-world-{mode}.stderr").write_bytes(world_err)
            (capture_readbacks / f"check-policy-{mode}.stdout").write_bytes(policy_out)
            (capture_readbacks / f"check-policy-{mode}.stderr").write_bytes(policy_err)
            captured_world[mode] = {
                "exit": 0,
                "stdout_sha256": sha256_bytes(world_out),
                "stderr_sha256": sha256_bytes(world_err),
            }
            captured_policy[mode] = {
                "exit": 0,
                "stdout_sha256": sha256_bytes(policy_out),
                "stderr_sha256": sha256_bytes(policy_err),
            }
        readback = json.loads(policy_out)
        transition = policy.get("transition")
        transition_assets = (
            {key: transition[key] for key in ("direction", "reference")} if transition is not None else None
        )
        if (
            readback.get("binding") != binding["run_binding"]
            or readback.get("mode") != mode
            or readback.get("model_sha256") != model_digest
            or readback["assets"]["model"] != policy["model"]
            or readback["assets"]["manifest"] != policy["manifest"]
            or readback["assets"]["runtime"] != runtime_path
            or readback["runtime_sha256"] != runtime_digest
            or readback["assets"].get("transition") != transition_assets
            or ("transition_grid" in readback) != (transition is not None)
        ):
            raise ValueError(f"Control policy readback differs from the installation: {mode}")
        selection = {
            "binding_id": binding_id,
            "control": {
                "artifact": control_artifact,
                "motion_protection_sha256": readback["motion_protection_sha256"],
                "contract": json.loads(manifest.read_bytes())["contract"],
                "mode": binding["mode"],
                "manifest_sha256": manifest_digest,
                "model_sha256": model_digest,
            },
            "control_sdk": {key: sdk[key] for key in ("source_commit", "sha256")},
            "evidence_source": motion["bindings"][binding_id]["source"],
            "method_id": action["method_id"],
            "method_version": action["method_version"],
            "motion_basis": {
                key: motion[key]
                for key in (
                    "machine",
                    "reference_frame",
                    "reference_point",
                    "calibration_version",
                    "calibration_sha256",
                )
            },
            "resources": binding["resources"],
            "scene_sha256": hardware["scene"]["sha256"],
            "skill_runtime": runtime,
        }
        if "reset_pose_sha256" in action:
            selection["reset_pose_sha256"] = action["reset_pose_sha256"]
        if transition is not None:
            selection["control"].update(
                direction=transition["direction"],
                reference_sha256=payload_member(transition["reference"])[1],
            )
            selection["transition_grid"] = readback["transition_grid"]
        motions.append(
            {
                "selection": selection,
                "grid": readback["tracking_grid"],
                "receipt_capacity": readback["receipt_capacity"],
            }
        )
    if capture_readbacks is not None:
        (capture_readbacks / "readbacks.json").write_text(
            json.dumps({"check_world": captured_world, "check_policy": captured_policy}, indent=2, sort_keys=True)
            + "\n"
        )
    return control_path, motions


def qualify_motion_evidence(
    profile, control, skill, actions, run, timeout, env, *, control_identity=None, skill_identity=None
):
    control_path, motions = collect_motion_selections(
        profile, control, skill, actions, run, timeout, env, control_identity=control_identity
    )
    library = skill["library"]
    entries = {entry["id"]: entry for entry in library["entries"]}
    for action, item in zip(actions, motions, strict=True):
        entry = entries[action["entry_id"]]
        name = Path(entry["evidence"]).relative_to("payload")
        if name.as_posix() not in profile["payload"]["sha256"]:
            raise ValueError(f"Unpinned motion evidence for {action['entry_id']}")
        item.update(report=entry["verification"], evidence=str(run / "payload" / name))

    request = {
        "library": library["manifest"],
        "library_sha256": library["sha256"],
        "motions": motions,
        "task_methods": skill["task_methods"],
    }
    qualification = json.loads(
        check_configuration(
            [profile["executables"]["skill"], "check-motion-evidence", "--target", "linux-x86_64"],
            run,
            timeout,
            "Motion evidence",
            env=env,
            input=json.dumps(request).encode(),
            **(skill_identity or {}),
        )
    )
    for action in actions:
        entries[action["entry_id"]].pop("evidence", None)
    if (
        not isinstance(qualification, dict)
        or set(qualification) != {"bounded_motion"}
        or type(qualification["bounded_motion"]) is not bool
    ):
        raise ValueError("Invalid motion evidence qualification response")
    bounded_motion = qualification["bounded_motion"]
    if bounded_motion:
        skill["bounded_simulation"] = True
    return control_path, bounded_motion


def verify_policy_materials(entry, policy, payload_pins):
    expected = {
        "control_model": (policy["model"], "application/octet-stream"),
        "control_manifest": (policy["manifest"], "application/json"),
    }
    if transition := policy.get("transition"):
        expected["transition_reference"] = (transition["reference"], "application/json")
    roles = {"control_model", "control_manifest", "transition_reference"}
    declared = {
        (material["role"], material["sha256"], material["media_type"])
        for material in entry["metadata"]["materials"]
        if material["role"] in roles
    }
    installed = {
        (role, payload_pins[Path(path).relative_to("payload").as_posix()], media_type)
        for role, (path, media_type) in expected.items()
    }
    if declared != installed:
        raise ValueError(f"Control policy materials differ from the Skill entry: {entry['entry_id']}")


def verified_motion_actions(actions, skill, report, reader_uid, control, payload_pins, payload_root):
    catalog = report["skill_catalog"]
    digest = skill["library"]["sha256"]
    if (
        catalog["schema_version"] != 1
        or catalog["library_format_version"] != 2
        or catalog["library"]["sha256"] != digest
    ):
        raise ValueError("Skill catalog version or Library digest differs from the installation")
    entries = {entry["entry_id"]: entry for entry in catalog["entries"]}
    methods = {(method["method_id"], method["version"]): method for method in catalog["task_methods"]}
    access = skill["principals"].get(str(reader_uid), {})
    permitted = set(access.get("bindings", []))
    policies = {
        mode["name"]: mode["tracking"]["policy"]
        for mode in control["control"]["modes"]
        if "policy" in (mode.get("tracking") or {})
    }
    staged = {pin: payload_root / path for path, pin in payload_pins.items()}
    for entry in entries.values():
        metadata = entry["metadata"]
        if metadata is None:
            continue
        for material in metadata["materials"]:
            # stage_payload has already verified these installed bytes against each pin.
            path = staged.get(material["sha256"])
            if path is None or path.stat().st_size != material["size_bytes"]:
                raise ValueError(f"Missing or mismatched {material['role']} material for {entry['entry_id']}")
    visible = []
    for action in actions:
        method = methods[action["method_id"], action["method_version"]]
        entry = entries[action["entry_id"]]
        step, = method["steps"]
        if (
            step["entry_id"] != entry["entry_id"]
            or step["entry_sha256"] != entry["entry_sha256"]
            or step["binding_id"] != action["binding_id"]
            or step["contract"]["sha256"] != entry["contract"]["sha256"]
        ):
            raise ValueError(f"Selected action differs from the verified catalog: {action['id']}")
        matched = [binding for binding in entry["bindings"] if binding["binding_id"] == action["binding_id"]]
        if (
            len(matched) != 1
            or matched[0]["object"] != action["object"]
            or (matched[0].get("dispatch") or {}).get("mode") != action["control_mode"]
        ):
            raise ValueError(f"Selected device differs from the verified binding: {action['id']}")
        if entry["metadata"] is not None:
            verify_policy_materials(entry, policies[action["control_mode"]], payload_pins)
        operations = set(method["operations"])
        if not {"start", "cancel"} <= operations:
            raise ValueError(f"Unsupported motion operations: {action['id']}")
        kind = action["command"]["kind"]
        if ("stop" in operations) != (kind == "manual_walk") or (
            "update_target" in operations
        ) != (kind == "manual_walk"):
            raise ValueError(f"Action commands differ from the verified method: {action['id']}")
        if action["binding_id"] not in permitted or not method["execution_allowed"] or not entry["execution_allowed"]:
            continue
        row = dict(action, contract_id=entry["contract"]["id"], library_sha256=digest)
        metadata = entry["metadata"]
        if metadata is None:
            raise ValueError(f"Verified Library entry requires format 2 metadata: {entry['entry_id']}")
        row.update(display_name=metadata["display_name"], maturity=metadata["maturity"])
        if warnings := metadata["required_warnings"]:
            row["warning"] = "\n".join(warning["text"] for warning in warnings)
        visible.append(row)
    return visible
