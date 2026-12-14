# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Launch Onboard in MuJoCo and open its Web Console."""

import argparse
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import stat
import sys
from tempfile import TemporaryDirectory
from time import sleep
from typing import Any


CHECKOUT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(CHECKOUT))

from build.integrity import sha256_bytes
from build.locked_json import json_object
from simulation.control_supply import PYTHON_DIRECTORY, stage_installed_control_runtime
from simulation.identities import (
    LaunchIdentities,
    UNIX_SOCKET_PATH_LIMIT,
    cpu_placement,
    select_socket_root,
    service_directory,
    set_s2_acl,
    share,
    simulation_identities,
)
from simulation.profiles import (
    RELAY_MEMBER,
    address,
    available_poses,
    camera_provider_settings,
    console_media_arguments,
    desktop_browser,
    head_asset,
    load_profile_document as _load_profile_document,
    milliseconds,
    packaged_realtime_relay,
    profile_bundle_location,
    read_strict_checksums,
    realtime_credentials,
    realtime_settings,
    resolve_payload_member,
    resolve_pose_profile,
    resolve_profile_paths,
    stage_payload,
    validate_skill_profile,
    write_json,
)
from simulation.projection import (
    assistant_descriptions,
    project,
    project_head_axes,
    project_motion_actions,
    project_operator_joint,
    project_s2_host,
)
from simulation.qualification import (
    check_configuration,
    collect_motion_selections,
    qualify_camera_provider,
    qualify_managed_configuration,
    qualify_motion_contracts,
    qualify_motion_evidence,
    qualify_realtime,
    qualify_s2_host,
    sanitized_env,
    verified_motion_actions,
)
from simulation.supervisor import NotifySocket, Runtime, service_ready, start_s2_host


PACKAGED = Path(__file__).suffix == ".pyc"
if PACKAGED:
    sys.path.insert(0, str(CHECKOUT / PYTHON_DIRECTORY))


@dataclass(frozen=True, slots=True)
class PreparedLaunch:
    control: dict
    operator_argv: list
    actions: list
    control_path: Path
    skill_path: Path | None
    skill: dict | None
    host: tuple | None
    skill_report: dict


@dataclass(frozen=True, slots=True)
class VoicePlan:
    relay: Path
    relay_path: Path
    relay_socket: Path
    credentials: Path
    voice_argv: list


def load_profile_document(path: Path, *, packaged_sums=None, require_checksum: bool = False):
    return _load_profile_document(
        path,
        checkout=CHECKOUT,
        packaged=PACKAGED,
        packaged_sums=packaged_sums,
        require_checksum=require_checksum,
    )


def load_profile(
    path: Path,
    *,
    prepare_request: bool = False,
    packaged_sums: dict[str, str] | None = None,
    require_checksum: bool = False,
    single_joint_only: bool = False,
):
    profile, base_dir = load_profile_document(
        path,
        packaged_sums=packaged_sums,
        require_checksum=require_checksum,
    )
    return resolve_profile_paths(
        profile,
        base_dir,
        single_joint_only=single_joint_only,
        prepare_request=prepare_request,
    )


def snapshot_environment(run: Path, control_runtime: Path = CHECKOUT) -> dict[str, str]:
    if sys.implementation.name != "cpython" or sys.version_info[:2] != (3, 12):
        raise ValueError("Start Onboard with CPython 3.12")
    if PACKAGED:
        site = CHECKOUT / PYTHON_DIRECTORY
        if not site.is_dir():
            raise ValueError("Simulation release lacks its application-private Python dependencies")
    else:
        if sys.prefix == sys.base_prefix:
            raise ValueError("Start the source checkout with its locked virtual environment")
        site = Path(sys.prefix) / "lib" / "python3.12" / "site-packages"
    return sanitized_env(os.environ) | {
        "PYTHONPATH": os.pathsep.join(map(str, (control_runtime, site))),
        "PYTHONDONTWRITEBYTECODE": "1",
        "PYTHONPYCACHEPREFIX": str(run / "python-cache"),
        "PYTHONNOUSERSITE": "1",
        "PYTHONSAFEPATH": "1",
        "PYTHONHOME": sys.base_prefix,
        "LD_LIBRARY_PATH": str(Path(sys.base_prefix) / "lib"),
        "OPENBLAS_NUM_THREADS": "1",
    }


@contextmanager
def control_environment(profile: dict, run: Path):
    control_runtime = run / "control-runtime"
    stage_installed_control_runtime(Path(profile["executables"]["control"]).resolve(strict=True), control_runtime)
    env = snapshot_environment(run, control_runtime)
    sys.path.insert(0, str(control_runtime))
    try:
        yield env, control_runtime
    finally:
        sys.path.remove(str(control_runtime))


@dataclass(frozen=True)
class LaunchContext:
    """Typed projection and qualification inputs for one simulation launch."""

    profile: dict[str, Any]
    run: Path
    state: Path
    control_uid: int | None
    console_uid: int | None
    observer_cpus: list[int] | None
    enable_skill: bool
    skill_uid: int | None = None
    s2_identity: dict[str, Any] | None = None
    socket_root: Path | None = None
    allow_shared_role_uid: bool = False
    remap_console_principal: dict[str, Any] | None = None
    control_identity: dict[str, Any] | None = None
    skill_identity: dict[str, Any] | None = None
    sealed: bool = False
    checksums: dict[str, str] | None = None
    models_dir: Path | None = None


def prepare_device_projection(
    context: LaunchContext,
) -> tuple[dict[str, Any], dict[str, Any] | None, list[dict[str, Any]], list[str], dict[str, str]]:
    if context.sealed and context.models_dir is not None:
        raise ValueError("--sealed cannot be combined with --models-dir")
    if context.sealed and context.checksums is None:
        raise ValueError("--sealed requires verified SHA256SUMS checksums")
    profile = context.profile
    run = context.run
    required = None
    if not context.enable_skill:
        paths = [profile["scene"], profile["initial_pose"], head_asset(profile)]
        if camera := camera_provider_settings(profile):
            paths.append(camera["config"])
        required = {
            resolve_payload_member(path, label="Simulation payload member", allow_scene_json=True)
            for path in paths
            if path is not None
        }
    stage_kwargs: dict[str, Any] = {}
    if required is not None:
        stage_kwargs["required"] = required
    if context.checksums is not None:
        stage_kwargs["checksums"] = context.checksums
    if context.models_dir is not None:
        stage_kwargs["models_dir"] = context.models_dir
    scene, payload_digests = stage_payload(profile, run, **stage_kwargs)
    reader = os.getuid() if context.console_uid is None else context.console_uid
    project_kwargs: dict[str, Any] = {
        "payload_digests": payload_digests,
        "robot_preview": (scene, reader),
        "enable_skill": context.enable_skill,
        "skill_uid": context.skill_uid,
    }
    if context.socket_root is not None and context.socket_root != run:
        project_kwargs["socket_root"] = context.socket_root
    if context.remap_console_principal is not None:
        project_kwargs["remap_console_principal"] = context.remap_console_principal
    control, skill, actions = project(
        profile,
        run,
        context.state,
        context.control_uid,
        context.observer_cpus,
        **project_kwargs,
    )
    if "head_axes" in control["hardware"]:
        project_head_axes(control, run)
    operator = profile.get("operator_joint")
    operator_argv = (
        project_operator_joint(
            operator,
            control,
            context.console_uid,
            allow_shared_role_uid=context.allow_shared_role_uid,
        )
        if operator is not None
        else []
    )
    return control, skill, actions, operator_argv, payload_digests


def prepare_launch(
    context: LaunchContext,
    *,
    timeout: float,
    env: dict[str, str],
) -> PreparedLaunch:
    profile = context.profile
    run = context.run
    control, skill, actions, operator_argv, payload_digests = prepare_device_projection(context)
    if skill is None:
        control_path = write_json(run / "control.json", control)
        return PreparedLaunch(control, operator_argv, actions, control_path, None, None, None, {})

    host = project_s2_host(
        profile,
        skill,
        run,
        context.s2_identity,
        payload_digests=payload_digests,
        socket_root=context.socket_root,
    )
    skill_binary = Path(profile["executables"]["skill"])
    if not skill_binary.is_absolute():
        raise ValueError("The Simulation Profile requires an absolute Skill executable path")
    if context.control_identity is not None or context.skill_identity is not None:
        group = (context.control_identity or context.skill_identity)["group"]
        payload_dir = run / "payload"
        if payload_dir.is_dir():
            for directory, _, files in os.walk(payload_dir):
                share(directory, group, 0o750)
                for name in files:
                    share(Path(directory) / name, group, 0o440)
    if context.sealed:
        qualify_kwargs: dict[str, Any] = {"payload_digests": payload_digests}
        if context.control_identity is not None or context.skill_identity is not None:
            qualify_kwargs["control_identity"] = context.control_identity
            qualify_kwargs["skill_identity"] = context.skill_identity
        control_path, _ = qualify_motion_evidence(
            profile, control, skill, actions, run, timeout, env, **qualify_kwargs
        )
    else:
        contract_kwargs: dict[str, Any] = {"payload_digests": payload_digests}
        if context.control_identity is not None:
            contract_kwargs["control_identity"] = context.control_identity
        control_path = qualify_motion_contracts(
            profile, control, skill, actions, run, timeout, env, **contract_kwargs
        )

    skill_path = write_json(run / "skill.json", skill)
    if context.skill_identity is not None:
        share(skill_path, context.skill_identity["group"], 0o440)
        report = qualify_managed_configuration(
            run, timeout, [skill_binary], skill_path, "Skill Runtime", **context.skill_identity
        )
    else:
        report = qualify_managed_configuration(run, timeout, [skill_binary], skill_path, "Skill Runtime")
    reader_uid = os.getuid() if context.console_uid is None else context.console_uid
    actions = verified_motion_actions(actions, skill, report, reader_uid, control, run / "payload")
    if host is not None:
        host_command, host_path, _ = host
        qualify_s2_host(
            run,
            timeout,
            report,
            host_command,
            host_path,
            context.s2_identity,
            qualify_fn=qualify_managed_configuration,
        )
    return PreparedLaunch(control, operator_argv, actions, control_path, skill_path, skill, host, report)


def _resolve_launch_identities(
    profile: dict,
    browser: list[str] | None,
    camera: dict | None,
    independent_operator: bool,
    voice_config: Path | None,
) -> tuple[LaunchIdentities, dict | None]:
    realtime = None
    is_root = os.geteuid() == 0
    s2 = profile.get("s2_host") is not None
    if is_root:
        identities = simulation_identities(profile, None, launch_browser=browser is not None)
        if voice_config is not None:
            try:
                settings = realtime_settings(json_object(voice_config.read_bytes()))
                voice_identities = simulation_identities(profile, settings, launch_browser=browser is not None)
            except (OSError, TypeError, ValueError) as error:
                print(f"Realtime relay unavailable: {error}", file=sys.stderr, flush=True)
            else:
                realtime, identities = settings, voice_identities
        single_user = False
    else:
        if s2:
            raise ValueError("S2 host requires root supervision for separate service UIDs")
        if "services" in profile:
            simulation_identities(profile, None, launch_browser=False)
        if voice_config is not None:
            print(
                "Realtime relay unavailable: Voice requires separate Console and relay service UIDs",
                file=sys.stderr,
                flush=True,
            )
        identities = {}
        single_user = True
    control_identity = identities.get("control")
    skill_identity = identities.get("skill", control_identity)
    console_identity = identities.get("console")
    user_uid = os.getuid()
    if single_user and user_uid == 0:
        raise ValueError("Single-user desktop mode requires a non-root user account")
    console_uid = user_uid if single_user else (None if console_identity is None else console_identity["user"])
    control_uid = user_uid if control_identity is None else control_identity["user"]
    skill_uid = user_uid if skill_identity is None else skill_identity["user"]
    configured_console_uid = (profile.get("services") or {}).get("console_uid") if single_user else None
    remap = (
        (configured_console_uid, console_uid)
        if single_user and isinstance(configured_console_uid, int) and configured_console_uid != console_uid
        else None
    )
    if single_user and ("services" in profile or independent_operator or camera is not None):
        print(
            f"Running in single-user desktop mode (UID {user_uid}); run with sudo for separate service UIDs.",
            file=sys.stderr,
            flush=True,
        )
    return (
        LaunchIdentities(
            identities=identities,
            single_user=single_user,
            user_uid=user_uid,
            control=control_identity,
            skill=skill_identity,
            s2=identities.get("s2"),
            browser=identities.get("browser"),
            console=console_identity,
            relay=identities.get("relay"),
            camera=identities.get("camera"),
            control_uid=control_uid,
            skill_uid=skill_uid,
            console_uid=console_uid,
            remap_console_principal=remap,
        ),
        realtime,
    )


def _configure_voice_plan(
    profile: dict,
    prepared: PreparedLaunch,
    ids: LaunchIdentities,
    realtime: dict | None,
    run: Path,
    state: Path,
    socket_root: Path,
    startup_timeout: float,
    console_argv: list,
    configs: list[Path],
    check_console,
) -> VoicePlan | None:
    if realtime is None:
        return None
    executables = profile["executables"]
    voice_argv = []
    try:
        relay_uid = ids.relay["user"]
        relay = (
            packaged_realtime_relay(CHECKOUT)
            if PACKAGED
            else Path(executables["console"]).with_name(Path(RELAY_MEMBER).name)
        )
        credentials = realtime_credentials(realtime["credential_directory"], relay_uid)
        relay_directory = socket_root / "realtime"
        service_directory(relay_directory, ids.relay, 0o750)
        relay_socket = relay_directory / "relay.sock"
        relay_path = write_json(
            run / "realtime.json",
            realtime["settings"]
            | {"version": 1, "socket": str(relay_socket), "console_uid": ids.console_uid},
        )
        if ids.relay is not None:
            share(relay_path, ids.relay["group"], 0o440)
        relay_args = ["--realtime-turns", relay_socket, str(relay_uid)]
        console = check_console([*console_argv[1:], *relay_args])
        qualify_realtime(
            run,
            startup_timeout,
            relay,
            relay_path,
            relay_uid,
            ids.console_uid,
            relay_socket,
            console,
            identity=ids.relay,
            check_config_fn=check_configuration,
        )
    except (KeyError, OSError, TypeError, RuntimeError, ValueError) as error:
        print(f"Realtime relay unavailable: {error}", file=sys.stderr, flush=True)
        return None
    configs.append(relay_path)
    voice_argv.extend(relay_args)

    principals = prepared.skill.get("principals") if prepared.skill else None
    if (
        {"retained_turns", "retention_ms"} & realtime.keys()
        and isinstance(principals, dict)
        and str(ids.console_uid) in principals
        and prepared.actions
    ):
        try:
            capacity = realtime["retained_turns"]
            retention = realtime["retention_ms"]
            if any(type(value) is not int or value <= 0 for value in (capacity, retention)):
                raise ValueError("Voice skill request capacity and retention must be positive integers")
            descriptions = assistant_descriptions(
                prepared.actions, prepared.skill, prepared.skill_report["skill_catalog"]
            )
            descriptions_path = write_json(run / "assistant-descriptions.json", descriptions)
            turn_state = state / "realtime"
            service_directory(turn_state, ids.console, 0o700, exist_ok=True)
            tool_args = [
                turn_state,
                str(capacity),
                str(retention),
                "--assistant-descriptions",
                descriptions_path,
            ]
            check_console([*console_argv[1:], *voice_argv, *tool_args])
        except (KeyError, OSError, TypeError, RuntimeError, ValueError) as error:
            print(f"Voice skill commands unavailable: {error}", file=sys.stderr, flush=True)
        else:
            configs.append(descriptions_path)
            voice_argv.extend(tool_args)
    return VoicePlan(relay, relay_path, relay_socket, credentials, voice_argv)


@contextmanager
def _signal_handlers(handler):
    previous = {event: signal.getsignal(event) for event in (signal.SIGINT, signal.SIGTERM)}
    for event in previous:
        signal.signal(event, handler)
    try:
        yield
    finally:
        for event, prior in previous.items():
            signal.signal(event, prior)


def launch(
    profile: dict,
    *,
    voice_config: Path | None = None,
    sealed: bool = False,
    checksums: dict[str, str] | None = None,
    models_dir: Path | None = None,
) -> None:
    if sealed and models_dir is not None:
        raise ValueError("--sealed cannot be combined with --models-dir")
    if sealed and checksums is None:
        raise ValueError("--sealed requires verified SHA256SUMS checksums")
    if profile["schema_version"] != 1:
        raise ValueError("Unsupported Simulation Profile version")
    independent_operator = "operator_joint" in profile
    enable_skill = profile.get("skill") is not None
    if enable_skill:
        validate_skill_profile(profile["skill"])
    elif not independent_operator:
        raise ValueError("The Simulation Profile requires a Skill configuration or single-motor control")

    executables = profile["executables"]
    console_address = address(profile["console"]["port"])
    console_origin = f"http://{console_address}/"
    browser = desktop_browser(profile)
    media = profile["console"].get("media", [])
    media_argv = console_media_arguments(media)
    startup_timeout = milliseconds(profile["startup_timeout_ms"])
    shutdown_timeout = milliseconds(profile["shutdown_timeout_ms"])
    camera = camera_provider_settings(profile)
    if camera is not None and any(group[0] == "--camera-preview" for group in media):
        raise ValueError("The simulation camera and an external camera cannot both supply the main image")

    ids, realtime = _resolve_launch_identities(profile, browser, camera, independent_operator, voice_config)
    required_executables = ["control", "console"] + (["camera_provider"] if camera is not None else [])
    if any(not Path(executables[name]).is_absolute() for name in required_executables):
        raise ValueError("The Simulation Profile requires absolute executable paths")

    allowed_cpus = os.sched_getaffinity(0)
    placement = cpu_placement(profile, allowed_cpus, allow_default=True)
    if placement is not None:
        print(
            f"CPU affinity: control={','.join(map(str, sorted(placement[1])))} "
            f"services={','.join(map(str, sorted(placement[2])))}",
            flush=True,
        )
    base = Path(profile["runtime_directory"])
    base.mkdir(mode=0o700, parents=True, exist_ok=True)
    base = base.resolve(strict=True)
    if any(character in str(base) for character in "\n\r"):
        raise ValueError("Invalid simulation runtime directory")
    state = Path(profile["state_directory"]).resolve()
    state.mkdir(mode=0o700, parents=True, exist_ok=True)

    with ExitStack() as resources:
        if ids.s2 is not None:
            resources.callback(os.umask, os.umask(0o077))
        lock = os.open(state / "launch.lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        resources.callback(os.close, lock)
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run = Path(resources.enter_context(TemporaryDirectory(dir=base, prefix="ob-")))
        socket_root = select_socket_root(run, resources)
        env, control_runtime = resources.enter_context(control_environment(profile, run))
        group = ids.control["group"] if ids.identities else None
        if group is not None:
            share(state, group, 0o710)
            share(run, group, 0o750)
            if socket_root != run:
                share(socket_root, group, 0o750)
            for directory, _, files in os.walk(control_runtime):
                share(directory, group, 0o750)
                for name in files:
                    share(Path(directory) / name, group, 0o440)
        service_directory(state / "control", ids.control, 0o700, exist_ok=True)
        service_directory(socket_root / "control", ids.control, 0o750 if ids.identities else 0o700)
        if browser is not None:
            service_directory(run / "browser", ids.browser, 0o700)

        observer_cpus = sorted(placement[2]) if placement is not None else None
        prepared = _prepare_launch_checked(
            profile,
            run,
            state,
            socket_root,
            ids,
            observer_cpus,
            startup_timeout,
            env,
            enable_skill=enable_skill,
            sealed=sealed,
            checksums=checksums,
            models_dir=models_dir,
        )
        if group is not None:
            for shared in (control_runtime, run / "payload"):
                for directory, _, files in os.walk(shared):
                    share(directory, group, 0o750)
                    for name in files:
                        share(Path(directory) / name, group, 0o440)

        manual_actions = any(
            action["command"]["kind"] in ("manual_walk", "manual_transition") for action in prepared.actions
        )
        console_control_argv = _console_control_arguments(profile, prepared.operator_argv, manual_actions)
        motion_path = write_json(run / "motion-actions.json", prepared.actions) if prepared.actions else None
        model_path = run / "robot-preview.json"
        pose_socket = socket_root / "control" / "snapshots.sock"
        camera_plan = None
        if camera is not None:
            camera_plan = qualify_camera_provider(
                profile,
                prepared.control,
                run,
                console_origin,
                ids.console_uid,
                ids.camera,
                startup_timeout,
                env,
                socket_root=socket_root,
                check_config_fn=check_configuration,
            )
            media_argv.extend(camera_plan[3])

        console_argv = _build_console_argv(
            profile, prepared, console_address, console_control_argv, model_path, pose_socket, media_argv, motion_path
        )
        configs = [prepared.control_path]
        if prepared.skill_path is not None:
            configs.append(prepared.skill_path)
        if motion_path is not None:
            configs.append(motion_path)

        def check_console(arguments):
            if group is not None:
                for config in (*configs, model_path):
                    if config.exists():
                        share(config, group, 0o440)
            return json.loads(
                check_configuration(
                    [console_argv[0], "check-config", *arguments],
                    run,
                    startup_timeout,
                    "Console configuration",
                    **(ids.console or {}),
                )
            )

        if console_control_argv or media_argv:
            check_console(console_argv[1:])
        voice_plan = _configure_voice_plan(
            profile,
            prepared,
            ids,
            realtime,
            run,
            state,
            socket_root,
            startup_timeout,
            console_argv,
            configs,
            check_console,
        )
        control_argv = [executables["control"], "serve", "--config", prepared.control_path]
        if placement is not None:
            taskset, control_cpus, service_cpus = placement
            control_argv[:0] = [taskset, "--cpu-list", ",".join(map(str, sorted(control_cpus)))]
            os.sched_setaffinity(0, service_cpus)
            resources.callback(os.sched_setaffinity, 0, allowed_cpus)
        if group is not None:
            for config in (*configs, model_path):
                share(config, group, 0o440)

        local_methods = any(
            (method.get("decision") or {}).get("kind") != "s2"
            for method in (prepared.skill or {}).get("task_methods", ())
        )
        runtime = Runtime(
            run,
            state,
            startup_timeout,
            shutdown_timeout,
            independent_operator=independent_operator,
            local_methods=local_methods,
        )
        # Services can send shutdown notifications until their processes exit.
        notification_sockets = resources.enter_context(ExitStack())
        resources.enter_context(runtime.managed())
        resources.enter_context(_signal_handlers(runtime.signal_stop))

        _start_and_supervise(
            runtime,
            notification_sockets,
            profile,
            prepared,
            ids,
            run,
            state,
            socket_root,
            env,
            group,
            control_argv,
            pose_socket,
            console_argv,
            console_origin,
            voice_plan,
            camera_plan,
            browser,
            independent_operator,
        )


def _prepare_launch_checked(
    profile: dict[str, Any],
    run: Path,
    state: Path,
    socket_root: Path,
    ids: LaunchIdentities,
    observer_cpus: list[int] | None,
    startup_timeout: float,
    env: dict[str, str],
    *,
    enable_skill: bool,
    sealed: bool = False,
    checksums: dict[str, str] | None = None,
    models_dir: Path | None = None,
) -> PreparedLaunch:
    """Prepare the launch strictly for the declared capability mode (never silently downgrade)."""
    context = LaunchContext(
        profile=profile,
        run=run,
        state=state,
        control_uid=ids.control_uid,
        console_uid=ids.console_uid,
        observer_cpus=observer_cpus,
        enable_skill=enable_skill,
        skill_uid=ids.skill_uid,
        s2_identity=ids.s2,
        socket_root=socket_root,
        allow_shared_role_uid=ids.single_user,
        remap_console_principal=ids.remap_console_principal,
        control_identity=ids.control,
        skill_identity=ids.skill,
        sealed=sealed,
        checksums=checksums,
        models_dir=models_dir,
    )
    if enable_skill:
        service_directory(state / "skill", ids.skill, 0o700, exist_ok=True)
        service_directory(socket_root / "skill", ids.skill, 0o750 if ids.identities else 0o700)
    return prepare_launch(context, timeout=startup_timeout, env=env)


def _console_control_arguments(profile: dict, operator_argv: list, manual_actions: bool) -> list:
    idle_ms = profile["console"].get("control_idle_ms")
    if manual_actions or operator_argv:
        if idle_ms is None:
            raise ValueError("Console motion requires console.control_idle_ms")
        milliseconds(idle_ms)
        return ["--control-idle-ms", str(idle_ms), *operator_argv]
    if idle_ms is not None:
        raise ValueError("Console control idle timeout requires a motion session or joint control")
    return []


def _build_console_argv(
    profile: dict,
    prepared: PreparedLaunch,
    console_address: str,
    console_control_argv: list,
    model_path: Path,
    pose_socket: Path,
    media_argv: list,
    motion_path: Path | None,
) -> list:
    argv = [profile["executables"]["console"], console_address]
    if prepared.skill is not None:
        argv.append(prepared.skill["socket_path"])
    argv.extend(
        [
            str(profile["console"]["io_timeout_ms"]),
            "--http-workers",
            str(profile["console"]["workers"]),
            *console_control_argv,
            "--robot-preview",
            model_path,
            "--robot-pose-socket",
            pose_socket,
            "--simulation-reset",
            "--backend-label",
            "MuJoCo simulation",
            "--camera-label",
            "Simulation camera",
            "--local-camera-preview",
            "--disable-robot-target",
            *media_argv,
        ]
    )
    if motion_path is not None:
        argv.extend(["--motion-actions", motion_path])
    return argv


def _start_and_supervise(
    runtime: Runtime,
    notification_sockets: ExitStack,
    profile: dict,
    prepared: PreparedLaunch,
    ids: LaunchIdentities,
    run: Path,
    state: Path,
    socket_root: Path,
    env: dict[str, str],
    group: int | None,
    control_argv: list,
    pose_socket: Path,
    console_argv: list,
    console_origin: str,
    voice_plan: VoicePlan | None,
    camera_plan,
    browser: list[str] | None,
    independent_operator: bool,
) -> None:
    executables = profile["executables"]
    runtime.start("control", control_argv, env=env, identity=ids.control)
    control_endpoints = [pose_socket]
    if prepared.skill_path is not None:
        control_endpoints.append(Path(prepared.control["sockets"]["skill"]))
    if prepared.operator_argv:
        control_endpoints.append(Path(prepared.control["sockets"]["control"]))
        control_endpoints.extend(
            Path(source["path"])
            for source in prepared.control["sockets"]["observations"]
            if source["uid"] == ids.console_uid
        )
    runtime.wait(lambda: all(path.is_socket() for path in control_endpoints), "Control")

    def start_skill_services():
        if prepared.skill_path is None:
            return
        with runtime.starting_service("skill"):
            if prepared.host is not None:
                host_command, host_path, host_directory = prepared.host
                motion_socket = Path(prepared.control["hardware"]["motion"]["socket_path"])
                runtime.wait(
                    lambda: motion_socket.is_socket() and stat.S_IMODE(motion_socket.lstat().st_mode) == 0o600,
                    "the private Control motion evidence socket",
                )
                set_s2_acl(["-m", f"u:{ids.skill_uid}:-w-"], [motion_socket], **ids.control)
                with runtime.starting_service("s2-host"):
                    start_s2_host(runtime, notification_sockets, host_command, host_path, host_directory, ids.s2)
            skill_notify = socket_root / "skill.ready"
            notify = notification_sockets.enter_context(NotifySocket(skill_notify, group=group))
            skill_process = runtime.start(
                "skill",
                [executables["skill"], "serve", "--config", prepared.skill_path],
                env=os.environ
                | {
                    "NOTIFY_SOCKET": str(skill_notify),
                    "RUNTIME_DIRECTORY": str(socket_root / "skill"),
                    "STATE_DIRECTORY": str(state / "skill"),
                },
                identity=ids.skill,
            )
            runtime.wait(lambda: select.select([notify], [], [], 0)[0], "Skill Runtime", process=skill_process)
            service_ready(notify, skill_process, ids.skill_uid)

    if voice_plan is not None:
        with runtime.starting_service("realtime-relay"):
            relay_process = runtime.start(
                "realtime-relay",
                [voice_plan.relay, "serve", "--config", voice_plan.relay_path],
                env={"CREDENTIALS_DIRECTORY": str(voice_plan.credentials)},
                identity=ids.relay,
            )
            runtime.wait(voice_plan.relay_socket.is_socket, "Realtime relay", process=relay_process)
            console_argv.extend(voice_plan.voice_argv)
    if not independent_operator:
        start_skill_services()
    console = runtime.start("console", console_argv, pipe=True, identity=ids.console)
    try:
        runtime.wait(lambda: select.select([console.stdout], [], [], 0)[0], "Console")
        reported_origin = console.stdout.readline().decode().strip()
    finally:
        console.stdout.close()
    if reported_origin != console_origin:
        raise RuntimeError("Console did not report its configured loopback origin")
    if camera_plan is not None:
        camera_binary, camera_path, camera_socket, _ = camera_plan
        with runtime.starting_service("camera"):
            camera_notify_path = socket_root / "camera.ready"
            camera_group = ids.camera["group"] if ids.camera is not None else None
            camera_notify = notification_sockets.enter_context(
                NotifySocket(camera_notify_path, group=camera_group)
            )
            camera_uid = ids.user_uid if ids.camera is None else ids.camera["user"]
            camera_process = runtime.start(
                "camera",
                [camera_binary, "serve", "--config", camera_path],
                env=env | {"NOTIFY_SOCKET": str(camera_notify_path)},
                identity=ids.camera,
            )
            runtime.wait(
                lambda: select.select([camera_notify], [], [], 0)[0],
                "Simulation camera",
                process=camera_process,
            )
            service_ready(camera_notify, camera_process, camera_uid, "Simulation camera")
            if not camera_socket.is_socket():
                raise RuntimeError("Simulation camera did not open its configured stream")
    if browser is not None:
        browser_argv = [arg.replace("{profile}", str(run / "browser")) for arg in browser]
        browser_env = None
        if ids.browser:
            browser_env = os.environ | {
                name: str(run / "browser")
                for name in ("XDG_CONFIG_HOME", "XDG_CACHE_HOME", "XDG_DATA_HOME")
            }
        runtime.start("browser", [*browser_argv, console_origin], env=browser_env, identity=ids.browser)
    print(f"Open Web Console at {console_origin}", flush=True)
    print("Onboard simulation ready", flush=True)
    if independent_operator:
        start_skill_services()
    while not runtime.stopping:
        sleep(0.05)
        runtime.check()


def prepare_motion_request(profile: dict, *, capture_readbacks: Path | None = None) -> dict:
    if profile["schema_version"] != 1 or "skill" not in profile:
        raise ValueError("A motion qualification request requires a version 1 Skill Profile")
    identities = simulation_identities(profile, None, launch_browser=False)
    control_uid = identities.get("control", {}).get("user", os.getuid())
    skill_uid = identities.get("skill", {}).get("user", control_uid)
    console_uid = identities.get("console", {}).get("user")
    placement = cpu_placement(profile, os.sched_getaffinity(0))
    observer_cpus = sorted(placement[2]) if placement is not None else None
    with TemporaryDirectory(prefix="ob-request-") as directory:
        run = Path(directory)
        with control_environment(profile, run) as (env, _):
            control, skill, actions, _, payload_digests = prepare_device_projection(
                LaunchContext(
                    profile=profile,
                    run=run,
                    state=run / "state",
                    control_uid=control_uid,
                    console_uid=console_uid,
                    observer_cpus=observer_cpus,
                    enable_skill=True,
                    skill_uid=skill_uid,
                )
            )
            _, motions = collect_motion_selections(
                profile,
                control,
                skill,
                actions,
                run,
                milliseconds(profile["startup_timeout_ms"]),
                env,
                payload_digests=payload_digests,
                capture_readbacks=capture_readbacks,
            )
            entries = {entry["id"]: entry for entry in skill["library"]["entries"]}
            for action, item in zip(actions, motions, strict=True):
                entry = entries[action["entry_id"]]
                artifact = Path(entry["artifact"]).read_bytes()
                item.update(entry_id=entry["id"], wasm_sha256=sha256_bytes(artifact))
    return {"schema_version": 1, "motions": motions, "task_methods": skill["task_methods"]}


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    default_profile = CHECKOUT / "profile.json" if (CHECKOUT / "profile.json").is_file() else Path("profile.json")
    parser.add_argument(
        "--profile",
        type=Path,
        default=None,
        help="Simulation profile JSON (defaults to profile.json in the runtime directory)",
    )
    parser.add_argument(
        "--pose",
        metavar="NAME",
        help="Bundled start pose name under payload/start-profiles/<NAME>/profile.json",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=None,
        help="Override the loopback Console HTTP port (1-65535)",
    )
    parser.add_argument(
        "--no-cpu-isolation",
        action="store_true",
        help="Disable automatic and profile-configured CPU affinity pinning for this launch",
    )
    parser.add_argument(
        "--capture-readbacks",
        type=Path,
        metavar="DIR",
        default=None,
        help="Save raw check-world and check-policy readbacks during --prepare-motion-request",
    )
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument(
        "--list-poses",
        action="store_true",
        help="List available bundled start poses and exit",
    )
    operation.add_argument(
        "--prepare-motion-request",
        action="store_true",
        help="Print the signing request inputs without starting services",
    )
    operation.add_argument(
        "--voice-config",
        type=Path,
        metavar="FILE",
        help="Enable the bundled voice relay using local Realtime settings",
    )
    parser.add_argument(
        "--single-joint-only",
        action="store_true",
        help="Explicitly start in single-joint-only mode without Skill Runtime",
    )
    integrity = parser.add_mutually_exclusive_group()
    integrity.add_argument(
        "--models-dir",
        type=Path,
        metavar="DIR",
        default=None,
        help="Override one or more ONNX policy models and manifests directly for dev/acceptance testing",
    )
    integrity.add_argument(
        "--sealed",
        action="store_true",
        help="Enforce strict release-seal verification (top-level SHA256SUMS + motion evidence qualification)",
    )
    args = parser.parse_args(argv)
    if args.capture_readbacks is not None and not args.prepare_motion_request:
        raise ValueError("--capture-readbacks can only be used with --prepare-motion-request")
    if args.port is not None:
        if args.list_poses or args.prepare_motion_request:
            raise ValueError("--port cannot be combined with --list-poses or --prepare-motion-request")
        if not 1 <= args.port <= 65535:
            raise ValueError("Console port must be between 1 and 65535")
    if args.no_cpu_isolation and (args.list_poses or args.prepare_motion_request):
        raise ValueError("--no-cpu-isolation cannot be combined with --list-poses or --prepare-motion-request")
    if args.single_joint_only and (args.list_poses or args.prepare_motion_request):
        raise ValueError("--single-joint-only cannot be combined with --list-poses or --prepare-motion-request")
    if args.models_dir is not None and (args.list_poses or args.prepare_motion_request or args.single_joint_only):
        raise ValueError("--models-dir cannot be combined with --list-poses, --prepare-motion-request, or --single-joint-only")
    if args.sealed and (args.list_poses or args.prepare_motion_request):
        raise ValueError("--sealed cannot be combined with --list-poses or --prepare-motion-request")
    base_profile = default_profile if args.profile is None else args.profile
    if args.list_poses:
        if args.pose is not None:
            raise ValueError("--list-poses cannot be combined with --pose")
        for pose in available_poses(base_profile.parent):
            print(pose)
        return
    if args.pose is not None:
        if args.profile is not None and args.profile.parts[-4:-2] == ("payload", "start-profiles"):
            raise ValueError("Pass either --pose NAME or an explicit start-profile path in --profile")
        profile_path = resolve_pose_profile(base_profile, args.pose)
    else:
        profile_path = base_profile
    if args.prepare_motion_request:
        request = prepare_motion_request(
            load_profile(profile_path, prepare_request=True),
            capture_readbacks=args.capture_readbacks,
        )
        print(json.dumps(request, sort_keys=True, allow_nan=False))
    else:
        checksums = None
        if args.sealed:
            if PACKAGED and args.profile is None:
                release_root = CHECKOUT
            else:
                _, release_root, _ = profile_bundle_location(profile_path)
            checksums = read_strict_checksums(release_root / "SHA256SUMS")
        profile = load_profile(
            profile_path,
            packaged_sums=checksums,
            require_checksum=args.sealed,
            single_joint_only=args.single_joint_only,
        )
        has_skill = profile.get("skill") is not None
        if args.single_joint_only and has_skill:
            raise ValueError("--single-joint-only profile unexpectedly retained Skill configuration")
        if not args.single_joint_only and not has_skill:
            raise ValueError(
                "Full-skill launch requires a Skill configuration; pass --single-joint-only for single-motor control"
            )
        if not has_skill:
            mode_label = "single-joint-only (explicit)"
        elif args.sealed:
            mode_label = "full-skill (sealed)"
        elif args.models_dir is not None:
            mode_label = f"full-skill (dev/unsealed, models_dir={args.models_dir})"
        else:
            mode_label = "full-skill (dev/unsealed)"
        print(f"Launch mode: {mode_label}", flush=True)
        if args.port is not None:
            profile["console"]["port"] = args.port
        if args.no_cpu_isolation:
            profile["cpu_affinity"] = None
        launch(
            profile,
            voice_config=args.voice_config,
            sealed=args.sealed,
            checksums=checksums,
            models_dir=args.models_dir,
        )


if __name__ == "__main__":
    try:
        main()
    except (KeyError, OSError, ValueError, RuntimeError) as error:
        sys.exit(f"Onboard simulation: {error}")
