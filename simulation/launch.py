# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Launch Onboard in MuJoCo and open its Web Console."""

import argparse
from contextlib import ExitStack, contextmanager
from copy import deepcopy
from dataclasses import dataclass, field
import fcntl
import os
from pathlib import Path
import select
import signal
import stat
import sys
from tempfile import TemporaryDirectory
from time import sleep
from types import MappingProxyType
from typing import Any, Mapping


CHECKOUT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(CHECKOUT))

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
    console_media_config,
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
    project_gimbal,
    project_motion_actions,
    project_observations,
    project_operator_joint,
    project_s2_host,
)
from simulation.qualification import (
    check_configuration,
    qualify_camera_provider,
    qualify_managed_configuration,
    qualify_motion_contracts,
    qualify_motion_evidence,
    qualify_realtime,
    qualify_s2_host,
    sanitized_env,
    verified_motion_actions,
)
from simulation.supervisor import Runtime, service_ready, start_s2_host


PACKAGED = Path(__file__).suffix == ".pyc"
if PACKAGED:
    sys.path.insert(0, str(CHECKOUT / PYTHON_DIRECTORY))


@dataclass(frozen=True, slots=True)
class DeviceProjection:
    control: dict[str, Any]
    skill: dict[str, Any] | None
    actions: list[dict[str, Any]]
    control_scopes: list[dict[str, Any]]
    observations: dict[str, Any]
    gimbal: dict[str, Any] | None
    gimbal_path: Path | None
    payload_digests: dict[str, str]


@dataclass(frozen=True, slots=True)
class PreparedLaunch:
    control: dict
    control_scopes: list[dict[str, Any]]
    actions: list
    control_path: Path
    skill_path: Path | None
    skill: dict | None
    host: tuple | None
    skill_report: dict
    observations: dict[str, Any] = field(default_factory=dict)
    gimbal: dict | None = None
    gimbal_path: Path | None = None


def _freeze_plan(value: Any) -> Any:
    if isinstance(value, Mapping):
        return MappingProxyType({k: _freeze_plan(v) for k, v in value.items()})
    if isinstance(value, list):
        return tuple(_freeze_plan(v) for v in value)
    if isinstance(value, tuple):
        return tuple(_freeze_plan(v) for v in value)
    if hasattr(value, "__dataclass_fields__") and not isinstance(value, type):
        frozen_fields = {
            name: _freeze_plan(getattr(value, name)) for name in value.__dataclass_fields__
        }
        return type(value)(**frozen_fields)
    return value


def _thaw_plan(value: Any) -> Any:
    if isinstance(value, Mapping):
        return {k: _thaw_plan(v) for k, v in value.items()}
    if isinstance(value, tuple):
        return [_thaw_plan(v) for v in value]
    if isinstance(value, list):
        return [_thaw_plan(v) for v in value]
    return value


@dataclass(frozen=True, slots=True)
class VoicePlan:
    relay: Path
    relay_path: Path
    relay_socket: Path
    credentials: Path
    realtime_config: Mapping[str, Any]
    assistant_descriptions: Path | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "realtime_config", _freeze_plan(self.realtime_config))


@dataclass(frozen=True, slots=True)
class LaunchPlan:
    """Deeply immutable execution plan passed to _start_and_supervise."""

    profile: Mapping[str, Any]
    prepared: PreparedLaunch
    ids: LaunchIdentities
    run: Path
    state: Path
    socket_root: Path
    env: Mapping[str, str]
    group: int | None
    control_argv: tuple[Any, ...]
    console_config: Mapping[str, Any]
    console_origin: str
    voice_plan: VoicePlan | None
    camera_plan: tuple | None
    browser: tuple[str, ...] | None
    independent_operator: bool

    def __post_init__(self) -> None:
        object.__setattr__(self, "profile", _freeze_plan(self.profile))
        object.__setattr__(self, "prepared", _freeze_plan(self.prepared))
        object.__setattr__(self, "ids", _freeze_plan(self.ids))
        object.__setattr__(self, "env", _freeze_plan(self.env))
        object.__setattr__(self, "control_argv", _freeze_plan(self.control_argv))
        object.__setattr__(self, "console_config", _freeze_plan(self.console_config))
        object.__setattr__(self, "camera_plan", _freeze_plan(self.camera_plan))
        object.__setattr__(self, "browser", _freeze_plan(self.browser))


def _share_tree(root: Path, group: int) -> None:
    if not root.is_dir():
        return
    for directory, _, files in os.walk(root):
        share(directory, group, 0o750)
        for name in files:
            share(Path(directory) / name, group, 0o440)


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
    camera_uid: int | None = None
    s2_identity: dict[str, Any] | None = None
    socket_root: Path | None = None
    allow_shared_role_uid: bool = False
    remap_console_principal: dict[str, Any] | None = None
    control_identity: dict[str, Any] | None = None
    skill_identity: dict[str, Any] | None = None
    sealed: bool = False
    checksums: dict[str, str] | None = None
    models_dir: Path | None = None


def prepare_device_projection(context: LaunchContext) -> DeviceProjection:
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
    if context.camera_uid is not None and context.camera_uid != reader:
        project_kwargs["extra_pose_readers"] = [context.camera_uid]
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
    control_scopes: list[dict[str, Any]] = []
    observations: dict[str, Any] = {}
    operator = profile.get("operator_joint")
    if operator is not None:
        control_scopes.append(
            project_operator_joint(
                operator,
                control,
                context.console_uid,
                allow_shared_role_uid=context.allow_shared_role_uid,
            )
        )
    observations["body"] = project_observations(
        control,
        reader,
        operator["observation"] if operator is not None else None,
    )
    gimbal = None
    gimbal_path = None
    if "head_axes" in control["hardware"]:
        gimbal, gimbal_path, gimbal_scope, gimbal_obs = project_gimbal(
            control,
            run,
            context.state,
            reader,
            socket_root=context.socket_root,
        )
        if context.control_identity is not None:
            share(gimbal_path, context.control_identity["group"], 0o440)
        control_scopes.append(gimbal_scope)
        observations["gimbal"] = gimbal_obs
    return DeviceProjection(
        control=control,
        skill=skill,
        actions=actions,
        control_scopes=control_scopes,
        observations=observations,
        gimbal=gimbal,
        gimbal_path=gimbal_path,
        payload_digests=payload_digests,
    )


def prepare_launch(
    context: LaunchContext,
    *,
    timeout: float,
    env: dict[str, str],
) -> PreparedLaunch:
    profile = context.profile
    run = context.run
    projected = prepare_device_projection(context)
    control, skill, actions, payload_digests = (
        projected.control,
        projected.skill,
        projected.actions,
        projected.payload_digests,
    )
    if skill is None:
        control_path = write_json(run / "control.json", control)
        skill_path, host, report = None, None, {}
    else:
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
            _share_tree(run / "payload", group)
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
    return PreparedLaunch(
        control,
        projected.control_scopes,
        actions,
        control_path,
        skill_path,
        skill,
        host,
        report,
        observations=projected.observations,
        gimbal=projected.gimbal,
        gimbal_path=projected.gimbal_path,
    )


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
    console_config: dict[str, Any],
    configs: list[Path],
    check_console,
) -> VoicePlan | None:
    if realtime is None:
        return None
    executables = profile["executables"]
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
        realtime_config: dict[str, Any] = {
            "relay_socket": str(relay_socket),
            "relay_uid": relay_uid,
        }
        candidate = deepcopy(console_config)
        candidate["realtime"] = realtime_config
        console = check_console(candidate)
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

    assistant_descriptions_path = None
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
            if ids.console is not None:
                share(descriptions_path, ids.console["group"], 0o440)
            turn_state = state / "realtime"
            service_directory(turn_state, ids.console, 0o700, exist_ok=True)
            history = {
                "directory": str(turn_state),
                "capacity": capacity,
                "retention_ms": retention,
            }
            candidate_with_tools = deepcopy(console_config)
            candidate_with_tools["realtime"] = realtime_config | {"history": history}
            candidate_with_tools.setdefault("task", {})["assistant_descriptions"] = str(descriptions_path)
            check_console(candidate_with_tools)
        except (KeyError, OSError, TypeError, RuntimeError, ValueError) as error:
            print(f"Voice skill commands unavailable: {error}", file=sys.stderr, flush=True)
        else:
            configs.append(descriptions_path)
            realtime_config = realtime_config | {"history": history}
            assistant_descriptions_path = descriptions_path
    return VoicePlan(
        relay,
        relay_path,
        relay_socket,
        credentials,
        realtime_config,
        assistant_descriptions_path,
    )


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
    media_config = console_media_config(profile["console"].get("media"))
    startup_timeout = milliseconds(profile["startup_timeout_ms"])
    shutdown_timeout = milliseconds(profile["shutdown_timeout_ms"])
    camera = camera_provider_settings(profile)
    if camera is not None and "camera" in media_config:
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
            _share_tree(control_runtime, group)
        service_directory(state / "control", ids.control, 0o700, exist_ok=True)
        service_directory(socket_root / "control", ids.control, 0o750 if ids.identities else 0o700)
        if head_asset(profile) is not None:
            service_directory(state / "gimbal", ids.control, 0o700, exist_ok=True)
            service_directory(socket_root / "gimbal", ids.control, 0o750 if ids.identities else 0o700)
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
        if group is not None and not enable_skill:
            _share_tree(run / "payload", group)

        motion_path = write_json(run / "motion-actions.json", prepared.actions) if prepared.actions else None
        model_path = run / "robot-preview.json"
        pose_socket = socket_root / "control" / "snapshots.sock"
        camera_plan = None
        if camera is not None:
            camera_plan = qualify_camera_provider(
                profile,
                prepared.control,
                run,
                pose_socket,
                ids.console_uid,
                ids.camera,
                startup_timeout,
                env,
                socket_root=socket_root,
                check_config_fn=check_configuration,
            )
            media_config["camera"] = camera_plan[3]

        console_config = _build_console_config(
            profile, prepared, console_address, model_path, pose_socket, media_config, motion_path
        )
        configs = [prepared.control_path]
        if prepared.gimbal_path is not None:
            configs.append(prepared.gimbal_path)
        if prepared.skill_path is not None:
            configs.append(prepared.skill_path)
        if motion_path is not None:
            configs.append(motion_path)

        def check_console(candidate: dict[str, Any]) -> dict[str, Any]:
            console_path = write_json(run / "console.json", candidate)
            if group is not None:
                for config in (*configs, model_path, console_path):
                    if config.exists():
                        share(config, group, 0o440)
            return qualify_managed_configuration(
                run,
                startup_timeout,
                [executables["console"]],
                console_path,
                "Console",
                **(ids.console or {}),
            )

        check_console(console_config)
        voice_plan = _configure_voice_plan(
            profile,
            prepared,
            ids,
            realtime,
            run,
            state,
            socket_root,
            startup_timeout,
            console_config,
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
            LaunchPlan(
                profile=profile,
                prepared=prepared,
                ids=ids,
                run=run,
                state=state,
                socket_root=socket_root,
                env=env,
                group=group,
                control_argv=control_argv,
                console_config=console_config,
                console_origin=console_origin,
                voice_plan=voice_plan,
                camera_plan=camera_plan,
                browser=browser,
                independent_operator=independent_operator,
            ),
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
    camera_uid = (
        (ids.user_uid if ids.camera is None else ids.camera["user"])
        if camera_provider_settings(profile) is not None
        else None
    )
    context = LaunchContext(
        profile=profile,
        run=run,
        state=state,
        control_uid=ids.control_uid,
        console_uid=ids.console_uid,
        observer_cpus=observer_cpus,
        enable_skill=enable_skill,
        skill_uid=ids.skill_uid,
        camera_uid=camera_uid,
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


def _build_console_config(
    profile: dict,
    prepared: PreparedLaunch,
    console_address: str,
    model_path: Path,
    pose_socket: Path,
    media_config: dict[str, Any],
    motion_path: Path | None,
) -> dict[str, Any]:
    manual_actions = any(
        action["command"]["kind"] in ("manual_walk", "manual_transition") for action in prepared.actions
    )
    idle_ms = profile["console"].get("control_idle_ms")
    if manual_actions or prepared.control_scopes:
        if idle_ms is None:
            raise ValueError("Console motion requires console.control_idle_ms")
        milliseconds(idle_ms)
    elif idle_ms is not None:
        raise ValueError("Console control idle timeout requires a motion session or joint control")

    config: dict[str, Any] = {
        "version": 1,
        "listen": console_address,
        "io_timeout_ms": profile["console"]["io_timeout_ms"],
        "http_workers": profile["console"]["workers"],
        "target_kind": "simulation",
        "media": deepcopy(media_config)
        | {
            "robot_preview": str(model_path),
            "robot_pose_socket": str(pose_socket),
        },
    }
    control_section: dict[str, Any] = {}
    if idle_ms is not None:
        control_section["idle_timeout_ms"] = idle_ms
    if prepared.control_scopes:
        control_section["scopes"] = deepcopy(prepared.control_scopes)
    if control_section:
        config["control"] = control_section
    if prepared.observations:
        config["observations"] = deepcopy(prepared.observations)
    task_section: dict[str, Any] = {}
    if prepared.skill is not None:
        task_section["socket"] = prepared.skill["socket_path"]
    if motion_path is not None:
        task_section["motion_actions"] = str(motion_path)
    if task_section:
        config["task"] = task_section
    return config


def _start_and_supervise(
    runtime: Runtime,
    notification_sockets: ExitStack,
    plan: LaunchPlan,
) -> None:
    prepared = plan.prepared
    ids = plan.ids
    executables = plan.profile["executables"]
    control_dirs = ("control", "gimbal") if prepared.gimbal is not None else ("control",)
    runtime.start_notified(
        notification_sockets,
        "control",
        list(plan.control_argv),
        plan.socket_root / "control.ready",
        uid=ids.control_uid,
        label="Control",
        env=dict(plan.env)
        | {
            "RUNTIME_DIRECTORY": os.pathsep.join(str(plan.socket_root / name) for name in control_dirs),
            "STATE_DIRECTORY": os.pathsep.join(str(plan.state / name) for name in control_dirs),
        },
        group=plan.group,
        identity=ids.control,
        ready_fn=service_ready,
    )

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
            runtime.start_notified(
                notification_sockets,
                "skill",
                [executables["skill"], "serve", "--config", prepared.skill_path],
                plan.socket_root / "skill.ready",
                uid=ids.skill_uid,
                label="Skill Runtime",
                env=os.environ
                | {
                    "RUNTIME_DIRECTORY": str(plan.socket_root / "skill"),
                    "STATE_DIRECTORY": str(plan.state / "skill"),
                },
                group=plan.group,
                identity=ids.skill,
                ready_fn=service_ready,
            )

    if plan.camera_plan is not None:
        camera_binary, camera_path, camera_socket, _ = plan.camera_plan
        with runtime.starting_service("camera"):
            camera_group = ids.camera["group"] if ids.camera is not None else None
            camera_uid = ids.user_uid if ids.camera is None else ids.camera["user"]
            runtime.start_notified(
                notification_sockets,
                "camera",
                [camera_binary, "serve", "--config", camera_path],
                plan.socket_root / "camera.ready",
                uid=camera_uid,
                label="Simulation camera",
                env=dict(plan.env),
                group=camera_group,
                identity=ids.camera,
                ready_fn=service_ready,
            )
            if not camera_socket.is_socket():
                raise RuntimeError("Simulation camera did not open its configured stream")

    active_console_config = _thaw_plan(plan.console_config)
    if plan.voice_plan is not None:
        with runtime.starting_service("realtime-relay"):
            relay_process = runtime.start(
                "realtime-relay",
                [plan.voice_plan.relay, "serve", "--config", plan.voice_plan.relay_path],
                env={"CREDENTIALS_DIRECTORY": str(plan.voice_plan.credentials)},
                identity=ids.relay,
            )
            runtime.wait(plan.voice_plan.relay_socket.is_socket, "Realtime relay", process=relay_process)
            active_console_config["realtime"] = _thaw_plan(plan.voice_plan.realtime_config)
            if plan.voice_plan.assistant_descriptions is not None:
                active_console_config.setdefault("task", {})["assistant_descriptions"] = str(
                    plan.voice_plan.assistant_descriptions
                )
    console_config_path = write_json(plan.run / "console.json", active_console_config)
    if plan.group is not None:
        share(console_config_path, plan.group, 0o440)
    if not plan.independent_operator:
        start_skill_services()
    console = runtime.start(
        "console",
        [executables["console"], "serve", "--config", console_config_path],
        pipe=True,
        identity=ids.console,
    )
    try:
        runtime.wait(lambda: select.select([console.stdout], [], [], 0)[0], "Console")
        reported_origin = console.stdout.readline().decode().strip()
    finally:
        console.stdout.close()
    if reported_origin != plan.console_origin:
        raise RuntimeError("Console did not report its configured loopback origin")
    if plan.browser is not None:
        browser_argv = [arg.replace("{profile}", str(plan.run / "browser")) for arg in plan.browser]
        browser_env = None
        if ids.browser:
            browser_env = os.environ | {
                name: str(plan.run / "browser")
                for name in ("XDG_CONFIG_HOME", "XDG_CACHE_HOME", "XDG_DATA_HOME")
            }
        runtime.start("browser", [*browser_argv, plan.console_origin], env=browser_env, identity=ids.browser)
    print(f"Open Web Console at {plan.console_origin}", flush=True)
    print("Onboard simulation ready", flush=True)
    if plan.independent_operator:
        start_skill_services()
    while not runtime.stopping:
        sleep(0.05)
        runtime.check()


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
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument(
        "--list-poses",
        action="store_true",
        help="List available bundled start poses and exit",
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
    if args.port is not None:
        if args.list_poses:
            raise ValueError("--port cannot be combined with --list-poses")
        if not 1 <= args.port <= 65535:
            raise ValueError("Console port must be between 1 and 65535")
    if args.no_cpu_isolation and args.list_poses:
        raise ValueError("--no-cpu-isolation cannot be combined with --list-poses")
    if args.single_joint_only and args.list_poses:
        raise ValueError("--single-joint-only cannot be combined with --list-poses")
    if args.models_dir is not None and (args.list_poses or args.single_joint_only):
        raise ValueError("--models-dir cannot be combined with --list-poses or --single-joint-only")
    if args.sealed and args.list_poses:
        raise ValueError("--sealed cannot be combined with --list-poses")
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
