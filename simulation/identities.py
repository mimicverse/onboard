# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Service UID/GID isolation, CPU affinity, ACLs, and socket directory management."""

from dataclasses import dataclass
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

from simulation.profiles import camera_provider_settings


UNIX_SOCKET_PATH_LIMIT = 107
MAX_SOCKET_RELATIVE_BYTES = len(b"/control/console-observation.sock")


@dataclass(frozen=True, slots=True)
class LaunchIdentities:
    identities: dict[str, dict]
    single_user: bool
    user_uid: int
    control: dict | None
    skill: dict | None
    s2: dict | None
    browser: dict | None
    console: dict | None
    relay: dict | None
    camera: dict | None
    control_uid: int
    skill_uid: int
    console_uid: int | None
    remap_console_principal: tuple[int, int] | None


def select_socket_root(run: Path, resources) -> Path:
    if (
        len(os.fsencode(run)) + MAX_SOCKET_RELATIVE_BYTES <= UNIX_SOCKET_PATH_LIMIT
        and not any(character in str(run) for character in ",:\n\r")
    ):
        return run
    return Path(resources.enter_context(TemporaryDirectory(dir="/tmp", prefix="ob-"))).resolve(strict=True)


def _find_taskset() -> str | None:
    search_parts: list[str] = []
    for chunk in (os.environ.get("PATH", ""), os.defpath, "/usr/local/bin"):
        for entry in chunk.split(os.pathsep):
            if entry and entry not in search_parts:
                search_parts.append(entry)
    return shutil.which("taskset", path=os.pathsep.join(search_parts))


def _parse_cpu_list(text: str) -> set[int]:
    cpus: set[int] = set()
    for part in text.strip().split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo_s, hi_s = part.split("-", 1)
            cpus.update(range(int(lo_s), int(hi_s) + 1))
        else:
            cpus.add(int(part))
    return cpus


def _read_sysfs_int(path: Path) -> int:
    try:
        return int(path.read_text(encoding="utf-8").strip())
    except (OSError, ValueError):
        return 0


def _read_cpu_topology(allowed: set[int]) -> tuple[list[set[int]], dict[int, tuple[int, int]]]:
    """Return physical-core sibling groups intersecting `allowed` and per-CPU `(capacity, max_freq)`."""
    sys_cpu = Path("/sys/devices/system/cpu")
    perf: dict[int, tuple[int, int]] = {}
    seen: set[int] = set()
    groups: list[set[int]] = []
    for cpu in sorted(allowed):
        cpu_dir = sys_cpu / f"cpu{cpu}"
        perf[cpu] = (
            _read_sysfs_int(cpu_dir / "cpu_capacity"),
            _read_sysfs_int(cpu_dir / "cpufreq" / "cpuinfo_max_freq"),
        )
        if cpu in seen:
            continue
        siblings_path = cpu_dir / "topology" / "thread_siblings_list"
        try:
            siblings = _parse_cpu_list(siblings_path.read_text(encoding="utf-8")) & allowed
        except (OSError, ValueError):
            siblings = {cpu}
        if not siblings:
            siblings = {cpu}
        seen.update(siblings)
        groups.append(siblings)
    return groups, perf


def _select_default_cpu_sets(allowed: set[int]) -> tuple[set[int], set[int]] | None:
    """Choose disjoint physical-core CPU sets favoring highest-capacity/frequency P-cores for control."""
    if len(allowed) < 2:
        return None
    groups, perf = _read_cpu_topology(allowed)
    if len(groups) < 2:
        return None
    # Rank physical core groups by highest (cpu_capacity, cpuinfo_max_freq), breaking ties deterministically.
    ranked = sorted(
        groups,
        key=lambda group: (
            max(perf[cpu][0] for cpu in group),
            max(perf[cpu][1] for cpu in group),
            -min(group),
        ),
        reverse=True,
    )
    control: set[int] = set(ranked[0])
    target_control = 2 if len(allowed) >= 4 else 1
    if len(control) < target_control and len(ranked) >= 3:
        control.update(ranked[1])
    services = allowed - control
    if not control or not services:
        return None
    return control, services


def _probe_default_affinity(
    taskset: str,
    control: set[int],
    services: set[int],
) -> bool:
    try:
        saved = os.sched_getaffinity(0)
    except OSError:
        return False
    try:
        os.sched_setaffinity(0, services)
    except OSError:
        return False
    finally:
        try:
            os.sched_setaffinity(0, saved)
        except OSError:
            pass
    try:
        probe = subprocess.run(
            [taskset, "--cpu-list", ",".join(map(str, sorted(control))), sys.executable, "-I", "-B", "-c", ""],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
            timeout=5,
        )
    except (OSError, subprocess.SubprocessError):
        return False
    return probe.returncode == 0


def cpu_placement(
    profile: dict,
    allowed: set[int],
    *,
    allow_default: bool = False,
) -> tuple[str, set[int], set[int]] | None:
    if "cpu_affinity" not in profile:
        if not allow_default or len(allowed) < 2:
            return None
        taskset = _find_taskset()
        if taskset is None:
            return None
        resolved = str(Path(taskset).resolve(strict=True))
        selected = _select_default_cpu_sets(allowed)
        if selected is None:
            return None
        control, services = selected
        if not _probe_default_affinity(resolved, control, services):
            print("Default CPU affinity placement unavailable; continuing without CPU pinning.", file=sys.stderr)
            return None
        return resolved, control, services
    placement = profile["cpu_affinity"]
    if placement is None:
        return None
    if not isinstance(placement, dict) or set(placement) != {"control", "services"}:
        raise ValueError("CPU affinity requires control and services CPU lists")

    def mask(name):
        cpus = placement[name]
        if not isinstance(cpus, list) or not cpus or any(type(cpu) is not int for cpu in cpus):
            raise ValueError(f"CPU affinity {name} must be a nonempty integer list")
        selected = set(cpus)
        if len(selected) != len(cpus) or not selected <= allowed:
            raise ValueError(f"CPU affinity {name} must contain distinct CPUs allowed to the launcher")
        return selected

    control, services = mask("control"), mask("services")
    if control & services:
        raise ValueError("Control and services CPU affinity must be disjoint")
    taskset = _find_taskset()
    if taskset is None:
        raise ValueError("CPU affinity requires the Linux taskset utility")
    return str(Path(taskset).resolve(strict=True)), control, services


def simulation_identities(profile: dict, realtime: dict | None, *, launch_browser: bool) -> dict[str, dict]:
    settings = profile.get("services")
    camera = camera_provider_settings(profile)
    s2 = profile.get("s2_host") is not None
    if settings is None and realtime is None and camera is None and "operator_joint" not in profile and not s2:
        return {}
    required = {"control_uid", "console_uid", "service_gid"}
    if s2:
        required.update(("s2_uid", "skill_uid", "s2_bridge_gid"))
    if launch_browser:
        required.add("browser_uid")
    if not isinstance(settings, dict) or not required <= settings.keys() <= required | {"browser_uid"}:
        raise ValueError("The simulation requires configured service identities")
    uids = {
        "control": settings["control_uid"],
        "console": settings["console_uid"],
    }
    if s2:
        uids.update(s2=settings["s2_uid"], skill=settings["skill_uid"])
    if realtime is not None:
        uids["relay"] = realtime["relay_uid"]
    if camera is not None:
        uids["camera"] = camera["uid"]
    if launch_browser or (s2 and "browser_uid" in settings):
        uids["browser"] = settings["browser_uid"]
    group = settings["service_gid"]
    if (
        any(type(value) is not int or not 0 < value < 2**32 - 1 for value in (*uids.values(), group))
        or len(set(uids.values())) != len(uids)
    ):
        raise ValueError("The simulation requires distinct non-root service UIDs")
    identities = {
        name: {"user": uid, "group": group, "extra_groups": [], "umask": 0o007}
        for name, uid in uids.items()
    }
    if s2:
        bridge_group = settings["s2_bridge_gid"]
        if type(bridge_group) is not int or not 0 < bridge_group < 2**32 - 1 or bridge_group == group:
            raise ValueError("S2 requires a dedicated bridge group")
        identities["s2"]["group"] = bridge_group
        identities["skill"]["extra_groups"] = [bridge_group]
    return identities


def service_directory(path: Path, identity: dict | None, mode: int, *, exist_ok: bool = False) -> None:
    try:
        path.mkdir(mode=mode)
    except FileExistsError:
        if not exist_ok or path.is_symlink() or not path.is_dir():
            raise
        if identity and path.stat().st_uid != identity["user"]:
            raise ValueError(f"Persistent service directory has an unexpected owner: {path}") from None
    else:
        if identity:
            os.chown(path, identity["user"], identity["group"])
        path.chmod(mode)


def share(path: Path | str, group: int, mode: int) -> None:
    os.chown(path, -1, group)
    os.chmod(path, mode)


def set_s2_acl(options: list[str], paths, **identity) -> None:
    acl = shutil.which("setfacl", path=os.defpath)
    if acl is None:
        raise ValueError("S2 requires POSIX ACL support and setfacl")
    result = subprocess.run(
        [acl, *options, "--", *sorted(paths)],
        capture_output=True,
        env={"PATH": os.defpath},
        **identity,
    )
    if result.returncode:
        raise ValueError(
            f"Cannot set the S2 service permissions: {result.stderr.decode(errors='replace').strip()}"
        )
