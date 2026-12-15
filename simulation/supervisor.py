# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Process supervision, authenticated sd_notify sockets, and graceful service drain."""

from contextlib import contextmanager, suppress
import os
from pathlib import Path
import select
import signal
import socket
import stat
import struct
import subprocess
import sys
from time import monotonic, sleep

from simulation.identities import share


CREDENTIALS_STRUCT = struct.Struct("3i")


class NotifySocket:
    """Authenticated AF_UNIX/SOCK_DGRAM readiness channel with SO_PASSCRED."""

    def __init__(self, endpoint: Path, *, group: int | None = None, owner_uid: int | None = None, mode: int | None = None):
        self.endpoint = endpoint
        self.group = group
        self.owner_uid = owner_uid
        self.mode = mode
        self._socket: socket.socket | None = None

    def __enter__(self) -> socket.socket:
        channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            channel.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 1)
            channel.bind(str(self.endpoint))
            if self.group is not None:
                share(self.endpoint, self.group, self.mode if self.mode is not None else 0o660)
            elif self.owner_uid is not None:
                os.chown(self.endpoint, self.owner_uid, -1)
                if self.mode is not None:
                    self.endpoint.chmod(self.mode)
            elif self.mode is not None:
                self.endpoint.chmod(self.mode)
        except BaseException:
            channel.close()
            raise
        self._socket = channel
        return channel

    def __exit__(self, *_exc) -> None:
        if self._socket is not None:
            self._socket.close()
            self._socket = None


def service_ready(notify: socket.socket, process, uid: int, name: str = "Skill Runtime") -> None:
    message, ancillary, flags, _ = notify.recvmsg(1024, socket.CMSG_SPACE(CREDENTIALS_STRUCT.size))
    if (
        flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC)
        or not message.startswith(b"READY=1")
        or not any(
            level == socket.SOL_SOCKET
            and kind == socket.SCM_CREDENTIALS
            and CREDENTIALS_STRUCT.unpack(data)[:2] == (process.pid, uid)
            for level, kind, data in ancillary
        )
    ):
        raise RuntimeError(f"{name} did not authenticate its readiness notification")


def start_s2_host(runtime, resources, command, config, directory, identity) -> None:
    endpoint = directory.parent / "ready"
    notify = resources.enter_context(
        NotifySocket(endpoint, owner_uid=identity["user"], mode=0o200)
    )
    host_process = runtime.start(
        "s2-host",
        [*command, "serve", "--config", config],
        env={
            "PATH": os.defpath,
            "NOTIFY_SOCKET": str(endpoint),
            "RUNTIME_DIRECTORY": str(directory),
        },
        identity=identity,
    )

    def receive():
        runtime.wait(
            lambda: select.select([notify], [], [], 0)[0],
            "the S2 Host notification",
            process=host_process,
        )
        capacity = socket.CMSG_SPACE(CREDENTIALS_STRUCT.size) + socket.CMSG_SPACE(struct.calcsize("i"))
        data, ancillary, flags, _ = notify.recvmsg(1024, capacity, socket.MSG_CMSG_CLOEXEC)
        peers = []
        descriptors = []
        for level, kind, value in ancillary:
            if level == socket.SOL_SOCKET and kind == socket.SCM_RIGHTS:
                descriptors.extend(fd for (fd,) in struct.iter_unpack("i", value))
            elif level == socket.SOL_SOCKET and kind == socket.SCM_CREDENTIALS:
                peers.append(CREDENTIALS_STRUCT.unpack(value))
        try:
            if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC) or len(peers) != 1:
                raise RuntimeError("Invalid S2 Host notification")
            pid, uid, _ = peers[0]
            # The managed Node Host invokes systemd-notify and waits for its barrier.
            if uid != identity["user"] or os.getpgid(pid) != host_process.pid:
                raise RuntimeError("The S2 Host notification has an unexpected sender")
            return data, len(descriptors)
        finally:
            for descriptor in descriptors:
                os.close(descriptor)

    ready, descriptors = receive()
    if descriptors or b"READY=1" not in ready.splitlines():
        raise RuntimeError("The S2 Host did not confirm readiness")
    if receive() != (b"BARRIER=1", 1):
        raise RuntimeError("The S2 Host readiness barrier did not complete")
    endpoint_info = (directory / "host.sock").lstat()
    if (
        not stat.S_ISSOCK(endpoint_info.st_mode)
        or endpoint_info.st_uid != identity["user"]
        or endpoint_info.st_gid != identity["group"]
        or not endpoint_info.st_mode & stat.S_IWGRP
    ):
        raise RuntimeError("The S2 Host did not open the private Skill Runtime bridge")


class Runtime:
    OPTIONAL_SERVICES = {"realtime-relay": "Realtime voice", "camera": "Simulation camera"}
    SIGTERM_EXPECTED = {"browser", "console", "realtime-relay"}

    def __init__(
        self,
        run: Path,
        state: Path,
        startup_timeout: float,
        shutdown_timeout: float,
        *,
        independent_operator: bool = False,
        local_methods: bool = False,
    ):
        self.run = run
        self.state = state
        self.startup_timeout = startup_timeout
        self.shutdown_timeout = shutdown_timeout
        self.services: list[tuple[str, subprocess.Popen, float]] = []
        self.stopping = False
        self.reported_optional_exits: set[str] = set()
        self.optional_services = dict(self.OPTIONAL_SERVICES)
        if independent_operator:
            self.optional_services["skill"] = "Skill Runtime"
        if independent_operator or local_methods:
            self.optional_services["s2-host"] = "Skill S2 Host"

    def start(self, name, argv, *, env=None, pipe=False, shutdown_timeout=None, identity=None):
        with (self.state / f"{name}.log").open("ab") as log:
            process = subprocess.Popen(
                argv,
                cwd=self.run,
                env=env,
                stdout=subprocess.PIPE if pipe else log,
                stdin=subprocess.DEVNULL,
                stderr=log,
                start_new_session=True,
                **(identity or {}),
            )
        self.services.append((name, process, shutdown_timeout or self.shutdown_timeout))
        return process

    def start_notified(
        self,
        resources,
        name: str,
        argv,
        notify_path: Path,
        *,
        uid: int,
        label: str,
        env=None,
        group: int | None = None,
        identity=None,
        ready_fn=service_ready,
    ):
        """Start a service with an authenticated NOTIFY_SOCKET and wait for READY=1."""
        notify = resources.enter_context(NotifySocket(notify_path, group=group))
        process = self.start(
            name,
            argv,
            env=(dict(os.environ) if env is None else dict(env)) | {"NOTIFY_SOCKET": str(notify_path)},
            identity=identity,
        )
        self.wait(lambda: select.select([notify], [], [], 0)[0], label, process=process)
        ready_fn(notify, process, uid, label)
        return process

    def _drain_service(self, name: str, process: subprocess.Popen, timeout: float) -> str | None:
        try:
            live = process.poll() is None
            if live and name == "browser":
                with suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGTERM)
            elif live:
                process.terminate()
            try:
                result = process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGKILL)
                process.wait()
                if name in self.optional_services:
                    self.report_optional_exit(name, -signal.SIGKILL, detail=f"{name} did not drain")
                    return None
                return f"{name} did not drain"
            expected = (0, -signal.SIGTERM) if name in self.SIGTERM_EXPECTED else (0,)
            if result not in expected:
                if name in self.optional_services:
                    self.report_optional_exit(name, result)
                    return None
                return self.exit_message(name, result)
            return None
        finally:
            if process.stdout is not None:
                process.stdout.close()

    def stop(self, *, start: int = 0) -> None:
        failures = []
        for name, process, timeout in reversed(self.services[start:]):
            if failure := self._drain_service(name, process, timeout):
                failures.append(failure)
        del self.services[start:]
        if failures:
            raise RuntimeError(", ".join(failures))

    @contextmanager
    def starting_service(self, name: str):
        first = len(self.services)
        try:
            yield
        except (OSError, RuntimeError, ValueError) as error:
            if name not in self.optional_services or self.stopping:
                raise
            self.report_optional_exit(name, None, detail=str(error))
            self.stop(start=first)
            self.check(startup=True)

    def signal_stop(self, *_):
        self.stopping = True

    def exit_message(self, name: str, status: int) -> str:
        return f"{name} exited with status {status}; see {self.state / (name + '.log')}"

    def report_optional_exit(self, name: str, status: int | None, *, detail: str | None = None) -> None:
        if name not in self.reported_optional_exits:
            detail = detail or self.exit_message(name, status)
            print(f"{self.optional_services[name]} unavailable: {detail}", file=sys.stderr, flush=True)
            self.reported_optional_exits.add(name)

    @contextmanager
    def managed(self):
        try:
            yield
        except BaseException:
            try:
                self.stop()
            except (OSError, RuntimeError) as error:
                print(f"Onboard simulation shutdown: {error}", file=sys.stderr)
            raise
        else:
            self.stop()

    def check(self, *, startup: bool = False) -> None:
        for name, process, _ in self.services:
            status = process.poll()
            if status is None:
                continue
            if name in self.optional_services:
                self.report_optional_exit(name, status)
            elif not startup and name == "browser" and status == 0:
                self.stopping = True
            else:
                raise RuntimeError(self.exit_message(name, status))

    def wait(self, ready, name: str, *, process=None) -> None:
        deadline = monotonic() + self.startup_timeout
        while not ready():
            self.check(startup=True)
            if process is not None and process.poll() is not None:
                raise RuntimeError(f"{name} exited before readiness")
            if self.stopping or monotonic() >= deadline:
                raise RuntimeError(f"Waiting for {name} was interrupted or timed out")
            sleep(0.02)
