#!/usr/bin/env python3.12
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Static least-privilege verification across tracked `deploy/systemd/*` units."""

from __future__ import annotations

from pathlib import Path


def _active_lines(text: str) -> str:
    return "\n".join(line for line in text.splitlines() if not line.lstrip().startswith("#"))


def verify_systemd_units(root: Path = Path("deploy/systemd")) -> None:
    required = (
        "onboard-sysusers.conf",
        "onboard-deploy-verify.service",
        "robot-core.service",
        "robot-app.service",
        "onboard-realtime-relay.service",
        "onboard-agent-host.service",
    )
    assert not (root / "skill-runtime.service").exists(), (
        "skill-runtime.service must be deleted (onboard-skill-sdk is embedded directly in robot-app)"
    )
    for name in required:
        unit_path = root / name
        assert unit_path.is_file(), f"Missing tracked systemd unit: {unit_path}"
        active = _active_lines(unit_path.read_text(encoding="utf-8")).lower()
        for forbidden in ("/dev/", "sim-hald", "sim-mediad", "mujoco", "world-view", "skill-runtime", "task.sock"):
            assert forbidden not in active, f"Forbidden token {forbidden!r} in {unit_path}"

    sysusers = (root / "onboard-sysusers.conf").read_text(encoding="utf-8")
    sysusers_rows = [tuple(line.split()) for line in _active_lines(sysusers).splitlines() if line.strip()]
    for user in ("onboard-control", "onboard-app", "onboard-relay", "onboard-agent"):
        assert any(len(r) >= 2 and r[0] == "u" and r[1] == user for r in sysusers_rows), (
            f"Missing sysusers entry for {user}"
        )
    assert any(len(r) >= 2 and r[0] == "g" and r[1] == "onboard-agent-ipc" for r in sysusers_rows), (
        "Missing onboard-agent-ipc group in sysusers"
    )
    assert ("m", "onboard-agent", "onboard-agent-ipc") in sysusers_rows, (
        "onboard-agent must belong to onboard-agent-ipc"
    )
    assert ("m", "onboard-agent", "onboard-ipc") not in sysusers_rows, (
        "onboard-agent must NOT belong to onboard-ipc"
    )
    assert "onboard-skill" not in sysusers, "onboard-skill user must be removed"

    verify_unit = (root / "onboard-deploy-verify.service").read_text(encoding="utf-8")
    verify_active = _active_lines(verify_unit)
    for tok in (
        "Type=oneshot",
        "RemainAfterExit=yes",
        "ExecStart=/opt/onboard/current/bin/onboard-deploy verify",
        "PrivateNetwork=yes",
        "PrivateDevices=yes",
        "DevicePolicy=closed",
        "NoNewPrivileges=yes",
        "ProtectSystem=strict",
        "ReadOnlyPaths=/opt/onboard /var/lib/onboard",
    ):
        assert tok in verify_active, f"onboard-deploy-verify.service missing {tok}"
    assert "ReadWritePaths=" not in verify_active, "onboard-deploy-verify.service must stay strictly read-only"

    core = (root / "robot-core.service").read_text(encoding="utf-8")
    core_active = _active_lines(core)
    assert "MemoryLock=" not in core_active, "robot-core.service must not use invalid MemoryLock= directive"
    for tok in (
        "Requires=onboard-deploy-verify.service",
        "After=onboard-deploy-verify.service",
        "User=onboard-control",
        "SupplementaryGroups=onboard-ipc",
        "RuntimeDirectory=onboard-core",
        "ExecStart=/opt/onboard/current/bin/robot-core ",
        "After=onboard-hal.service",
        "PrivateNetwork=yes",
        "PrivateDevices=yes",
        "DevicePolicy=closed",
        "AmbientCapabilities=CAP_SYS_NICE",
        "LimitMEMLOCK=infinity",
        "NoNewPrivileges=yes",
        "ProtectSystem=strict",
        "ReadWritePaths=/run/onboard-core -/run/onboard-hal",
        "--mlockall",
    ):
        assert tok in core_active, f"robot-core.service missing {tok}"

    app = (root / "robot-app.service").read_text(encoding="utf-8")
    app_active = _active_lines(app)
    for tok in (
        "Requires=onboard-deploy-verify.service",
        "After=onboard-deploy-verify.service",
        "User=onboard-app",
        "SupplementaryGroups=onboard-ipc",
        "Wants=onboard-hal.service onboard-media.service robot-core.service onboard-realtime-relay.service",
        "ExecStart=/opt/onboard/current/bin/robot-app ",
        "/run/onboard-hal/hal-rt.sock",
        "--expected-hal-user ",
        "/run/onboard-media/hal-media.sock",
        "--expected-media-user ",
        "/run/onboard-core/control.sock",
        "--expected-core-user onboard-control",
        "/run/onboard-relay/relay.sock",
        "--skills-dir /var/lib/onboard/skills",
        "--topology /etc/onboard/topology.json",
        "--limits /etc/onboard/limits.json",
        "StateDirectory=onboard/recordings onboard/state",
        "PrivateDevices=yes",
        "DevicePolicy=closed",
        "NoNewPrivileges=yes",
        "ProtectSystem=strict",
        "ReadWritePaths=/var/lib/onboard/recordings /var/lib/onboard/state /run/onboard-app -/run/onboard-core -/run/onboard-relay -/run/onboard-hal -/run/onboard-media",
    ):
        assert tok in app_active, f"robot-app.service missing {tok}"
    assert (
        "ReadOnlyPaths=/var/lib/onboard/active-release.bin /var/lib/onboard/skills /etc/onboard"
        in app_active
    ), "robot-app.service must keep /var/lib/onboard/skills and /etc/onboard read-only"

    relay = (root / "onboard-realtime-relay.service").read_text(encoding="utf-8")
    relay_active = _active_lines(relay)
    for tok in (
        "ConditionPathExists=/etc/onboard/relay-config.json",
        "ConditionPathExists=/etc/onboard/credentials/realtime-api-token",
        "User=onboard-relay",
        "SupplementaryGroups=onboard-ipc",
        "RuntimeDirectory=onboard-relay",
        "ExecStart=/opt/onboard/current/bin/onboard-realtime-relay ",
        "--enforce-distinct-uid",
        "ReadWritePaths=/run/onboard-relay",
        "PrivateDevices=yes",
        "DevicePolicy=closed",
        "NoNewPrivileges=yes",
        "ProtectSystem=strict",
        "LoadCredential=",
    ):
        assert tok in relay_active, f"onboard-realtime-relay.service missing {tok}"
    for forbidden in (
        "hal-rt.sock",
        "hal-media.sock",
        "control.sock",
        "recordings",
        "onboard-core",
        "onboard-hal",
        "onboard-media",
    ):
        assert forbidden not in relay_active, f"onboard-realtime-relay.service must not reference {forbidden}"

    agent = (root / "onboard-agent-host.service").read_text(encoding="utf-8")
    agent_active = _active_lines(agent)
    for tok in (
        "User=onboard-agent",
        "Group=onboard-agent-ipc",
        "ExecStart=/opt/onboard/current/agent-host/bin/node /opt/onboard/current/agent-host/src/start.mjs",
        "PrivateDevices=yes",
        "DevicePolicy=closed",
        "NoNewPrivileges=yes",
        "ProtectSystem=strict",
        "ProtectHome=yes",
        "CapabilityBoundingSet=",
        "UMask=0077",
        "InaccessiblePaths=-/run/onboard-hal -/run/onboard-core -/run/onboard-media -/var/lib/onboard/recordings",
        "LoadCredential=llm-api-token:",
        "ReadOnlyPaths=/opt/onboard/current/agent-host -/etc/onboard/agent-config.json",
        "ReadWritePaths=/var/lib/onboard/agent-state -/run/onboard-app",
    ):
        assert tok in agent_active, f"onboard-agent-host.service missing {tok}"
    for forbidden in (
        "hal-rt.sock",
        "hal-media.sock",
        "control.sock",
        "relay.sock",
        "SupplementaryGroups=onboard-ipc",
        "AmbientCapabilities=",
    ):
        assert forbidden not in agent_active, f"onboard-agent-host.service must not reference {forbidden}"


def main() -> int:
    verify_systemd_units()
    print("Systemd least-privilege check passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
