<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Onboard Applications (`v0.6.0`)

## Workspace Binaries (`apps/`)

| Binary / Crate | Role |
| --- | --- |
| `robot-app` (`apps/robot-app`) | Web UI gateway, in-process `onboard-skill-sdk` catalog & lattice validator, ordinary motion client (`App -> Core`), direct `EmergencyTrip`-only HAL client (`< 1 ms` latch / `< 5 ms` dispatch), Voice WebSocket (`/api/voice/ws`), local Agent UDS server, operator-gated media, and non-blocking `v0.6.0` MCAP recorder (bounded `try_send()`, zero blocking `send()`). |
| `agent-host` (`apps/agent-host`, optional) | Process-isolated Node `>= 24.9.0` agent (`onboard-agent-host.service`) configured by `/etc/onboard/agent-config.json` with systemd `LoadCredential=llm-api-token`; connects only to `agent.sock` with zero inbound TCP ports. |
| `onboard-realtime-relay` (`apps/realtime-relay` + `realtime-wire`) | Stateless TLS/WSS proxy (`ONBRTS04`, `User=onboard-relay`) holding the `0600` Realtime credential with zero HAL, `robot-core`, or recordings access; enforces `console_user`/`console_uid` and `--enforce-distinct-uid`. |
| `onboard-deploy` (`apps/onboard-deploy`) | Offline atomic deployer (`apply`, `rollback`, `verify`, `status`, `seal-release`) validating `SHA256SUMS` and `active-release.bin` before stopping services and swapping `/opt/onboard/current`. |

HTTP write endpoints (`POST`/`PUT`/`DELETE`) and `GET /api/voice/ws` enforce same-origin checks (`403` on cross-origin) for trusted operator LAN deployments; pass `--read-only` to disable motion writes on observation-only instances.

## Unified IPC Sockets (`onboard-ipc` Group)

Identical `AF_UNIX + SOCK_SEQPACKET` / `AF_UNIX` contracts across real hardware and desktop simulation, with optional `SO_PEERCRED` verification (`--expected-*-user` / `--expected-*-uid`); production systemd units pass these socket paths explicitly:

| Flag | Production Socket | Peer / Contract |
| --- | --- | --- |
| `--hal-socket` | `/run/onboard-hal/hal-rt.sock` | Direct `PeerRole::EmergencyOnly` E-Stop channel |
| `--media-socket` | `/run/onboard-media/hal-media.sock` | Chunked `HalMediaChannel`, `SetCapturePolicy`, `FlushPlayback`, `HostHealth` |
| `--control-socket` | `/run/onboard-core/control.sock` | `robot-core` (`StartIntent`, manual, policy, gimbal, playback) |
| `--agent-socket` | `/run/onboard-app/agent.sock` | Local UDS server for `agent-host` (`/agent/*`) |
| `--relay-socket` | `/run/onboard-relay/relay.sock` | `onboard-realtime-relay` (`ONBRTS04`) |

## Zero-Simulation Build and Packaging

- **3-Layer Offline MIT 3D**: Layer 1 (`web/js/render-core.js`), Layer 2 (`web/js/robot-view.js`), and vendored MIT Three.js 0.174.0 (`web/vendor/three/`) ship on both hardware and simulation. Layer 3 (`web/sim/*`) and `/api/simulation/*` compile strictly behind `#[cfg(feature = "simulation")]`.
- **5-Layer Zero-Sim Gate (`build/verify_zero_sim.py`)**: proves `0` simulation bytes on `--no-default-features` builds across (1) `cargo tree` dependency closure, (2) `ingress/assets.rs` cfg-gating + non-sim web & `agent-host` source scan, (3) ELF64 symbol table & ABI (`nm`/`readelf`), (4) stripped ELF `strings` scan, and (5) packaged `onboard-runtime` archive arch/file/full-binary scan across all four binaries and license notices.
- **Packaging & Deployment**: [`build/package_runtime.py`](../build/package_runtime.py) builds the 4-binary `onboard-runtime` `.tar.gz` (plus systemd units, `LICENSE`, `THIRD_PARTY_NOTICES`, `SHA256SUMS`, optional `--agent-host-dir` / `--active-release`); [`build/deploy_board.py`](../build/deploy_board.py) runs end-to-end ARM64 build, Zero-Sim gate, and atomic deploy.

## Related Docs

- [Realtime Voice](docs/realtime-voice.md) · [Software Acceptance](docs/software-acceptance.md) · [Desktop Simulation](../docs/simulation.md) · [Skills & Board Deploy](../docs/adding-skills.md)

Licensed under [GPL-3.0-only](../LICENSE).
