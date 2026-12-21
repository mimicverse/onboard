<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Desktop MuJoCo 4.0.1 Simulation (`v0.6.0`)

Onboard runs a 100% Python-free Rust desktop simulation using the exact same `onboard-hardware-sdk` (`hal_rt` / `hal_media`), `onboard-robot-control` (`control.sock`), `onboard-skill-sdk`, and `robot-app` contracts as the physical robot. All simulation crates enforce `#![forbid(unsafe_code)]` outside the single `dlopen` / C11 shim FFI boundary (`sim-mujoco-sys`).

## Quickstart

For standalone clones without private sibling checkouts, first verify and unpack the four `v0.6.0` SDK `.crate` archives from [Onboard Releases](https://github.com/mimicverse/onboard/releases) (`python3 -B build/package_sdks.py unpack --sdk-dir <SDK_RELEASE_DIR> --dest .sdk-cache --write-cargo-config .cargo/config.toml`, and configure `onboard-hardware-sdk` in `../onboard-robot-control/.cargo/config.toml`). Then build `robot-core` and the simulation binaries once, and launch with your MuJoCo 4.0.1 shared library (`--mujoco-lib`), robot scene config (`--mujoco-config`), and optional verified skills bundle (`--skills-dir` + `--ort-lib`):

```sh
cargo build --release --manifest-path ../onboard-robot-control/Cargo.toml --bin robot-core
cargo build --release -p onboard-sim-launch -p onboard-sim-hald -p onboard-sim-mediad -p onboard-robot-app
./target/release/sim-launch --world-mode interactive_sandbox
```

`sim-launch` materializes `active-release.bin` (`OBAR` v1) and head actuator defaults (`simulation/inputs/head-actuators.json`), then starts all processes in dependency order. Open `http://127.0.0.1:18088/` directly in your browser.

| Key Flag / Env | Default / Behavior |
| --- | --- |
| `--run-dir <dir>` | Runtime sockets, recordings, and materialized configs (`/tmp/onboard-v060-sim`; stale `*.sock` cleaned on launch, never on `--print-plan`). |
| `--bind <host:port>` | Web UI HTTP bind address (`127.0.0.1:18088`). |
| `--world-mode <mode>` | `canonical` (default) or `interactive_sandbox`. |
| `--skills-dir <dir>` / `ONBOARD_SKILLS_DIR` | Verified catalog directory (`library.pb`, `control-manifest.json`, `.skill` bundles, and matching unpacked `<skill_id>/` directories). |
| `--mujoco-lib <path>` / `MUJOCO_LIB_PATH` / `ONBOARD_MUJOCO_LIB` | Explicit `libmujoco.so.4.0.1` path (ABI `4.0.1` verified on `dlopen`). |
| `--ort-lib <path>` / `ONBOARD_ORT_LIB` | Explicit `libonnxruntime.so*` path. |

Run `sim-launch --help` for full overrides (`--mujoco-config`, `--world-overlay`, `--multi-robot-count`, `--read-only`, `--realtime-endpoint`, `--realtime-credentials-dir`, `--agent-host-*`, `--print-plan`, `ONBOARD_TARGETS_DIR`).

## Runtime Stack & Acyclic Crates (`simulation/`)

`sim-launch` supervises the local stack in dependency order (plus optional `onboard-realtime-relay` and `agent-host` when configured):

| Crate / Binary | Role |
| --- | --- |
| `sim-mujoco-sys` (`onboard-sim-mujoco`) | Minimal `dlopen` FFI for `libmujoco.so.4.0.1`, surfaceless Mesa EGL offscreen renderer, and binary `PoseSocketServer`/`PoseSocketClient`. |
| `sim-scenario` (`onboard-sim-scenario`) | Declarative skill test specs, random sampling, and acceptance matching shared with `robot-app` (`feature = "simulation"`). |
| `sim-engine` (`onboard-sim-engine`) | `WorldEngine`, world compiler, actuator law, 3-axis gimbal, disturbance pulses, drag interaction, skill evaluation, and `FleetManager`. |
| `sim-hald` (`onboard-sim-hald`) | `hal_rt` v1 (`AF_UNIX + SOCK_SEQPACKET`, `SO_PEERCRED` UID fencing, optional `--require-clear-boot-inhibit`), `WorldEngine`, `pose.sock`, and `sim-world.sock`. |
| `sim-mediad` (`onboard-sim-mediad`) | `hal_media` v1 (`SetCapturePolicy`, `--allowed-uid`, chunked EGL/ffmpeg MJPEG frames, 3-stage `FlushPlayback`, `HostHealthCollector`). |
| `sim-launch` (`onboard-sim-launch`) | Auto-discovery, `.skill`/overlay verification, in-process MJCF limit compilation, config materialization, and clean `SIGINT`/`SIGTERM` supervision. |
| `robot-core` & `robot-app` | Unmodified 50 Hz motion controller (zero simulation code) and Web UI gateway (`feature = "simulation"` adds Layer-3 3D assets). |

## World Modes and Viewport Actions

| Mode | Flag | Rules |
| --- | --- | --- |
| Canonical qualification | `--world-mode canonical` | Bare physics world; forbids overlays and drag perturbations (`CanonicalModeForbidsInteraction`). Supports **Reset sim**. |
| Interactive sandbox | `--world-mode interactive_sandbox` | Loads verified world overlays (e.g. `simulation/worlds/studio-interactive/world.json`, ignoring `*.license` sidecars) into hermetic `model.mjb`, `world-scene.json`, and `assets/<sha256>.bin`; enables bounded drag wrenches (`<= 40 N`, `<= 10 N·m`), fleet mode (`2..=16` robots), and **Reset sim**. |

| Action | Scope | Behavior |
| --- | --- | --- |
| **Reset view** | Hardware & simulation | Resets 3D camera framing only; never touches torque or physics. |
| **Prepare pose** (`POST /api/skills/prepare-pose`) | Hardware & simulation | Smoothly ramps the robot into the selected skill's canonical entry pose. |
| **Reset sim** (`POST /api/simulation/reset-pose`) | Simulation only | Safely releases active torque to `ReadyOff` if energized, resets all world objects, contacts, velocities, and time to `t=0`, and spawns robot(s) at the selected skill's initial pose. |

For the 5-layer Zero-Sim real-robot guarantee and acceptance checks, see [`apps/README.md`](../apps/README.md#zero-simulation-build-and-packaging) and [`apps/docs/software-acceptance.md`](../apps/docs/software-acceptance.md).

Licensed under [GPL-3.0-only](../LICENSE).
