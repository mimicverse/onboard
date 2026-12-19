<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Software Acceptance Verification (`v0.6.0`)

Verify `robot-app`, `onboard-realtime-relay`, and `onboard-deploy` against `robot-core` and either hardware daemons (`onboard-hal.service`, `onboard-media.service`) or desktop simulation (`sim-hald`, `sim-mediad`).

## 1. Same-Origin & Read-Only Mode

- Cross-origin `POST` to `/api/*` or `GET /api/voice/ws` returns `403`.
- Same-origin Web UI requests work directly (`GET /` sets no cookie); starting `robot-app --read-only` blocks motion writes (`403 read_only_mode`) while keeping E-Stop reachable.

## 2. E-Stop, Skills, 26-Axis Control & Setup

| Check | Pass Condition |
| --- | --- |
| **E-Stop** (`POST /api/estop/trip`) | Direct `PeerRole::EmergencyOnly` latch `< 1 ms`, wire dispatch `< 5 ms`; HTTP `200` (`confirmed`) only when HAL confirms matching `hal_boot_id` / `connection_epoch` and `last_estop_trip_id`, `estop_latched && torque_on_mask == 0 && unconfirmed_mask == 0`, and gimbal `is_stopped() && stop_confirmed` (or `valid_mask == 0` when no gimbal is present). |
| **Clear E-Stop** (`POST /api/estop/clear`) | Matching `expected_estop_epoch` via `robot-core`; local latch clears only after `estop_latched == false`. |
| **Skills & Lattice** (`prepare-pose`, `start`, `input`) | **Prepare pose** smoothly reaches entry pose; `StartIntent` + `onboard-skill-sdk` catalog validation drive `Core::StartPolicy` / `UpdatePolicyInput`; sliders snap `ui_step_ticks` to `step_ticks` and **Zero** zeroes aligned rate channels. |
| **Joints & Head Gimbal** | 23 body axes + 3 deduplicated gimbal axes (`head_yaw_joint`, `head_pitch_joint`, `head_roll_joint`); unknown IDs fail closed (`400`); finite radians sent without synthesized HAL timestamps. |
| **Reset view / Reset sim** | **Reset view** (hardware + sim) frames camera only; **Reset sim** (`POST /api/simulation/reset-pose`, sim only) releases torque if energized, resets MuJoCo world to `t=0`, spawns skill initial pose, and advances `world_epoch`. |
| **Hardware Verification** (`/setup`) | `POST /api/setup/selftest` returns `ok: true` only when `robot-core`, `direct-estop`, and `mcap-v060` all pass; `POST /api/setup/imu-check` passes when tilt `< 2.0°` and gyro norm `< 0.05 rad/s`. |

## 3. Non-Blocking `v0.6.0` MCAP Recorder & Playback

- **Start / Stop** (`/api/recorder/{start,stop}`): `start` fails closed (`503`) if `robot-core` telemetry or non-zero `ActiveRelease.approval_digest` is unavailable; `stop` finalizes active sessions cleanly (`409` if idle). Archives use `onboard.mcap.v0.6.0` with unmodified `CLOCK_MONOTONIC` timestamps, independent `binding`/`gimbal_binding`, lossless `(capture_gen, source_seq, codec)` frames, continuous torque-off proof, and `"clean"` vs `"abnormal_abort"` markers.
- **Inspect / Playback** (`/api/recorder/{inspect,prepare-playback,start-playback}`): `inspect` validates regular `.mcap` containment and `v0.6.0` format; `prepare-playback` / `start-playback` additionally reject abnormal-abort, energized, incomplete, discontinuous, topology-mismatched, or active-release-mismatched `(platform_digest, approval_digest, catalog_generation)` archives fail-closed before issuing `Core::PreparePlayback` and `StartIntent` + `handle_id`.

## 4. Media Streams & Realtime Voice

- All streams (`web_preview`, `ai_vision`, `recorder`, `mic_enabled`, `speaker_enabled`) start off (`POST /api/media/streams`).
- `GET /api/media/camera/snapshot` returns `403` when disabled, reads strictly from `hal-media.sock`, and returns `415` for non-MJPEG codecs.
- `POST /api/media/flush-playback` returns truthful 3-stage daemon status (`503` with `hardware_stopped: false` if offline).
- `GET /api/voice/ws` enforces per-turn write/round budgets, `AuthorityGate` manual takeover preemption, and hardware-first `emergency_stop`.

## 5. Zero-Simulation Release Gate

After packaging via `build/package_runtime.py` or `build/deploy_board.py` (see [`docs/adding-skills.md`](../../docs/adding-skills.md#2-board-deployment)), verify all 5 Zero-Sim layers and ELF64 arch/ABI consistency:

```sh
python3 -B build/verify_zero_sim.py \
  --repo-root . \
  --binary /path/to/robot-app-nosim \
  --archive /path/to/onboard-runtime-0.6.0.tar.gz \
  --expected-arch aarch64
```

Licensed under [GPL-3.0-only](../../LICENSE).
