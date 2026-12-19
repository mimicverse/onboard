<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Adding Skills & Deploying Board Releases (`v0.6.0`)

Adding or updating a same-protocol skill requires zero changes to `robot-core` or `robot-app`: `robot-core` executes skill-agnostic admission (`EntryGate`), `policy_io_contract.json` bindings, CAS `StartIntent`, and settling, while `robot-app` loads verified `.skill` catalogs directly in-process via `onboard-skill-sdk`.

Each `.skill` bundle (`<skills_dir>/<skill_id>{,.skill}`) contains `manifest.pb`, `verification.pb`, `model.onnx`, `policy_io_contract.json`, and optional `entry_pose.json`, `reference.json`, and `control_profile.json` (defined by `onboard-skill-sdk`).

## 1. Test Locally in MuJoCo Simulation

Pass a verified catalog directory (`library.pb`, `control-manifest.json`, `.skill` bundles, and matching unpacked `<skill_id>/` directories) via `--skills-dir`:

```sh
./target/release/sim-launch \
  --world-mode interactive_sandbox \
  --skills-dir <SKILLS_DIR> \
  --mujoco-config <MUJOCO_CONFIG_JSON>
```

`sim-launch` verifies every archive, emits policy specs into `robot-core.json`, extracts canonical reset poses for `sim-hald`, materializes `active-release.bin` (`OBAR` v1), and exposes the updated catalog dynamically in Web UI (`GET /api/skills/catalog`) and Voice (`/api/voice/ws`). See [World Modes and Viewport Actions](simulation.md#world-modes-and-viewport-actions) for **Prepare pose**, **Reset sim**, and **Reset view**.

## 2. Board Deployment

### One-Command Board Deployment

`build/deploy_board.py` runs ARM64 cross-compilation, 5-layer Zero-Sim verification, packaging, release sealing, pre-commit `robot-core --check-config` gating, and atomic board apply over `ssh://` or `adb://`:

```sh
python3 -B build/deploy_board.py \
  --bsp-dir <BSP_DIR> \
  --skills-dir <SKILLS_DIR> \
  --target ssh://ops@robot-host.example \
  --bootstrap
```

| Flag | Purpose |
| --- | --- |
| `--bsp-dir <DIR>` | Required board BSP source repository (or set `ONBOARD_BSP_DIR`). |
| `--target ssh://user@host[:port]` / `adb://<serial>` | Target board transport. |
| `--package-only --output-dir <DIR>` | Build, verify all 5 Zero-Sim layers, and stage archives offline without pushing. |
| `--bootstrap` | Install BSP assets, systemd units, and sysusers, and disable specified legacy units (`--disable-service`). |
| `--board-trial` | Project a board-trial `control-manifest.json` for formally passing non-reflex skills (add `--include-safety-reflex` or repeatable `--allow-unverified-skill <id>` if explicitly opted in). |
| `--dry-run` | Validate and seal on the target board without mutating live services. |

### Manual Seal & Atomic Apply (`onboard-deploy`)

Seal `active-release.bin` (`OBAR` v1) and board `robot-core.json` manually using regular non-symlink topology/limits files (e.g., `/etc/onboard/<board>/topology.json` and `/etc/onboard/<board>/limits.json`), the HAL daemon's `--check-config` calibration SHA-256 (`--calibration-sha256`, or `--calibration <PATH>`), the board's HAL service user (`--hal-user`), a strictly increasing `--revision` and `--catalog-generation`, and `--ort-library-path` whenever policies are non-empty. Update `active-release.bin` in `<RELEASE_DIR>/SHA256SUMS` before running `apply`:

```sh
onboard-deploy seal-release \
  --topology /etc/onboard/<board>/topology.json \
  --limits /etc/onboard/<board>/limits.json \
  --calibration-sha256 <CAL_SHA256> \
  --skills-dir /var/lib/onboard/skills \
  --control-manifest /var/lib/onboard/skills/control-manifest.json \
  --hal-user <HAL_USER> \
  --ort-library-path /opt/onboard/lib/libonnxruntime.so \
  --revision 2 \
  --catalog-generation 2 \
  --output-release /opt/onboard/releases/v0.6.0-r2/active-release.bin \
  --output-core-config /etc/onboard/robot-core.json

# Refresh active-release.bin digest in SHA256SUMS before atomic apply:
REL_SHA=$(sha256sum /opt/onboard/releases/v0.6.0-r2/active-release.bin | awk '{print $1}')
grep -v '  active-release.bin$' /opt/onboard/releases/v0.6.0-r2/SHA256SUMS > /opt/onboard/releases/v0.6.0-r2/SHA256SUMS.tmp
printf '%s  active-release.bin\n' "$REL_SHA" >> /opt/onboard/releases/v0.6.0-r2/SHA256SUMS.tmp
mv -f /opt/onboard/releases/v0.6.0-r2/SHA256SUMS.tmp /opt/onboard/releases/v0.6.0-r2/SHA256SUMS

sudo onboard-deploy apply --release-dir /opt/onboard/releases/v0.6.0-r2
```

Licensed under [GPL-3.0-only](../LICENSE).
