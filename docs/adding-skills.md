<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Adding or replacing a skill in Onboard

Onboard separates motion execution into three orthogonal layers so policy iteration and new same-protocol skills require zero Robot Control or Skill Runtime code changes:

1. **Generic execution primitives (`onboard-robot-control`)**: skill-agnostic admission (`EntryGate`), `manifest.json`-driven observation delays and action-history reset, and terminal rules (`endpoint_hold`, `receiver_handoff`, `fixed_pose`).
2. **Versioned policy contracts (routed by `manifest.json` `contract`)**:
   - `onboard-walk-78x23-v1` — continuous velocity-commanded 78×23 policies.
   - `onboard-transition-78x23-v1` — single-shot 78×23 posture transitions, either trajectory-guided (with `reference.json`) or self-contained zero-command (`command_semantics = "zero_command"`, `observation_units[5] = "unit,unit,unit"`).
3. **Skill instances (data + config)**: `<mode>.onnx`, `<mode>.manifest.json`, optional `<mode>.entry_poses.json`, and profile declarations.

---

## 1. Replace an existing skill model (1 step)

You do **not** need to rebuild `skills/library.pb`, edit `profile.json`, or touch any hash tables during development and acceptance testing.

1. Place the updated model and its single-source-of-truth manifest (containing `delay_actor_body_one_tick`, `delay_joint_velocity_one_tick`, and `reset`) into a directory using either layout:
   - **Flat**: `<DIR>/<mode>.onnx`, `<DIR>/<mode>.manifest.json` (plus optional `<DIR>/<mode>.entry_poses.json`, `<DIR>/<mode>.reference.json`, or `<DIR>/reference.json`)
   - **Nested**: `<DIR>/<mode>/model.onnx`, `<DIR>/<mode>/manifest.json` (plus optional `<DIR>/<mode>/entry_poses.json` or `<DIR>/<mode>/reference.json`)
2. Launch Onboard directly with `--models-dir`:

```sh
python3.12 simulation/launch.pyc --pose <pose> --models-dir <DIR>
```

The launcher stages your overridden files and runs the real Rust `check-world`, `check-policy`, and `check-config` contract checks before starting the simulation.

---

## 2. Add a new same-protocol 78×23 skill (0 Rust, 0 Wasm)

Adding a new posture-transition or recovery skill (for example `prone_to_quadrupedal` or `supine_to_quadrupedal`) reuses the existing Boolean posture Wasm module and requires only assets and profile configuration:

1. **Stage policy assets** under `payload/models/<mode>/`:
   - `model.onnx` — exports `command_semantics = "zero_command"` (or trajectory semantics), `default_joint_pos`, `default_root_quat`, `position_target_limits_rad`, and explicit `delay_actor_body_one_tick` / `delay_joint_velocity_one_tick`.
   - `manifest.json` — matches the ONNX contract, observation delay flags, and protocol `reset` strategy (`entry_position_current_velocity_then_previous_target` for `onboard-transition-78x23-v1`; `zero_action_current_velocity_then_previous` for `onboard-walk-78x23-v1`).
   - `entry_poses.json` *(optional)* — `{"schema_version": 1, "poses": [...]}` for multi-pose admission gates; omit to default to inline `entry.poses` or ONNX `default_joint_pos`.
2. **Declare the Control mode** in `profile.json`:
   - Add `<mode>` under `control.control.modes` with `entry` (`EntryGate`), `transition` (`tracking_angular_speed_rad_per_s` and optional `target_projected_gravity`, omitting `reference`/`direction` for self-contained zero-command policies), and `terminal` (`{"kind": "endpoint_hold", "settling": {...}}`).
   - Add `<mode>` under `control.hardware.scenario.mode_actuation` (`kp_gain`, `kd_gain`, `delay_steps`, `vin`, and `contacts`).
3. **Register the skill entry and action** in `profile.json` and `skills/library.pb`:
   - Add the action to `motion_actions`, its binding to `skill.principals`, its method to `skill.task_methods`, and its entry to `skill.library.entries` reusing the existing Boolean posture Wasm artifact (`device_posture_transition` scope, `materials = []`).
4. **Add an optional start pose** (`payload/<pose>.json` + 5-line `payload/start-profiles/<pose>/profile.json` with `"extends": "profile.json"`), then verify with `--pose <pose>` and `--models-dir <DIR>`.

---

## 3. Sealed releases vs. development runs

| Mode | Command | Verification |
| --- | --- | --- |
| Dev / acceptance (default) | `python3.12 simulation/launch.pyc [--models-dir DIR]` | Runs Rust `check-world`, `check-policy`, and `check-config` contract checks; skips release-seal evidence matching. |
| Formal release (`--sealed`) | `python3.12 simulation/launch.pyc --sealed` | Verifies every installed file against top-level `SHA256SUMS` and runs full `check-motion-evidence` qualification. Cannot be combined with `--models-dir`. |

---

## 4. Extending to new policy paradigms

New architectures (different observation/action shapes, history windows, or reflex preemption) do not modify existing `onboard-*-78x23-v1` contracts or skills: define a new versioned `contract` identifier (for example `onboard-<paradigm>-v1`) and register an independent contract adapter in `onboard-robot-control` without introducing skill-specific names into generic control primitives.
