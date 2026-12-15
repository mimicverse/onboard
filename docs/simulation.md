<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# M3.2 Linux simulation

<a id="standalone-models"></a>

## Run on Linux

Download the Linux simulation runtime from the [Onboard Release](https://github.com/mimicverse/onboard/releases) for your version. Extract the archive to any local directory and start the launcher as your regular user (no `sudo` required for local desktop simulation):

```sh
python3.12 simulation/launch.pyc
```

By default, the launcher loads `profile.json` in single-user desktop mode under your user account, runs Control, Skill Runtime, Web Console, and any configured simulation camera locally, and places Unix sockets in a short ephemeral directory whenever the extraction path would approach Linux's 107-byte socket path limit. Open the local Web Console URL printed by the launcher.

Run the same command with `sudo` when you want strict multi-UID service isolation (using the `services` accounts declared in the profile) or when enabling features that hold external credentials (`--voice-config` or `s2_host`).

### Use the Web Console

Under **Single motor control**, choose a **Motor** or select
it in **Robot 3D**. Both views select the same axis. Adjust the target within the
**Configured range** and watch **Measured position**. Select **Release control**
and check that Robot Control confirms handback. Single-motor control can operate
when skills are unavailable. If Control reports that the device is occupied,
check handback for the original run before requesting control again.

To run a skill, wait for Skill Runtime to be ready and use a profile with the
matching motion qualification.

1. Choose a skill from the **Skill library**. Selecting it leaves the current run and pose unchanged.
2. Select **Start** to run the selected skill from the measured pose. During a run, select another skill and use **Start** when available to request a switch. Check **Run details** for the outcome. If **Start** is unavailable, check the active run. If it needs to end, select **Cancel** and wait for confirmed device release.
3. For an active walk, adjust forward, lateral and turning speed. **Stop** sets all three to zero. The walk stays active. **Cancel** ends the current skill and requests device release.
4. Select **Reset** to restore the selected skill’s configured initial pose. Wait for confirmation, then select **Start** when ready.
5. Press Ctrl+C in the launch terminal to shut down. See [shutdown and settlement](#stop-and-read-back-settlement) for service logs and stored results.

**Quadrupedal to Bipedal Transition is experimental.** The robot can fall after rising, before bipedal walking takes over. If the run is interrupted, select the skill you want to run next, click **Reset**, and wait for confirmation before pressing **Start**.

### Choose a start pose

The launch profile sets the startup pose. The default starts M3.2 on two legs. To list the bundled poses or start in another pose, use `--list-poses` or `--pose <name>` (or pass the start-profile path explicitly with `--profile`):

```sh
python3.12 simulation/launch.pyc --list-poses
python3.12 simulation/launch.pyc --pose quadrupedal-home
```

In the **Skill** panel, **Reset** uses the starting pose declared for the selected skill. A library entry without a reset pose offers no skill reset. A standalone simulation reset uses the world’s startup pose only when no action in the profile is bound to a library or declares a reset pose.

| Skill in the Web Console | `--pose` name | Start profile |
| --- | --- | --- |
| Bipedal Walk | `bipedal-home` *(default)* | `profile.json` |
| Quadrupedal Walk | `quadrupedal-home` | `payload/start-profiles/quadrupedal-home/profile.json` |
| Bipedal to Quadrupedal Transition | `bipedal-transition` | `payload/start-profiles/bipedal-transition/profile.json` |
| Quadrupedal to Bipedal Transition | `quadrupedal-transition` | `payload/start-profiles/quadrupedal-transition/profile.json` |

The bundled profiles use paths relative to the extraction directory. A bundled start profile may declare `"extends": "profile.json"` to carry only its pose-specific delta (`initial_pose`, `skill.library`, and any mode-actuation override) instead of repeating the full base profile. A custom profile resolves relative paths from its own directory.

### Optional Assistant voice

The standard Linux runtime includes the voice relay. The Web Console opens with Voice, skills, motors and camera controls. Before Voice is configured, its panel shows setup instructions.

Voice credential isolation requires dedicated multi-UID service accounts (`relay_uid` in `voice.json` plus the `services` accounts in the profile) and therefore requires launching with `sudo` (effective UID 0). In single-user non-root desktop mode, Voice intentionally stays unconfigured and displays setup instructions, and profiles with `s2_host` refuse to start until launched with `sudo` and dedicated service UIDs. To enable Voice under `sudo`, add `--voice-config /path/to/voice.json` to the launcher command; the launcher uses the same bundled relay with every start profile.

Create the file on your machine using the fields in [Realtime voice](#realtime-voice). Keep your provider credential in the separate credential directory. Restart the launcher after changing your settings, then select **Assistant → Voice**.

**3-step Voice Quickstart (local simulation):**

1. Store your provider API key in a relay-only directory (`0700` dir, `0600` file owned by `relay_uid`):
   ```sh
   sudo install -d -m 0700 -o "$RELAY_UID" -g "$RELAY_UID" /var/lib/onboard-voice-creds
   printf '%s' "$REALTIME_API_KEY" | sudo install -m 0600 -o "$RELAY_UID" -g "$RELAY_UID" /dev/stdin /var/lib/onboard-voice-creds/realtime-api-token
   ```
2. Write a minimal `voice.json` with top-level `relay_uid`, `credential_directory`, and `settings` (`endpoint`, `model`, `voice`) (see [Realtime voice](#realtime-voice)):
   ```json
   {
     "relay_uid": 1001,
     "credential_directory": "/var/lib/onboard-voice-creds",
     "settings": {
       "endpoint": "wss://...",
       "model": "...",
       "voice": "..."
     }
   }
   ```
3. Launch with `--voice-config /path/to/voice.json`, open `http://127.0.0.1:<port>` (or `http://localhost:<port>`), and select **Assistant → Voice**.

## Project geometry from standalone model archives

For Linux simulation export, use the URDF and MJCF archives from the same
model revision. Pass their published SHA-256 values to the projector:

```sh
python3.12 -m build.release_assets project-model-packages \
  --urdf "$URDF_ARCHIVE" --urdf-sha256 "$URDF_SHA256" \
  --mjcf "$MJCF_ARCHIVE" --mjcf-sha256 "$MJCF_SHA256" \
  --output "$PROJECTION"
```

The command prints the projection manifest digest. Use that digest and the
two archive digests to select the projection in the simulation materials:

```json
{
  "manifest_sha256": "<projection manifest SHA-256>",
  "packages": {
    "urdf": "<URDF archive SHA-256>",
    "mjcf": "<MJCF archive SHA-256>"
  }
}
```

Place this object under `source.description` in `scene/scene.json`. Update the
profile pins for `scene/scene.json` and `description/manifest.json`, then pass
the projection directory and manifest digest using `--description` and
`--description-sha256`.

<a id="get-the-release-inputs"></a><a id="build-the-three-programs"></a><a id="run-the-programs-you-built"></a>

## Build from source

Open **Build from source** on the matching [Onboard Release](https://github.com/mimicverse/onboard/releases).
Use Linux x86-64 with Python 3.12 (`python3.12`) and `rustup` with the toolchain pinned in `rust-toolchain.toml` (`1.93.1`).
Use `release-inputs.json` to obtain the exact source commits for `onboard-robot-control`,
`onboard-skill-execution`, and `onboard`, the four versioned SDK `.crate` archives, and the
published geometry and policy inputs, then follow the commands listed in that release note to
build the four Linux executables (`onboard-console`, `onboard-realtime-relay`,
`onboard-simulation-control`, and `onboard-skill-execution-runtime`) from source.

To match an existing runtime, use the per-program source commits and binary digests in `release.json`. The Console and the relay build from the same Onboard revision. To verify and seal a desktop simulation release archive, run `python3.12 -m build.release_assets seal`. Repository CI verifies Rust SDK contracts (`apps/tests/control-sdk-peer.sh` and `apps/tests/sdk-consumer.sh`) and runs paired Task API host/Wasm integration checks (`ONBOARD_TASK_RUNTIME` + `ONBOARD_TASK_FIXTURE_WASM`); local `apps/tests/check.sh` falls back to `--build-only` when those variables are unset. Full end-to-end locomotion execution is verified against the assembled simulation release archive.

### Launcher CLI options

| Option | Purpose |
| --- | --- |
| `--profile PATH` | Simulation profile JSON (defaults to `profile.json` in the runtime directory). |
| `--pose NAME` | Start from a bundled pose under `payload/start-profiles/<NAME>/profile.json`. |
| `--list-poses` | List available bundled start poses and exit. |
| `--port <1-65535>` | Override the loopback Web Console HTTP port without editing a checksum-locked profile. |
| `--no-cpu-isolation` | Disable automatic and profile-configured CPU affinity pinning for this launch. |
| `--voice-config FILE` | Enable the bundled realtime voice relay using a local JSON settings file (requires `sudo` for multi-UID credential isolation). |
| `--single-joint-only` | Explicitly start in single-motor mode without Skill Runtime (requires `operator_joint` in the profile). |
| `--models-dir DIR` | Override one or more ONNX policy models, manifests, and optional entry poses/references directly for dev/acceptance testing without rebuilding `library.pb` (mutually exclusive with `--sealed`). See [Adding or replacing a skill](adding-skills.md). |
| `--sealed` | Enforce strict release-seal verification against top-level `SHA256SUMS` and `check-motion-evidence` (mutually exclusive with `--models-dir`). |

## Simulation Profile

The launcher reads a JSON profile with `schema_version: 1`. Build it from the reviewed M3.2 inputs and the matching Robot Control and Skill Execution configurations. Give each concurrent instance its own state directory and loopback port.

| Field | Contract |
| --- | --- |
| `runtime_directory`, `state_directory` | Runtime parent and persistent directory for original Task and Control ledgers and service logs. The launcher creates missing directories automatically and places Unix sockets in a short ephemeral directory when the runtime path would exceed Linux's socket limit. In multi-UID mode, service accounts must be able to traverse the runtime parent. |
| `startup_timeout_ms`, `shutdown_timeout_ms` | Bounds for startup phases and supervised shutdown. |
| `cpu_affinity` | Optional, disjoint nonempty `control` and `services` Linux CPU lists within the launcher's current mask (or `null` to disable pinning). Control, policy inference, and the plant use `control`; the launcher, UI, services, and Rust snapshot and motion observers use `services`. When omitted during live simulation on hosts with at least two physical cores and `taskset`, the launcher automatically prefers the highest-capacity/frequency physical cores for `control` and assigns the remaining non-sibling CPUs to `services` (pass `--no-cpu-isolation` to disable default pinning without editing a checksum-locked profile). This is best-effort affinity placement, not exclusive kernel core reservation. |
| `executables` | Absolute or Profile-relative paths for `control` and `console`. Provide `skill` when enabling skills. The bundled relay is resolved from the package manifest. For a source launch, install the relay alongside the Console executable. Use an absolute path for `s2_node` when configured. |
| `browser` | Optional. Supply an argument array starting with the browser's absolute executable path. The launcher expands `{profile}` to a separate browser directory and appends the loopback URL. |
| `console` | Loopback `port`, HTTP `workers`, and `io_timeout_ms`. Pass `--port <1-65535>` to `simulation/launch.py` to override the loopback port at startup without editing a checksum-locked profile. A Web Console configured for motion needs at least three HTTP workers for regular requests, withdrawal, and device readback. |
| `console.media` | Optional JSON object of external Console sensor settings (`camera`, `tactile_previews`, `tactile_states`, `vision_tactile`) matching `onboard-console`'s `console-config-v1` `media` schema. Use absolute socket paths accessible to the Console. |
| `camera_provider` | Optional. Set `config` to a locked camera configuration under `payload/` and assign a dedicated service `uid`. Point `executables.camera_provider` to the matching `onboard-simulation-camera`. The launcher supplies the main image stream. Use `console.media` for other streams. |
| `services` | Supply `control_uid`, `console_uid`, and the shared `service_gid` for strict multi-UID supervision, Realtime or S2. An S2 Profile also requires `skill_uid`, `s2_uid`, and a separate `s2_bridge_gid`. Set a distinct non-root `browser_uid` when starting a desktop browser with separate service identities. Run with `sudo` (effective UID 0) for multi-UID isolation; running as a regular non-root desktop user without Voice or S2 runs all local simulation services in single-user mode under your UID. |
| `payload` | Source `directory` (`"payload"` in packaged releases; do not duplicate a `sha256` map here — top-level `SHA256SUMS` is the single integrity manifest for `--sealed` runs). Contains the locked scene manifest, initial poses, optional head actuator file, and configured policy models, manifests, and transition references under `payload/`. |
| `control`, `control_source` | Required Control configuration binds axes and limits, clock budgets, receipt capacity, and the stopped-velocity criterion. For skills, add `control_source` with a dedicated `identity` and `generation`. Set `control.control.device.policy_setup` to bind ONNX Runtime and the `same_step` attitude source. |
| `skill`, `motion_actions` | Required for full-skill launch; may be omitted only when launching explicitly with `--single-joint-only` and `operator_joint` is configured. Supply a managed Skill Runtime Profile v5. Each Console selection specifies its `id`, Task `method_id` and `version`, `control_mode`, and submitted `goal`. The selected method's single step names the library entry and device binding. An optional `initial_pose` names a locked payload file for Reset. |
| `scene` | Required path `payload/scene/scene.json`. |
| `initial_pose` | Required relative path to a frozen pose under `payload/` (verified against top-level `SHA256SUMS` in `--sealed` mode). Assign one initial pose to the world. |
| `head_axes` | Optional. Set to a locked head actuator file under `payload/` to include the head axes. |
| `motion` | Required for skills. Set `machine`, `reference_frame`, `reference_point`, `calibration_version`, and `max_age_ms` for original motion evidence. For transition actions, `transition_ground_geom` names the fixed scene plane used to measure the height of the floating base origin. |
| `s2_host` | Required for configured S2 methods. `entry` and `settings.authority_module` name locked `payload/` files. List their additional package metadata and imports in `read_files` as locked `payload/` paths. `settings` follow S2 Host schema 1 and include the frame limit and external credential file. |
| `control_observation` | Required for configured Skill Runtime joint observations. Supply the Robot Control permit's `capacity` and `check_period`. |
| `console.control_idle_ms` | Console idle timeout in milliseconds. Required for manual motion or single-joint control. |
| `operator_joint` | Optional. Enable single-motor control under `services.console_uid` with a dedicated `source`, a read-only `observation`, and an untracked `joint` `mode`. |

### Joint mapping and head actuators

In all four bundled profiles, `tracking.policy.joints` binds each policy joint
directly to its matching body controller joint name (`left_elbow_pitch_joint`
and `right_elbow_pitch_joint`). Keep these mappings aligned with the locked
MJCF that comes with the profile.

The four bundled profiles expose 26 body and head axes, including head yaw, pitch, and
roll. All use the same grant, position target, feedback, and numbered
handback. The locomotion policies use the 23 body axes in `joint_order`.
A body-only deployment can omit the head actuator file and operate its
configured body joints. For manual skill handoffs, Skill Runtime reads the
stop window from the motion provider. The launcher uses the same Control
velocity and timing limits whether or not single-motor control is configured.
The scene's `gimbal_joints` defines the head axes and their order. The locked
`head_axes` file uses `schema_version: 1` and defines `pitch`, `yaw`, and `roll`.
Each axis has `home_rad`, `range_rad`, `max_speed_rad_s`, `max_torque_nm`,
`kp_nm_per_rad`, `kd_nm_s_per_rad`, `centering_stiffness_nm_per_rad`, and
`passive_damping_nm_s_per_rad`. After a single-joint stop, MuJoCo continues
the passive response while Control checks velocity and torque for handback.

When building from source, copy the selected checkout’s
`simulation/inputs/head-actuators.json` to `payload/head/actuators.json` and set
the top-level `head_axes` field to that path. Export records all payload digests
in the single top-level `SHA256SUMS` manifest (do not duplicate `payload.sha256`
inside `profile.json`). If the settings change, qualify each affected start pose
again before exporting. The settings contribute to the calibration and motion
protection digests.

`control.hardware.scenario` can select actuator settings, `support_geoms`,
`self_collision`, and `actuation_delay_steps`. The frozen scene supplies the
robot geometry, identified actuator parameters, and the physics grid. Delay is
in physics substeps and may be at most one Control period.

The locked scene can also configure `simulation.body_joint_backlash_rad`
and `simulation.multi_ccd`. Policy feedback includes configured encoder
play, while rendering and return to the stand use the physical joints.

Use `scenario.mode_actuation` to bind `kp_gain`, `kd_gain` and `delay_steps`
to individual Control modes. A mode may also set `vin` and select its
support geometry and CCD settings. Control applies these settings before it
enables the actuators. An optional `entry_targets_rad` seeds actuator history
and the delay queue at the first authorized locomotion tick. During a receiver handoff, the
selected command applies the receiving mode's proportional gain and preserves
the delay queue. Both stages use the same derivative gain. Control resolves the
receiver from the tracking policy's `terminal.receiver_mode`. If
`mode_actuation` is set, it must cover all tracking modes.

Observation delay flags (`delay_actor_body_one_tick` and
`delay_joint_velocity_one_tick`) are declared solely in each policy's
`manifest.json` (and verified against ONNX metadata when embedded), never
duplicated in `profile.json`. Protection always uses live feedback.
`min_home_gravity_alignment` sets the ongoing orientation guard.
`home_ramp` sets the duration and position threshold for a smooth move
from measured joint angles to the policy HOME before the actor starts.

For day-to-day policy iteration and acceptance testing, launch in the default
dev/unsealed mode (optionally with `--models-dir DIR` containing
`<mode>.onnx` + `<mode>.manifest.json` [+ `<mode>.entry_poses.json`] or
`<mode>/model.onnx` + `<mode>/manifest.json` [+ `<mode>/entry_poses.json`]):
the launcher stages the new policy files and runs the real Rust `check-world`,
`check-policy`, and `check-config` contract checks without rebuilding
`library.pb` or re-sealing evidence. Pass `--sealed` when launching a formal
release bundle to enforce top-level `SHA256SUMS` and `check-motion-evidence`
verification.

Set `terminal.kind` to select how the motion ends. `endpoint_hold` keeps any
posture transition (trajectory-guided or self-contained zero-command) running at
the target posture until the measured state settles. `receiver_handoff` blends a
trajectory transition policy into its receiving velocity policy once the
measured state settles. Both rules require `settling` limits for duration,
timeout, gravity, angular speed, and sample continuity (plus optional joint
error, RMSE, and joint-speed limits). `receiver_handoff` also requires
`receiver_mode`, `duration`, and `handoff_joint_error_rad`, and uses the
receiving mode's `entry` posture gate during the blend. Control records
completion when the device adopts the corresponding command. A finite plan can
use `fixed_pose` with a receiving mode, a duration, and a compensation factor.

Motion evidence binds the scene digest, initial pose digest, selected
scenario, and any configured transition ground geometry. Each Control mode
reports the digest of its loaded model.

### Prepare a motion qualification request

Set `SIMULATION_PROFILE` to the absolute path of the candidate deployment Profile.
Run the launcher in the locked source environment. Provide the Control supply, Skill
Runtime, selected Wasm files and all declared payload inputs. The unsigned
Profile may omit the library manifest, evidence, verification reports and
their payload pins. Keep the entry IDs, artifacts, bindings, Task methods,
motion selections and actual device materials.

```bash
python3.12 -B -m build.prepare_motion_request --profile "$SIMULATION_PROFILE"
```

The command stages the inputs in a temporary directory and runs Control's
offline world and policy checks. JSON output identifies each entry and Wasm
digest alongside its selection, tracking grid and receipt capacity. The
issuer resolves the referenced entry and contract from its candidate release.
When an action declares an initial pose, its selection includes
`reset_pose_sha256`, the digest of that action's locked pose file. Actions
that share a Control mode can bind different poses. An action without a
Reset target omits the field.
The command starts no services and grants no motion authority. Normal startup
recomputes the same selections and checks the installed library and reports.

### Skill admission

When the profile configures skills, the launcher checks the installed Skill
Library, report and evidence digests before starting services. Qualification
binds the selected Skill method, binding, Control materials, control grid,
scene, motion source and calibration.
Every installed Task method that references a motion entry must match its
approved direct method and binding. Give Walk methods velocity targets and
transition methods one Boolean `true` target. Supply each entry's report-bound
`evidence` under a locked payload path. The launcher consumes this evidence
before passing the runtime configuration to Skill. Allow endpoint capacity for
Skill readbacks plus the execution and settlement connections.

Full-skill startup is strictly fail-closed: if `skill` is omitted, skill
material is missing, any entry in the deployed library fails qualification, or
a configured S2 Host fails its startup check, the launcher reports the error
and exits instead of silently downgrading to single-motor mode. Once a
qualified S2 Host is running, a runtime provider failure only affects decisions
that need it.

To start Robot Control and the Web Console without Skill Runtime (using the
locked scene, initial pose, head actuator file, and shared Control protection
settings), pass `--single-joint-only` explicitly on a profile that enables
`operator_joint`. The Skill Library, Skill Runtime, policy models, and ONNX
Runtime are only started on the full-skill path. A profile without
`operator_joint` cannot use `--single-joint-only`.

When both controls are configured and qualified, the Console starts before
Skill Runtime. Skills are available once Skill Runtime is ready. If Skill
Runtime fails to start or exits, the launcher keeps healthy Control and
Console services running. Robot Control still owns the device decision.
An active or unsettled skill grant can block a motor grant until Control
confirms handback for the original generation.

Control cold-loads each selected policy
and reports its tracking grid, Body receipt capacity, and any transition
schedule. The tracking grid must cover the approved plan. The configured
Body receipt capacity must also include the preceding `HoldAndEnable`
receipt. Body control checks the remaining capacity again when admitting a plan.

Each new execution retains its own run binding in device receipts.

Bounded simulation evidence binds each selected skill and its approved
targets. After qualification, the launcher enables `bounded_simulation` in
the generated Skill Runtime configuration and checks it before startup.
Idle time at the Console does not consume a task's budget. Skill Runtime
applies `skill.limits.task_window_ms` when it admits a bounded task.

For a Skill source in `skill.observation_sources`, use `kind: robot_control_joint`
and a joint from `control.hardware.joints`. The launcher derives the axis ID,
world binding, and feedback-only socket. Use distinct names for joint and
motion sources. Other source fields follow the Skill Runtime
contract.

S2 methods use `decision.kind: "s2"` with approved `memories`. Keep the S2 Host
bundle layout. Place the entry, its adjacent package metadata and every imported
authority file under `payload/` (verified by top-level `SHA256SUMS` in `--sealed`
releases). The launcher grants the Host read access to
the entry, authority module and `s2_host.read_files`. The host requires Linux
POSIX ACLs on the runtime filesystem and the system `setfacl` utility.

Reserve a separate non-root UID for each running service and reserve
`s2_bridge_gid` for the Host and Skill Runtime. Keep both UIDs out of
`skill.principals`. Use a private Skill state directory owned by `skill_uid`.
Supply a canonical absolute `credential_file` outside the payload, owned by
`s2_uid` with mode `0400` or `0600`. Its path must be controlled by root or
the Host account. Shared writable ancestor directories require the sticky bit.
This trusted local deployment shares the
Console's loopback network. An untrusted adapter would require independent
network isolation from operator endpoints.

In `s2_host.settings`, set `frame_bytes` once. The launcher derives the bridge
socket and release digest, matches both providers' configuration reports,
and runs the Host's check and service under `s2_uid`. Only the Host and
Skill Runtime can traverse the private bridge. The launcher authenticates the
Host's readiness notifier and checks the listening socket before starting Skill
Runtime. If a qualified Host fails at startup or exits, methods
that call S2 cannot complete that decision. The launcher keeps local methods
and independently configured single-motor control available.
Production Assistant voice and field Recall require their own confirmed
inputs and acceptance evidence.

### Simulated camera

For a configured `camera_provider`, use the matching Linux simulation camera
build, the host's `libEGL.so.1`, and a driver that supports headless EGL
OpenGL. Build from the clean Onboard release checkout with the locked HWI
archive and prepared offline Cargo inputs.

```sh
"$SIM_VENV/bin/python" simulation/camera_supply.py --output "$SIM_CAMERA_SUPPLY"
(cd "$SIM_CAMERA_SUPPLY" && sha256sum --check --strict SHA256SUMS)
```

Set `SIM_CAMERA_SUPPLY` to a new output directory and point
`executables.camera_provider` to its `bin/onboard-simulation-camera`. The
build record identifies the Cargo lock, HWI SDK, Onboard revision, and ELF
digest. The executable contains the renderer.

The camera configuration uses `schema_version: 1`, `stream`, `sensor_entity`,
`parent_body`, `position_m`, `xyaxes`, `vertical_fov_deg`, `width_px`,
`height_px`, `stride_bytes`, and `frame_interval`. The pose is relative to
`parent_body`. Use `world` for a fixed camera. `xyaxes` gives two orthogonal
unit axes, and the camera looks along its local negative Z axis.
`frame_interval` gives seconds and frames, in that order. Use NV12-compatible
dimensions and stride.

The launcher verifies the camera binary and build record, then uses the same
verified copy for configuration checks and startup under the dedicated UID.
The camera reads poses from the current simulation instance and renders a
separate scene copy. Once the first frame is ready, the named stream appears
in the Assistant canvas. If pose data becomes unavailable, the camera clears
the stale frame and resumes on the same binding when poses return. A qualified
camera that fails to start or exits leaves the Console running with the configured
robot stream unavailable. Leave
`camera_provider` unset to use the laptop camera entry.

### Realtime voice

The file passed to `--voice-config` is a JSON object with the fields below at its root. Packaged start profiles select the scene, pose and skill qualification. Both source and packaged launches read Voice settings from the deployment file. The credentials stay in the service account’s private directory.

| Field | Contract |
| --- | --- |
| `relay_uid` | Dedicated non-root relay UID, distinct from all other simulation service UIDs. |
| `credential_directory` | Absolute deployment-provisioned directory owned by the relay UID with no group or other access. It contains the approved `realtime-api-token` credential file. |
| `settings` | The relay's approved `endpoint`, `model`, `voice`, `io_timeout_ms`, and `max_turns`. The launcher supplies the relay version, Unix socket, and Console UID. |
| `retained_turns`, `retention_ms` | Optional pair for voice control of skills. Set both to positive integers to retain original Task requests. Omit both for conversation alone. |

Run the supervising launcher with effective UID 0 so it can start the services
under their assigned identities. The launcher verifies the Console and relay
agree on the socket, peer UID and protocol. It passes the credential directory
only to the relay. A configured Console and relay can carry on a conversation
with the Skill Runtime offline or with no skills installed.

To offer a skill through Voice, authorize the Console UID in the Skill Runtime
and supply that skill’s verified contract. Execution uses the normal Task
endpoint. A missing contract or Task permission leaves conversation available.
A missing Voice configuration or an unavailable provider leaves local controls
available. The simulation keeps the same motion action file in each case.

Validate provider connectivity from the relay service account in its actual
network environment. Confirm DNS resolution of the approved WSS hostname
and TCP reachability to the preferred resolved address. Use the endpoint
hostname for SNI and the system CA store for certificate verification. DNS
resolution, TCP, TLS, and the WebSocket upgrade share the configured
`settings.io_timeout_ms` budget. Verify that the deployed relay opens an
authenticated provider session.

Use the Console's [Assistant voice controls](../apps/docs/realtime-voice.md)
for recording, playback, and direct skill commands. The Console sends a
clear voice command through the same Task Runtime as the Skills panel.

## M3.2 motion functions

A motion profile selects the ONNX model and manifest for each action under
`payload/models/` and a shared reference for posture transitions.

A launch creates one world at the selected pose. The Console submits the
configured Task method and version. Its step selects the library entry and
binding, and the entry identifies the skill contract. The deployment selects
the Control mode. A transition policy declares its physical direction in
`tracking.policy.transition.direction`. Control qualifies the model,
reference and live entry conditions before enabling motion.

Both walking modes declare `command_semantics=forward_m_per_s,lateral_m_per_s,yaw_rad_per_s`. Under `tracking.policy.entry`, supply `projected_gravity`, `gravity_error_rad`, `joint_error_rad` and `angular_speed_rad_per_s`. Control compares current feedback with this envelope and the model's HOME. For transitions, the motion provider reports the last adopted physics step, sample time, height above the configured ground plane and body-frame gravity.

A frozen `initial_pose` JSON file declares `joint_positions_rad` keyed by
scene joint name, `root_position_m` with three values, and
`root_orientation_wxyz` with four values. The launcher and plant verify the
pose file SHA-256. Prepare the pose from the approved measured posture or
the qualified Walk HOME during input preparation. Record the source asset
and digest alongside the generated pose digest. Rust Control separately
loads and qualifies each ONNX model and manifest.

Qualify each action on the target profile whenever its approved inputs change.

| Skill ID | Display name | Configuration | Qualification checks |
| --- | --- | --- | --- |
| `bipedal_walk` | Bipedal Walk | Supply the command-qualified ONNX, manifest, and matching one-step task binding. The policy derivative records the source model's HOME as the explicit action offset while preserving its graph. The Rust Walk loader, MuJoCo world, and Console support the configured mode and task. | Verify commanded motion within the configured limits and use continuous feedback to confirm unpowered handback. |
| `quadrupedal_walk` | Quadrupedal Walk | Supply the command-qualified ONNX, manifest, independent joint order, HOME, and root pose. The same loader, world, and Console support the configured mode and task. Record any simulation target-limit derivative separately from its source bytes. | Confirm that the profile applies the approved limits. Verify handback and measure end-to-end command timing. |
| `bipedal_to_quadrupedal` | Bipedal to Quadrupedal Transition | Configure the forward direction, locked reference, and entry and tracking limits under `tracking.policy.transition`. Bind the verified transition method and terminal posture source. | Use feedback from the same world to confirm that the robot settles in the quadrupedal posture before handback. |
| `quadrupedal_to_bipedal` | Quadrupedal to Bipedal Transition | Configure the reverse direction, locked reference, and entry and tracking limits under `tracking.policy.transition`. Bind the verified transition method and terminal posture source. | Use feedback from the same world to confirm that the robot stands and the device adopts the zero-command Bipedal Walk receiver. |

Record the source model, deployed model, and manifest SHA-256 values in the
artifact and profile records. Both deployed Walk models carry the command
semantics required by the Rust loader. The loader rejects transition models
at a Walk mode.
Control generates `phase,target_pitch_rad,target_height_m` within each
authorized transition activation.
Use actual feedback from the same world to qualify the source pose between
actions. Startup and model queries establish the deployment identity. Motion
and handback require separate evidence.

## Stop and read back settlement

Press Ctrl+C in the launch terminal or send SIGTERM to the launcher. Closing
a browser started by the launcher also ends that session. The launcher stops
the services it started in reverse order. With single-motor control and a
running Skill Runtime, Skill Runtime stops before the Console, and Control
stops last. A profile without single-motor control stops the Console before
Skill Runtime, then Control. The launcher starts a configured relay before the Console and stops it after the Console. A running S2 Host stops after Skill Runtime and before Control.
If a required service fails to drain, the launcher exits with an error.
Logs and original receipts remain in `state_directory`.

During a Walk slot, the device write, physics steps, and feedback sampling
share the original Control deadline. Joint feedback and inertial feedback are
from one step. The Console reads the latest immutable pose frame without
taking the physics lock. A preview failure does not complete or cancel
an already admitted Task.

The body pose and 26 joint angles share one `sampled_at_ns`.
`angular_velocity_rad_s` reports local XYZ angular velocity in rad/s.
`projected_gravity` is the unit gravity vector in the same frame.

Bounded Walk plans include a zero-speed phase. During single-joint jog and
release, the stand supports the base at the installed `initial_pose` while
MuJoCo continues solving the joint physics. During a locomotion run, the stand
releases on the first authorized physics step after the body joints are
granted, enabled, and given a target. A skill switch keeps the same simulation
world. The original execution records where control went, and the next execution
records the first command the robot adopted.

**Robot 3D** follows the robot across a world-fixed 10 cm grid. Drag to orbit or scroll to zoom. Turn **Follow** off for a stationary camera and on to recenter on the robot. **Reset view** restores the viewing angle and scale. Base height is measured from the world origin. Amber markers show active MuJoCo floor contacts in the current pose sample.

During a walk, **Stop** and **X** set all three velocity components to zero.
The run stays active so you can adjust the speed again. A completed transition
holds its final posture. Falls leave the robot in the simulated
posture. A lost connection, invalid feedback, or a protection stop follows
the normal Control stop and handback procedure.

If a skill still controls the robot, the Console requests its release before resetting the pose. After an interrupted run, Control can also recover the same simulation world once it has fenced the previous execution and verified that no new execution holds control. Control confirms the reset after verifying the requested pose. **Run details** retains the original receipts. The physics clock and step count continue.

You can still cancel a protected run or one that has already handed back
control while its original generation remains eligible. A pending receipt
or `Outcome::Closed { handed_back: false, .. }` leaves handback unconfirmed.

After a browser reload in the same simulation, open **Run details**. If the
Console reconnects to the original run, **Check device release** reads its
receipts. When recovery is ready, **Retry device release** requests release
again for that execution. Wait for confirmation before starting another skill.

After restarting the supervisor, open **Run history**, enter the original
**Task ID**, select **Look up**, then **Check device release** to read its
receipts. After a normal shutdown, the original Acquire receipt can confirm
handback once Control verifies continuous torque-off feedback. For a
cancellation, look for **Returned to the starting posture**. A successful skill
reset names the skill whose initial pose was restored.

A new launch creates
a new world and run binding. The existing ledger retains prior Task and Control
results, and a prior grant that still occupies the physical scope blocks new
authorization. A fresh world's initial pose cannot settle the old grant. Use a
separate state directory for a new independent trial. Use the approved M3.2
configuration and actual device feedback for board qualification.
