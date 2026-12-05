<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Run the M3.2 simulation

Onboard runs the M3.2 robot in MuJoCo 4.0.1 on Linux x86-64. Control the
simulated robot from the local Web Console.

<a id="安装-linux-桌面发行包"></a>

## Run on Linux

Use an x86-64 Linux host with glibc 2.35 or later, CPython 3.12 with
`libpython3.12.so.1.0`, a browser, and `sudo` access. The runtime includes
the Python dependencies, four start profiles, the scene, and the matching
Skill Libraries. It runs offline after download.

Download `mujoco-runtime.tar.gz` from the
[Onboard releases](https://github.com/mimicverse/onboard/releases) page. Use the
SHA-256 shown in the notes for the release you downloaded. In the download
directory, replace the placeholder below with that value. Keep the short
installation path so the Unix socket names fit.

```sh
archive_sha256='<SHA-256 from the release notes>'
printf '%s  %s\n' "$archive_sha256" mujoco-runtime.tar.gz | sha256sum --check --strict &&
install_parent=$(mktemp -d /var/tmp/m3.XXXXXX) &&
chmod 0755 "$install_parent" &&
tar -xzf mujoco-runtime.tar.gz -C "$install_parent" &&
cd "$install_parent/onboard-simulation"
```

From the extracted `onboard-simulation` directory, verify its files against the
bundled `SHA256SUMS` and start the simulator:

```sh
sha256sum --check --strict SHA256SUMS &&
install -d -m 0711 runtime &&
python_bin=$(command -v python3.12) &&
sudo -- "$python_bin" -I -S -B simulation/launch.pyc --profile profile.json
```

Open the URL printed as `Console origin` in your browser. Press Ctrl+C in the
launch terminal to stop the simulator. The bundled profiles use separate
service identities, so `sudo` runs the supervisor while Control and Console
run under their assigned accounts.

Run the launcher directly as the current user with a custom profile that
uses a single service identity. A custom `browser` command opens the console
automatically. Set `browser_uid` to the desktop user when running with separate
service identities, and preserve the desktop session's display and runtime
environment. Closing the browser process started by the launcher ends that
run. To open the URL yourself, omit `browser` and `browser_uid`.

<a id="选择起姿"></a>

### Choose a start pose

The default `profile.json` starts the robot on two legs. Stop the simulator
before choosing a different profile. From the extraction directory, use the
corresponding path with `--profile`.

| Skill | Profile |
| --- | --- |
| Bipedal Walk | `profile.json` |
| Quadrupedal Walk | `payload/start-profiles/quadrupedal-home/profile.json` |
| Bipedal to Quadrupedal Transition | `payload/start-profiles/standing-measured/profile.json` |
| Quadrupedal to Bipedal Transition | `payload/start-profiles/gorilla-measured/profile.json` |

For example, to start on all fours:

```sh
python_bin=$(command -v python3.12) &&
sudo -- "$python_bin" -I -S -B simulation/launch.pyc \
  --profile payload/start-profiles/quadrupedal-home/profile.json
```

The bundled profiles use paths relative to the extraction directory. A custom
profile resolves relative paths from its own directory.

<a id="可选-assistant-语音"></a>

### Optional Assistant voice

Build `onboard-realtime-relay` from the same Onboard revision as the Console.
In the extraction directory, create a separate profile that specifies
`executables.realtime_relay` and `realtime`. Supply your own WSS endpoint,
model, voice, dedicated relay UID, and private `qwen-realtime` credential.
Pass the new profile to `--profile`. See [Realtime voice](#realtime-voice)
for configuration and service requirements.

## Standalone models

Download the URDF, MJCF, or ONNX archives from the
[M3 Robot Models v0.1.0 release](https://github.com/mimicverse/onboard/releases/tag/m3-linux-v0.1.0).
For a ready-to-run installation, use the Linux runtime above.

<a id="准备宿主和供件"></a>
<a id="从固定源码构建并运行"></a>

## Build from source

The instructions below cover the published Linux v0.2.0 build. For another
release, use its build inputs and the source revisions in its `release.json`.

Install Git, Bash, rustup, a C compiler and linker, GNU binutils, system
development headers, and CPython 3.12 with pip, venv, and a shared library.
Make sure `cargo` and `rustc` are on your PATH before changing `CARGO_HOME`.
The v0.2.0 byte-for-byte Control build used Rust/Cargo 1.93.1,
CPython 3.12.14, GCC 15.2.0, GNU ld 2.46, and glibc 2.43.

<a id="取得同版输入"></a>

### Get the release inputs

Use the `executables.console`, `executables.control`, and `executables.skill`
records in the archive's `release.json` to match each repository, commit,
and source tree. Linux v0.2.0 uses these revisions.

| Component | Source revision |
| --- | --- |
| Onboard | [50bff0a6433785c2af10e901e117deb0e059b8a0](https://github.com/mimicverse/onboard/tree/50bff0a6433785c2af10e901e117deb0e059b8a0) |
| Robot Control | [9feb21eeadd52b0a23caafe955162fe11961e683](https://github.com/mimicverse/onboard-robot-control/tree/9feb21eeadd52b0a23caafe955162fe11961e683) |
| Skill Execution | [2f64e322c9d5c0d63b749c0deedee0d52c65eabe](https://github.com/mimicverse/onboard-skill-execution/tree/2f64e322c9d5c0d63b749c0deedee0d52c65eabe) |

For each checkout, set `SOURCE_REPOSITORY`, `SOURCE_COMMIT`, `SOURCE_TREE`, and
`SOURCE_DIR` from the release record and run:

```sh
git clone "https://github.com/$SOURCE_REPOSITORY.git" "$SOURCE_DIR" &&
git -C "$SOURCE_DIR" switch --detach "$SOURCE_COMMIT" &&
test "$(git -C "$SOURCE_DIR" rev-parse 'HEAD^{tree}')" = "$SOURCE_TREE"
```

Use the [v0.2.0 build inputs](https://github.com/mimicverse/onboard/releases/tag/m3-linux-v0.2.0)
for `build-fixed-root.sh`, `actuator_model-1.4.0.tar.gz`, the corresponding Wasm
source, `export-materials.json`, and their `SHA256SUMS`. Verify these files
with that checksum list. The release notes also list the corresponding source
and license information. The runtime carries `LICENSE`, `payload/NOTICE.txt`,
and `payload/THIRD-PARTY-RUST-LICENSES.txt`.

Use the tracked SDK archives in the three checkouts. For Control, take the
exact `build/inputs/onboard-robot-control-sdk-0.1.0.crate` from the matching
Onboard checkout. The Python wheel lock is
[requirements-linux-x86_64-cp312.txt](https://github.com/mimicverse/onboard-robot-control/blob/9feb21eeadd52b0a23caafe955162fe11961e683/simulation/mujoco/requirements-linux-x86_64-cp312.txt).
Get MuJoCo Core and NumPy from PyPI with the hashes in that lock. Use the
release's Actuator Model source archive to build the locked wheel. See the
[Robot Control build guide](https://github.com/mimicverse/onboard-robot-control/blob/28333a15b2e056790b1a86721ae2eca7ff2e36a3/README.md#linux-simulation-provider)
for the original wheel and SDK preparation commands.

<a id="从源码构建三个程序"></a>

### Build the three programs

In one Bash session, set `ONBOARD_SRC`, `CONTROL_SRC`, and `SKILL_SRC` to the
absolute paths of the three clean checkouts. Set `RELEASE_INPUTS` to the
directory containing the four build inputs and their checksum file. Set
`CPYTHON_ROOT` to the absolute path of the CPython 3.12.14 installation with
shared libraries. Set `INSTALL_ROOT` to the absolute path of the verified
runtime extraction directory if you plan to reuse its approved data.

Prepare the inputs with registry access:

```bash
set -e
BUILD_ROOT=$(mktemp -d /var/tmp/m3src.XXXXXX)
chmod 0755 "$BUILD_ROOT"
export CARGO_HOME="$BUILD_ROOT/cargo"
BUILD_INPUTS="$BUILD_ROOT/inputs"
SIM_WHEELHOUSE="$BUILD_INPUTS/wheelhouse"
CONTROL_WORK="$BUILD_ROOT/control"
SIM_VENV="$BUILD_ROOT/venv"
CPYTHON="$CPYTHON_ROOT/bin/python3.12"
mkdir -p "$CARGO_HOME" "$SIM_WHEELHOUSE" "$CONTROL_WORK"
"$CPYTHON" -m venv "$SIM_VENV"

(cd "$RELEASE_INPUTS" && sha256sum --check --strict SHA256SUMS)
install -m 0644 "$ONBOARD_SRC/build/inputs/onboard-robot-control-sdk-0.1.0.crate" "$BUILD_INPUTS/"
public_requirements=$(mktemp)
sed '/^actuator-model==/d' \
  "$CONTROL_SRC/simulation/mujoco/requirements-linux-x86_64-cp312.txt" > "$public_requirements"
"$SIM_VENV/bin/python" -m pip --isolated download --index-url https://pypi.org/simple \
  --only-binary=:all: --require-hashes -r "$public_requirements" -d "$SIM_WHEELHOUSE"
rm "$public_requirements"

ACTUATOR_BUILD_DIR="$BUILD_ROOT/actuator-build"
"$CPYTHON" -m venv "$ACTUATOR_BUILD_DIR"
"$ACTUATOR_BUILD_DIR/bin/python" -m pip --isolated install \
  --index-url https://pypi.org/simple setuptools==84.2.1
TZ=UTC SOURCE_DATE_EPOCH=1796366605 "$ACTUATOR_BUILD_DIR/bin/python" -m pip --isolated wheel \
  --no-index --no-build-isolation --no-deps -w "$SIM_WHEELHOUSE" \
  "$RELEASE_INPUTS/actuator_model-1.4.0.tar.gz"

(
  cd "$CONTROL_SRC"
  ci/prepare.sh --all
  cargo fetch --locked --manifest-path simulation/control/Cargo.toml \
    --target x86_64-unknown-linux-gnu
)
(
  cd "$SKILL_SRC"
  "$CPYTHON" -B ci/prepare.py
  cargo fetch --locked --manifest-path runtime/Cargo.toml --target x86_64-unknown-linux-gnu
)
```

Use the released `build-fixed-root.sh` on a host that permits user, mount,
and network namespaces. The script recreates the paths used to build the Linux
v0.2.0 Control executable. Building from another path can change the digest
even with the same source revision. The script calls the normal
`ci/build_simulation.py` supplier entry point.

```bash
unshare -Urnm -- bash "$RELEASE_INPUTS/build-fixed-root.sh" \
  "$CONTROL_SRC" "$CONTROL_WORK" "$CARGO_HOME" "$BUILD_INPUTS" "$CPYTHON_ROOT"
SIM_CONTROL_SUPPLY="$CONTROL_WORK/output/native"
(cd "$SIM_CONTROL_SUPPLY" && sha256sum --check --strict SHA256SUMS)
```

Build Skill Runtime and the Console using their locked inputs. The application
preparation step downloads any missing locked registry archives before the
offline build.

```bash
(
  cd "$SKILL_SRC"
  CARGO_TARGET_DIR="$BUILD_ROOT/skill-target" ci/build_runtime.sh
)

build_application() (
  cd "$ONBOARD_SRC"
  source apps/build/application.sh
  select_application "$1"
  stage="$BUILD_ROOT/$1"
  mkdir "$stage"
  CARGO_ARCHIVES_FETCH=1 prepare_application "$stage"
  export CARGO_TARGET_DIR="$stage/target"
  CARGO_ENCODED_RUSTFLAGS=$(IFS=$'\x1f'; printf '%s' "${app_remap[*]}")
  export CARGO_ENCODED_RUSTFLAGS
  application_cargo --config "$stage/cargo.toml" build --release --locked --offline -p "$app_package"
)
build_application console
```

Run `build_application realtime-relay` in the same shell if you want the
matching Relay for Assistant voice.

<a id="用源码构建的程序启动"></a>

### Run the programs you built

Use the verified extraction directory for the approved profiles, models,
runtime libraries, Skill Libraries, and qualification reports and evidence.
Before reusing them, compare the rebuilt Control and Skill Runtime hashes
with `release.json`. If either differs, obtain matching qualification
reports, evidence, and a Skill Library before starting. The example below
uses the default profile and writes the absolute paths of all three rebuilt
programs to a new profile.

```bash
"$SIM_VENV/bin/python" -m pip --isolated install --no-index \
  --find-links "$SIM_CONTROL_SUPPLY/wheelhouse" --only-binary=:all: --require-hashes \
  -r "$SIM_CONTROL_SUPPLY/simulation/mujoco/requirements-linux-x86_64-cp312.txt"

"$SIM_VENV/bin/python" -B - "$INSTALL_ROOT" "$BUILD_ROOT" "$SIM_CONTROL_SUPPLY" <<'PY'
import hashlib
import json
from pathlib import Path
import sys

installed, build, control = (Path(path).resolve(strict=True) for path in sys.argv[1:])
release = json.loads((installed / "release.json").read_bytes())
profile = json.loads((installed / "profile.json").read_bytes())
rebuilt = {
    "console": build / "console/target/release/onboard-console",
    "control": control / "bin/onboard-simulation-control",
    "skill": build / "skill-target/release/onboard-skill-execution-runtime",
}
for role, path in rebuilt.items():
    with path.open("rb") as binary:
        digest = hashlib.file_digest(binary, "sha256").hexdigest()
    print(f"{role} {digest} {path}")
    if role in {"control", "skill"} and digest != release["executables"][role]["sha256"]:
        raise SystemExit(f"{role} differs from the approved release")
    profile["executables"][role] = str(path)
with (installed / "profile-from-source.json").open("x", encoding="utf-8") as output:
    output.write(json.dumps(profile, indent=2) + "\n")
PY

install -d -m 0711 "$INSTALL_ROOT/runtime"
cd "$ONBOARD_SRC"
sudo -- "$SIM_VENV/bin/python" -B simulation/launch.py \
  --profile "$INSTALL_ROOT/profile-from-source.json"
```

<a id="从已批准输入导出完整发行包"></a>

### Export a complete runtime from approved inputs

Set `SIMULATION_PROFILE` to the approved profile and
`SIMULATION_RELEASE_MATERIALS` to the matching `export-materials.json`.
Set `APPROVED_SIMULATION_RELEASE_MATERIALS_SHA256` to the manifest's verified,
approved SHA-256. For the published manifest, use the value in the release's
build-input checksum list.
A complete runtime needs the referenced scene, geometry, actuator parameters,
start poses, policy models, transition reference, ONNX Runtime, Skill Wasm,
Skill Library, and qualification evidence. Keep the ONNX Runtime license and
notices locked as `ort-license` and `ort-notices` in `payload.sha256`.

The material manifest records the selected `profile_sha256` and active
`executables`. Each executable has a repository, source commit, source tree,
and SHA-256. For Control, use the supplier's `control-material.json` with
the original `source_build_record_sha256`. Optional Relay and simulated
camera executables need their matching build records. The released
`export-materials.json` describes the exact released inputs. Use a matching
manifest and approval if you substitute files or change the profile.

Run the exporter from a clean Onboard checkout with the locked wheelhouse:

```bash
cd "$ONBOARD_SRC"
"$SIM_VENV/bin/python" simulation/export_release.py \
  --profile "$SIMULATION_PROFILE" --materials "$SIMULATION_RELEASE_MATERIALS" \
  --materials-sha256 "$APPROVED_SIMULATION_RELEASE_MATERIALS_SHA256" \
  --wheelhouse "$SIM_CONTROL_SUPPLY/wheelhouse" --output "$BUILD_ROOT/mujoco-runtime.tar.gz"
```

When sourcing geometry from a separate Description projection, also pass
`--description` with its `runtime-geometry/` directory and
`--description-sha256` with the approved manifest hash. It must match the
profile's `description/manifest.json` digest. The exporter checks the scene
against the Control supplier's scene loader and packages the verified runtime
files, bytecode, private Python dependencies, and licenses.

<a id="操作-web-console"></a>

## Use the Web Console

The launcher verifies and stages the approved profile and prints the loopback
URL. It also opens the configured desktop browser when requested.
Select a configured skill under **Skills** to submit a Task. The Console
can look up the task by task ID or by the original submission ID. Its withdrawal
action uses that same original submission ID. Withdrawal can prevent admission
or cancel an admitted task. Use **Check device handback** to read the original
Control receipts. The Task state, the original Release, and the later Acquire
settlement have separate readbacks. A ready Console with a rendered robot model
establishes startup and preview. Motion and safe handback require execution
receipts and separate physical evidence.

## Simulation Profile

The simulation launcher accepts JSON `schema_version: 1`. Build the Profile
from the reviewed M3.2 inputs and versioned Control and Skill configurations.
Concurrent instances require separate state directories and loopback ports.

| Field | Contract |
| --- | --- |
| `runtime_directory`, `state_directory` | Runtime parent and persistent directory for original Task and Control ledgers and service logs. Service accounts must be able to traverse the runtime parent. The launcher controls access to each private run directory. |
| `startup_timeout_ms`, `shutdown_timeout_ms` | Bounds for startup phases and supervised shutdown. |
| `cpu_affinity` | Optional, disjoint nonempty `control` and `services` Linux CPU lists within the launcher's current mask. Control, policy inference, and the plant use `control`. The launcher, UI, services, and Rust snapshot and motion observers use `services`. |
| `executables` | Absolute or Profile-relative paths for bundled `control`, `skill`, and `console`. Set `realtime_relay` for Realtime voice. Use an absolute path for `s2_node` when configured. |
| `browser` | Optional. Supply an argument array starting with the browser's absolute executable path. The launcher expands `{profile}` to a separate browser directory and appends the loopback URL. |
| `console` | Loopback `port`, HTTP `workers`, and `io_timeout_ms`. A Motion Console needs at least three HTTP workers for regular requests, withdrawal, and device readback. |
| `console.media` | Optional. Give each Console media option and its arguments as one string array. Use `--camera-preview` for the main image, `--tactile-preview` for each tactile image, `--tactile-state` for pressure and contact, and `--tactile-electrode` for electrode labels. Use absolute socket paths accessible to the Console. See the [Console guide](https://github.com/mimicverse/onboard/blob/3d8233be1bae9b62717796fc97ac7b80788cab43/apps/README.md) for argument order and units. |
| `camera_provider` | Optional. Set `config` to a locked camera configuration under `payload/` and assign a dedicated service `uid`. Point `executables.camera_provider` to the matching `onboard-simulation-camera`. The launcher supplies the main image stream. Use `console.media` for other streams. |
| `services` | Supply `control_uid`, `console_uid`, and the shared `service_gid` for joint control or Realtime. Set a distinct non-root `browser_uid` when this Profile starts a desktop browser with separate service identities. Run the supervising launcher with effective UID 0 when using separate identities. |
| `payload` | Source `directory` and `sha256` map keyed by relative member path. Include the approved digest for `scene/scene.json`. The scene manifest inventories its own assets. Each configured model, manifest, and transition reference is referenced under `payload/`. |
| `control`, `control_source` | Versioned Control config and Skill Runtime source `identity` and `generation`. The config binds the frozen scene and digest, axes and limits, clock budgets, receipt capacity, and stopped-velocity criterion. `control.device.policy_setup` binds ONNX Runtime and the `same_step` attitude source. |
| `skill`, `motion_actions` | Skill Runtime managed Profile v5 and a list of Console actions with `contract_id`, `version`, and `goal`. The action, its single direct Skill entry, and the Control mode share the same ID. Give Walk methods velocity targets and transition methods exactly one Boolean `true` target. For each motion entry, supply its report-bound `evidence` as a locked path under `payload/`. The launcher consumes that input before passing the remaining configuration to Skill Runtime. The Skill readback concurrency plus two execution and settlement connections must fit the Control Skill endpoint. |
| `scene` | Required path `payload/scene/scene.json`. |
| `initial_pose` | Required relative path to a frozen pose under `payload/` with a matching SHA-256 in the payload inventory. Assign one initial pose to the world. |
| `motion` | `machine`, `reference_frame`, `reference_point`, `calibration_version`, and `max_age_ms` for original motion evidence. For transition actions, `transition_ground_geom` names the fixed scene plane used to measure the height of the floating base origin. |
| `s2_host` | Required for configured S2 methods. `entry` names a locked `payload/` member. `settings` follow S2 Host schema 1 and include the frame limit, authority module, and credential file. |
| `control_observation` | Required for configured Skill Runtime joint observations. Supply the Robot Control permit's `capacity` and `check_period`. |
| `console.control_idle_ms` | Console idle timeout in milliseconds. Required for manual motion or single-joint control. |
| `operator_joint` | Optional. Enable single-joint control under `services.console_uid`. Set a dedicated `source`, a read-only `observation`, a `joint` `mode` without policy tracking, and locked `head_axes` settings under `payload/`. Voice has its own configuration. |

When reusing a custom profile from an earlier release, move its existing
`operator_joint.idle_ms` value to `console.control_idle_ms` and remove the old
key. Keep the value in milliseconds. For manual motion without single-joint
control, set `console.control_idle_ms` directly and omit `operator_joint`.

In all four bundled profiles, `tracking.policy.joints` maps the policy's
`left_elbow_pitch_joint` and `right_elbow_pitch_joint` to the Fleet's
`left_elbow_joint` and `right_elbow_joint`, respectively. Keep these mappings
and use the locked MJCF that comes with the profile.

Single-joint control exposes 26 Fleet axes, including head yaw, pitch, and
roll. All use the same grant, position target, feedback, and numbered
handback. The locomotion policies use the 23 body axes in `joint_order`.
The scene's `gimbal_joints` defines the head axes and their order. The locked
`head_axes` file uses `schema_version: 1` and defines `pitch`, `yaw`, and `roll`.
Each axis has `home_rad`, `range_rad`, `max_speed_rad_s`, `max_torque_nm`,
`kp_nm_per_rad`, `kd_nm_s_per_rad`, `centering_stiffness_nm_per_rad`, and
`passive_damping_nm_s_per_rad`. After a single-joint stop, MuJoCo continues
the passive response while Control checks velocity and torque for handback.

When assembling a Linux runtime, copy the locked
[`head-actuators-with-passive.json`](https://github.com/mimicverse/onboard/blob/3d8233be1bae9b62717796fc97ac7b80788cab43/simulation/inputs/head-actuators-with-passive.json)
to `payload/gimbal/head-actuators-with-passive.json`. Set
`operator_joint.head_axes` to that path and record its SHA-256 in each
profile's `payload.sha256`. If the settings change, qualify each affected start
pose again before exporting. The settings contribute to the calibration and
motion protection digests.

`control.hardware.scenario` can select actuator settings, `support_geoms`,
`self_collision`, and `actuation_delay_steps`. The frozen scene supplies the
robot geometry, identified actuator parameters, and the physics grid. Delay is
in physics substeps and may be at most one Control period.

The locked scene can also configure `simulation.body_joint_backlash_rad`
and `simulation.multi_ccd`. Policy feedback includes configured encoder
play, while rendering and return to the stand use the physical joints.

Use `scenario.mode_actuation` to bind `kp_fw`, `kd_fw` and `delay_steps`
to individual Control modes. A mode may also set `vin` and select its
support geometry and CCD settings. Control applies these settings before it
enables the actuators. An optional `entry_targets_rad` seeds actuator history
and the delay queue at the first authorized locomotion tick. During a receiver handoff, the
selected command applies the receiving mode's proportional gain and preserves
the delay queue. Both stages use the same derivative gain. Control resolves the
receiver from the tracking policy's `terminal.receiver_mode`. If
`mode_actuation` is set, it must cover all tracking modes.

For a velocity policy, `delay_actor_body_one_tick` delays the actor's
angular velocity and projected gravity. Protection uses live feedback.
`min_home_gravity_alignment` sets the ongoing orientation guard.
`home_ramp` sets the duration and position threshold for a smooth move
from measured joint angles to the policy HOME before the actor starts.

Set `terminal.kind` to select how the motion ends. `endpoint_hold` keeps the
Bipedal to Quadrupedal Transition policy running at the endpoint until the
measured state settles. `receiver_handoff` blends the Quadrupedal to Bipedal
Transition policy into zero-command Bipedal Walk once the measured state
settles. Both rules require `settling` limits for duration, timeout, gravity,
angular speed, and sample continuity. `receiver_handoff` also requires
`receiver_mode`, `duration`, and `standing_joint_error_rad`, and uses the
receiving mode's posture envelope during the blend. Control records completion when
the device adopts the corresponding command. A finite plan can use
`fixed_pose` with a receiving mode, a duration, and a compensation factor.

Motion evidence binds the scene digest, initial pose digest, selected
scenario, and any configured transition ground geometry. Each Control mode
reports the digest of its loaded model.

Before starting services, the launcher checks the installed Skill Library,
report and evidence digests. Qualification binds the selected Skill method,
binding, Control materials, control grid, scene, motion source and calibration.
Every installed Task method that references a motion Entry must match its
approved direct method and binding. Control cold-loads each selected policy
and reports its tracking grid, Fleet receipt capacity, and any transition
schedule. The tracking grid must cover the approved plan. The configured
Fleet receipt capacity must also include the preceding `HoldAndEnable`
receipt. Fleet checks the remaining capacity again when admitting a plan.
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
bundle layout and lock its entry, package manifest, and imported authority
files in `payload.sha256`. In `s2_host.settings`, set `frame_bytes` once and
reference `authority_module` under `payload/`. The launcher derives the private
socket and release digest from the Skill Library binding and matches the two
providers' `check-config` reports before startup. The Host reads its own
`credential_file` and completes its readiness barrier before Skill Runtime
starts. Production Assistant voice and field Recall require their own confirmed
inputs and acceptance evidence.

<a id="仿真主图"></a>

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
the stale frame and resumes on the same binding when poses return. Leave
`camera_provider` unset to use the laptop camera entry.

### Realtime voice

Supply the matching Linux x86-64 Console and `onboard-realtime-relay` from
the same approved application revision. To enable voice, add a `realtime`
object to the Simulation Profile:

| Field | Contract |
| --- | --- |
| `relay_uid` | Dedicated non-root relay UID, distinct from all other simulation service UIDs. |
| `credential_directory` | Absolute deployment-provisioned directory owned by the relay UID with no group or other access. It contains the approved `qwen-realtime` credential file. |
| `settings` | The relay's approved `endpoint`, `model`, `voice`, `io_timeout_ms`, `turn_timeout_ms`, and `max_turns`. The launcher supplies the relay version, Unix socket, and Console UID. |
| `retained_turns`, `retention_ms` | Console capacity and retention for original voice request recovery. |

Run the supervising launcher with effective UID 0 so it can start the services
under their assigned identities. Authorize the Console UID in the Skill
Runtime Profile. The launcher qualifies the relay config and the Console's
expected endpoint before starting services. It creates a private persistent
voice state directory for the Console and passes `CREDENTIALS_DIRECTORY`
only to the relay. The relay starts before the Console. If it exits after
startup, the launcher reports the voice outage and continues supervising the
existing Task and Control services.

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

A Linux v0.2.0 installation includes the deployed policy models, transition
reference, four qualified start profiles, and their matching Skill Libraries.
The runtime stores the models and manifests under `payload/models/`.
The [standalone model release](https://github.com/mimicverse/onboard/releases/tag/m3-linux-v0.1.0)
provides the same deployed ONNX models, manifests, and shared transition
reference in `m3-onnx.tar.gz`. Its `corresponding-source/` directory contains the
source archive for those exports, including the input models, projection
scripts, and reconstruction instructions. Use the runtime's locked deployment
models to run the simulator. The source files serve to inspect or reproduce
the exports.

A simulation launch opens one world from the frozen initial pose and
qualifies every configured locomotion model. Each mode retains its own
observation binding, command limits, and model identity.
The launcher projects authorized motion actions from the Profile to the
Console. Both command families use the same Task API and original submission
identity. A single provider supplies Walk motion and transition posture
evidence from the original Control grids in the same world. Use the same
directional ID for a transition's action contract, verified Skill entry,
Control mode, and `tracking.policy.transition.direction`. Rust Control
qualifies the actual model and reference for that direction. The provider
reports the last adopted physics step, its sample time,
the height above the configured ground plane, and body-frame gravity.
Both Walk modes declare
`mg_command_semantics=forward_m_per_s,lateral_m_per_s,yaw_rad_per_s`.
For each Walk mode, provide `tracking.policy.entry` with the approved
`projected_gravity`, `gravity_error_rad`, `joint_error_rad`, and
`angular_speed_rad_per_s`. Control checks the current feedback against that
window and the loaded model's HOME before enabling the mode. The initial pose
selection does not authorize motion.

A frozen `initial_pose` JSON file declares `joint_positions_rad` keyed by
scene joint name, `root_position_m` with three values, and
`root_orientation_wxyz` with four values. The launcher and plant verify the
pose file SHA-256. Prepare the pose from the approved measured posture or
the qualified Walk HOME during input preparation. Record the source asset
and digest alongside the generated pose digest. Rust Control separately
loads and qualifies each ONNX model and manifest.

For a new deployment or a change to the approved inputs, use the following
qualification checks.

| Skill ID | Display name | Configuration | Qualification checks |
| --- | --- | --- | --- |
| `bipedal_walk` | Bipedal Walk | Supply the command-qualified ONNX, manifest, and matching one-step task binding. The policy derivative records the source model's HOME as the explicit action offset while preserving its graph. The Rust Walk loader, MuJoCo world, and Console support the configured mode and task. | Complete nominal motion and continuous unpowered handback for the approved M3.2 limits and final Profile. |
| `quadrupedal_walk` | Quadrupedal Walk | Supply the command-qualified ONNX, manifest, independent joint order, HOME, and root pose. The same loader, world, and Console support the configured mode and task. Record any simulation target-limit derivative separately from its source bytes. | Close the approved limit binding, nominal handback, and end-to-end timing under the final Profile. |
| `bipedal_to_quadrupedal` | Bipedal to Quadrupedal Transition | Configure the forward direction, locked reference, and entry and tracking limits under `tracking.policy.transition`. Bind the verified transition method and terminal posture source. | Qualify the complete transition and the subsequent Quadrupedal Walk using actual feedback from the same world. |
| `quadrupedal_to_bipedal` | Quadrupedal to Bipedal Transition | Configure the reverse direction, locked reference, and entry and tracking limits under `tracking.policy.transition`. Bind the verified transition method and terminal posture source. | Qualify the complete transition and the subsequent Bipedal Walk using actual feedback from the same world. |

Record the source model, deployed model, and manifest SHA-256 values in the
artifact and profile records. Both deployed Walk models carry the command
semantics required by the Rust loader. The loader rejects transition models
at a Walk mode.
Control generates `phase,target_pitch_rad,target_height_m` within each
authorized transition activation.
Use actual feedback from the same world to qualify the source pose between
actions. Startup and model queries establish the deployment identity. Motion
and handback require separate evidence. Use the approved Board Profile on RK3576.

## Stop and read back settlement

Use Ctrl+C or send SIGTERM to stop the simulator. Closing a browser started
by the launcher also ends that session. The launcher stops services in reverse
startup order. In the default runtime it stops Console, then drains Skill
Runtime and Control. If configured, the Realtime relay stops before Skill
Runtime, and the S2 Host stops before Control. A required service that fails
to drain makes the launcher exit with an error. Original requests, unresolved
device receipts, and logs remain in `state_directory`.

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
granted, enabled, and given a target. Each walk or transition runs separately
in that session's world.

During a walk, **Stop** and **X** set all three velocity components to zero.
The run stays active so you can adjust the speed again. A transition runs
once and holds its final posture. Falls leave the robot in the simulated
posture. A lost connection, invalid feedback, or a protection stop follows
the normal Control stop and handback procedure.

To return the robot to this session's initial stand, choose **Cancel skill**
on the original run. Control fences that run's writer and checks that no
newer writer has taken over. It then disables torque, restores and verifies
the initial stand pose in the same world, and confirms handback on the
original numbered release. The physics clock and step count continue.
A protected or already handed-back run can still be cancelled while that
original generation remains eligible. A pending receipt or `Closed(false)`
leaves the return unconfirmed. Use the original request number to read the
outcome.

A new launch creates
a new world and run binding. The existing ledger retains prior Task and Control
results, and a prior grant that still occupies the physical scope blocks new
authorization. A fresh world's initial pose cannot settle the old grant. Use a
separate state directory for a new independent trial. Use the approved M3.2
configuration and actual device feedback for board qualification.
