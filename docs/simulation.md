<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Run the M3.2 simulation

On a Linux x86-64 development host, Onboard runs the Rust control stack against
one MuJoCo 4.0.1 world. The Web Console uses the same Task API as the Board
Runtime. Its Robot 3D Canvas reads immutable pose frames from the simulation
world.

## 安装 Linux 桌面发行包

本节适用于已取得桌面安装包及配套校验清单的用户。安装包包含 `wheelhouse/`。
在 Linux x86-64 主机安装带共享 `libpython` 的
CPython 3.12。发行 Profile 配置了 `browser` 时，还需安装指定的桌面浏览器。
将同一版本的 `mujoco-runtime.tar.gz` 和 `SHA256SUMS` 放在同一目录，再验证安装包。

```sh
awk '$2 == "mujoco-runtime.tar.gz"' SHA256SUMS | sha256sum --check --strict
```

验证成功后，在较短且服务账号可遍历的路径下解包。归档顶层为 `onboard-simulation/`。
例如，先将 `INSTALL_PARENT` 设为已创建的 `/opt/onboard`，再运行以下命令。
启用 Realtime 时，先按下文准备服务账号和凭据。

```sh
tar -xzf mujoco-runtime.tar.gz -C "$INSTALL_PARENT" &&
cd "$INSTALL_PARENT/onboard-simulation" &&
sha256sum --check --strict SHA256SUMS &&
python3.12 -m venv .venv &&
PIP_CONFIG_FILE=/dev/null .venv/bin/python -m pip --isolated install --no-index --find-links wheelhouse \
  --only-binary=:all: --require-hashes \
  -r simulation/mujoco/requirements-linux-x86_64-cp312.txt &&
install -d -m 0711 runtime
```

安装成功后，从 `onboard-simulation/` 启动 launcher。配置了 `services` 的发行包
由宿主的 supervisor 以有效 UID 0 启动。逐轴操作即使关闭语音也使用这套服务身份。
例如，宿主允许使用 `sudo` 时运行：

```sh
sudo -- "$PWD/.venv/bin/python" "$PWD/simulation/launch.py" --profile "$PWD/profile.json"
```

未配置 `services` 的 Profile 可以直接启动：

```sh
.venv/bin/python simulation/launch.py --profile "$PWD/profile.json"
```

保持启动终端开启。launcher 就绪后打印 `Console origin`，直接在本机浏览器
打开这个环回地址。使用现有浏览器时可省略 `browser` 和 `browser_uid`。关闭标签
只离开页面，用启动终端的 Ctrl+C 结束仿真。

Profile 配置了 `browser` 时，launcher 会把同一地址直接打开到可见桌面浏览器。
关闭 launcher 启动的浏览器也会结束本次运行。
打开桌面浏览器时保留桌面会话的 `DISPLAY`、`XAUTHORITY`、`WAYLAND_DISPLAY`
和 `XDG_RUNTIME_DIR`，将 `browser_uid` 设为当前桌面用户。

## 准备宿主和供件

使用带共享 `libpython` 的 CPython 3.12。需要由 Profile 打开桌面浏览器时安装
Chromium。可选 CPU 亲和性需要 util-linux 的 `taskset`。启用 S2 时，使用 S2 Host
构建记录中的 Node 版本，并提供 `systemd-notify`。

从 Robot Control 受保护 main 的 `ci/build_simulation.py` 取得完整 Linux 供件。
`SIM_CONTROL_SUPPLY` 指向保留原结构的供件目录，包含
`bin/onboard-simulation-control`、`bin/build.json`、`control-material.json`、
`simulation/mujoco/`、`wheelhouse/` 和 `SHA256SUMS`。按原始 `SHA256SUMS`
复核所有成员，将 Profile 的 `executables.control` 指向供件中的 ELF。

```sh
SIM_WHEELHOUSE="$SIM_CONTROL_SUPPLY/wheelhouse"
python3.12 -m venv "$SIM_VENV"
"$SIM_VENV/bin/python" -m pip install --no-index --find-links "$SIM_WHEELHOUSE" \
  --only-binary=:all: --require-hashes \
  -r "$SIM_CONTROL_SUPPLY/simulation/mujoco/requirements-linux-x86_64-cp312.txt"
```

提供与 Control SDK 同批的 Linux Skill Runtime、Web Console 和批准后的 Profile。
Profile 锁定所选版本的 ONNX Runtime、策略、清单和 Skill Library。
在 ONNX Runtime 动态库同一载荷目录放入该版本原发行的许可证和第三方声明，
分别以 `ort-license` 和 `ort-notices` 命名，并在 `payload.sha256` 中登记两份摘要。
导出器复用载荷校验，并将原文纳入发行包和整包校验清单。
将有权使用的场景放在仿真载荷的 `scene/` 下。`scene.json` 以相对路径和 SHA-256
记录 URDF、MJCF、执行器参数及引用网格，将该清单的批准摘要写入 Profile。
导出器与启动器使用供件内同一版场景实现。

## 导出 Linux 桌面发行包

在干净的固定 Onboard 检出中，使用上述已锁定的 CPython 环境。将批准的
Profile 和实际制品来源写入发行材料。材料 schema 为 `1`，包含原
`profile_sha256` 和 `executables`。各活动 Linux 制品按 Profile 的键登记，
每条给出 `repository`、`source_commit`、`source_tree` 和 `sha256`。
`control` 直接使用供方的 `control-material.json`，包括原 `build.json` 的摘要
`source_build_record_sha256`。同时登记 `console` 和 `skill`，
启用语音时登记 `realtime_relay`。
发行时按实际入口选定 Profile。使用现有浏览器时省略 `browser`。自动打开桌面时，
填写 Chromium 的绝对路径、`--user-data-dir={profile}` 和可见浏览器参数。
导出时使用 Linux x86-64 CPython 3.12，提供锁定的 wheelhouse。

```sh
"$SIM_VENV/bin/python" simulation/export_release.py \
  --profile "$SIMULATION_PROFILE" --materials "$SIMULATION_RELEASE_MATERIALS" \
  --materials-sha256 "$APPROVED_SIMULATION_RELEASE_MATERIALS_SHA256" \
  --wheelhouse "$SIM_WHEELHOUSE" --output mujoco-runtime.tar.gz
```

归档包括 launcher、`profile.json`、`release.json`、`SHA256SUMS`、锁定的 Python
wheels、Linux 制品、Skill Library 以及已核验的场景和模型。Control 与其
`build.json` 同目录，归档记录构建原件摘要和 Python 版本。安装步骤使用解包根内的
`runtime` 与 `state`。指定宿主绝对路径时，应预置 Profile 需要的目录、宿主程序和可选凭据。

## 启动 Web Console

在发行包的解包根目录执行，使用该包中的 launcher 和供方运行文件。

```sh
"$SIM_VENV/bin/python" simulation/launch.py --profile "$SIMULATION_PROFILE"
```

Use an absolute path to the approved Profile. The launcher verifies and stages
its payload, then publishes the loopback origin. It also opens that origin in the desktop browser when configured.
Select a configured skill in the Console's Motion panel to submit a Task. The Console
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
| `browser` | 可选。从 launcher 输出的本机环回地址直接打开 Console。自动打开桌面浏览器时填写以绝对可执行路径开头的参数数组。`{profile}` 展开为独立浏览器目录，launcher 在最后追加同一环回地址。 |
| `console` | Loopback `port`, HTTP `workers`, and `io_timeout_ms`. A Motion Console needs at least three HTTP workers for regular requests, withdrawal, and device readback. |
| `console.media` | 可选。为本次部署已提供的感知流配置 Console 参数，每个选项及其参数组成一个字符串数组。主图用 `--camera-preview`，左右触觉图分别用 `--tactile-preview`，压力及接触用 `--tactile-state`，电极显示名用 `--tactile-electrode`。套接字使用 Console 进程可访问的绝对路径。参数顺序和单位见 [Console 说明](../apps/README.md)。 |
| `services` | Supply `control_uid`, `console_uid`, and the shared `service_gid` for joint control or Realtime. Set a distinct non-root `browser_uid` when this Profile starts a desktop browser with separate service identities. Run the supervising launcher with effective UID 0 when using separate identities. |
| `payload` | Source `directory` and `sha256` map keyed by relative member path. Include the approved digest for `scene/scene.json`. The scene manifest inventories its own assets. Each configured model, manifest, and transition reference is referenced under `payload/`. |
| `control`, `control_source` | Versioned Control config and Skill Runtime source `identity` and `generation`. The config binds the frozen scene and digest, axes and limits, clock budgets, receipt capacity, and stopped-velocity criterion. `control.device.policy_setup` binds ONNX Runtime and the `same_step` attitude source. |
| `skill`, `motion_actions` | Skill Runtime managed Profile v5 and a list of Console actions with `contract_id`, `version`, and `goal`. The action, its single direct Skill entry, and the Control mode share the same ID. Give Walk methods velocity targets and transition methods exactly one Boolean `true` target. For each motion entry, supply its report-bound `evidence` as a locked path under `payload/`. The launcher consumes that input before passing the remaining configuration to Skill Runtime. The Skill readback concurrency plus two execution and settlement connections must fit the Control Skill endpoint. |
| `scene` | Required path `payload/scene/scene.json`. |
| `initial_pose` | Required relative path to a frozen pose under `payload/` with a matching SHA-256 in the payload inventory. Assign one initial pose to the world. |
| `motion` | `machine`, `reference_frame`, `reference_point`, `calibration_version`, and `max_age_ms` for original motion evidence. For transition actions, `transition_ground_geom` names the fixed scene plane used to measure the height of the floating base origin. |
| `s2_host` | Required for configured S2 methods. `entry` names a locked `payload/` member. `settings` follow S2 Host schema 1 and include the frame limit, authority module, and credential file. |
| `control_observation` | Required for configured Skill Runtime joint observations. Supply the Robot Control permit's `capacity` and `check_period`. |
| `operator_joint` | 可选。启用 Console 的逐轴控制。逐轴控制使用 `services.console_uid`，语音可独立配置。填写共用的 `idle_ms`、独立的 `source`、只读 `observation`、无 tracking 的 `joint` 模式 `mode`，以及锁定在 `payload/` 中的头部执行器配置 `head_axes`。 |

启用逐轴控制后，Console 可选同一 Fleet 的 26 个轴。机身关节和头部 Yaw、Pitch、Roll
使用相同的单轴申请、目标位置、反馈和原号交还。四个 locomotion policy 仍绑定场景
`joint_order` 中的原 23 个机身轴。头轴名称和链条顺序由场景的 `gimbal_joints`
声明。锁定的 `head_axes` 文件包含 `schema_version: 1` 和 `pitch`、`yaw`、`roll`，
每个轴定义 `home_rad`、`range_rad`、`max_speed_rad_s`、`max_torque_nm`、
`kp_nm_per_rad`、`kd_nm_s_per_rad` 以及模拟机构的被动回中刚度
`centering_stiffness_nm_per_rad` 和被动阻尼 `passive_damping_nm_s_per_rad`。
停机后，MuJoCo 继续计算被动响应，Robot Control 依据实测速度和扭矩状态确认已交还。

装配 Linux 发行包时，从固定 Onboard 提交复制同一份
[`head-actuators-with-passive.json`](../simulation/inputs/head-actuators-with-passive.json)
到 `payload/gimbal/head-actuators-with-passive.json`，将其 SHA-256 写入各起姿
Profile 的 `payload.sha256`，并以这一载荷路径填写 `operator_joint.head_axes`。
头轴文件变更会更新校准与运动保护摘要。按各起姿的实际输入重新采集并绑定资格后，
使用正常导出入口生成发行包。

`control.hardware.scenario` can select actuator settings, `support_geoms`,
`self_collision`, and `actuation_delay_steps`. The frozen scene supplies the
robot geometry, identified actuator parameters, and the physics grid. Delay is
in physics substeps and may be at most one Control period. Motion evidence
binds the scene digest, initial pose digest, selected scenario,
and any configured transition ground geometry. Each
Control mode reports the exact digest of its own loaded model.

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

有时限的仿真证据绑定该次安装所选的单项技能及批准目标。启动器通过资格核验后，
才在生成的 Skill Runtime 配置中启用 `bounded_simulation`，并在启动服务前校验该配置。
操作台待机不消耗动作预算。
有限任务仍由 Skill Runtime 在本次任务准入时应用 `skill.limits.task_window_ms`。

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

| Skill ID | Display name | Configuration and current wiring | Open qualification |
| --- | --- | --- | --- |
| `bipedal_walk` | Bipedal Walk | Supply the command-qualified ONNX, manifest, and matching one-step task binding. The policy derivative records the source model's HOME as the explicit action offset while preserving its graph. The Rust Walk loader, MuJoCo world, and Console support the configured mode and task. | Complete nominal motion and continuous unpowered handback for the approved M3.2 limits and final Profile. |
| `quadrupedal_walk` | Quadrupedal Walk | Supply the command-qualified ONNX, manifest, independent joint order, HOME, and root pose. The same loader, world, and Console support the configured mode and task. Record any simulation target-limit derivative separately from its source bytes. | Close the approved limit binding, nominal handback, and end-to-end timing under the final Profile. |
| `bipedal_to_quadrupedal` | Bipedal to Quadrupedal Transition | Configure the direction, locked reference, and entry and tracking limits under `tracking.policy.transition`. Checkpoint 449 samples the forward phase from the shared body reference. Bind the verified transition method and terminal posture source. | Qualify the complete transition and the subsequent Quadrupedal Walk using actual feedback from the same world. |
| `quadrupedal_to_bipedal` | Quadrupedal to Bipedal Transition | Configure the direction, locked reference, and entry and tracking limits under `tracking.policy.transition`. Checkpoint 400 uses the reverse phase and interpolates the two measured endpoint poses. Bind the verified transition method and terminal posture source. | Qualify the complete transition and the subsequent Bipedal Walk using actual feedback from the same world. |

Supply the four ONNX models, their manifests and the shared transition reference
for the selected Profile. These assets are distributed separately from the Onboard source.
Record exact approved policy, derived policy, and manifest digests in the
artifact and Profile records. Both Walk derivatives add the command semantics
for the Rust loader. The loader rejects transition originals at a Walk mode.
Control generates `phase,target_pitch_rad,target_height_m` within each
authorized transition activation.
Use actual feedback from the same world to qualify the source pose between
actions. Startup and model queries establish the deployment identity. Motion
and handback require separate evidence. Use the approved Board Profile on RK3576.

## Stop and read back settlement

Send SIGINT or SIGTERM to the launcher. Closing a browser process started by the launcher also ends that run. It stops the
Console and the configured Realtime relay before draining Skill Runtime. It then
stops the configured S2 Host and drains Control. The launcher exits
with failure when a required service cannot drain within the configured bound.
It retains the original requests, unresolved device receipts, and logs in
`state_directory`.

During a Walk slot, the device write, physics steps, and feedback sampling
share the original Control deadline. Joint feedback and inertial feedback are
from one step. The Console reads the latest immutable pose frame without
taking the physics lock. A preview failure does not complete or cancel
an already admitted Task.

Console 的机身观测与 26 个关节角使用同一个 `sampled_at_ns`。
`angular_velocity_rad_s` 给出基座局部 XYZ 角速度，单位为 rad/s。
`projected_gravity` 给出同一坐标系中的单位重力方向。

有限 Walk 计划包含零速阶段。手动选轴、拖动、松手和释放期间，支架在安装的
`initial_pose` 位置和朝向承托基座，关节继续接受实际物理求解。步态取得机身关节
控制、完成使能并锁存目标后，第一个获准的物理步才脱架。每个步态或转姿独立
启动，并在本次仿真的同一世界中执行。

Walk 的 **Stop** 和 **X** 将当前 Run 的三项速度归零并保持支撑，随后可继续
调速。转姿执行一次，到位后保持。

跌倒后保留世界里的实际姿态。断链、反馈失效和保护停止继续按原 Control 合同
禁扭、采样停稳与交还。只有操作者对原 Skill 选择 **Cancel skill** 才请求回到
已安装支撑位置。该操作也适用于已保护停止或已交还的原 Skill。仿真按同一世界、
同代已确认交还和设备锁下无新写者执行回架，物理时间和步号连续。交还待确认或
`Closed(false)` 时保留现场。动作结果和保护失败按原号查回。

A new launch creates
a new world and run binding. The existing ledger retains prior Task and Control
results, and a prior grant that still occupies the physical scope blocks new
authorization. A fresh world's initial pose cannot settle the old grant. Use a
separate state directory for a new independent trial. Use the approved M3.2
configuration and actual device feedback for board qualification.
