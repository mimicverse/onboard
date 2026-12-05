<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Assemble and install Board Runtime

To install Board Runtime, you need an approved RK3576 board profile and the matching ARM64 service binaries. The board exposes the same Task API and Web Console as the simulator. Its device configuration and motion approvals are specific to the board.

1. [Match the inputs to the profile](#locked-inputs-and-profile) and [install the sealed release](#install-from-the-release-files).
2. [Launch the installed services](#launch-a-verified-installation) on the board.
3. [Replay the installation checks](#replay-the-installed-board-runtime) on a development host.

For Linux simulation, check [Onboard releases](https://github.com/mimicverse/onboard/releases/latest) for available files.

Build the ARM64 installer with the locked Rust toolchain and a linker for the selected glibc 2.34 ARM64 sysroot. The build checks the Board Runtime ABI before staging. You can assemble on a development host using the same source revision. Stage the approved Board Control executables and selected providers before running the command.

```sh
assembler_inputs=$(mktemp -d)
python3 build/archives.py prepare Cargo.lock "$assembler_inputs"
cargo --config "$assembler_inputs/cargo.toml" build --release --locked --offline
build/installer-arm64.sh "$ARM64_RELEASE_LINKER" installer-build
cp installer-build/onboard artifacts/onboard
target/release/onboard assemble \
  --lock locked-inputs.json --inputs artifacts --sdk-inputs sdk-artifacts \
  --build-records approved-build-records.json --build-records-sha256 "$APPROVED_BUILD_RECORDS_SHA256" \
  --output release
```

Fleet Control validates the selected inputs and their evidence. The installer itself has no SDK inputs, so its build record contains an empty `sdk_inputs` list.

## Supply the Board Control executables

Use `robot-control` and `gimbal-control` for Linux AArch64 from the same pinned Robot Control `main` commit. Place both executables in `--inputs`. Pass the approved build records and their digest with `--build-records` and `--build-records-sha256`.

Each record needs `repository`, `source_commit`, `source_tree`, `version`, `contract_version`, `platform`, `sha256`, `evidence_sha256` and `sdk_inputs`. Set `role` to the locked artifact ID (`robot-control` or `gimbal-control`) and `contract_version` to `1`. Both executables share a commit, tree and version. Each has its own digest.

Both executables use the Board Runtime's locked Hardware Interface and
Robot Control SDK archives. `robot-control` also uses the matching Skill
SDK and Task API. Select the native `control-v2` configuration in the Board
Runtime profile. The body and gimbal services each read their own
`hardware` settings through their normal entry point. Use `check-config`
to verify them and retain the supplier's dependency graph and evidence
for each role.

For an installed `gimbal-control` provider, select file configuration in the
profile. Supply the USB endpoint, baud rate, VID, PID, serial, watchdog,
adoption bound, acknowledgment wait, and `receipt_capacity` in `hardware`.
Reserve capacity for at least one motion receipt and one ordinary STOP receipt.
Configure the gimbal resource, calibration, and service budgets under the
managed host's gimbal mode scope. Give
the G474 service its own binding, sockets, runtime directory, and persistent
ledger directory. Use the installed `onboard exec` entry under the service
manager. G474 validates USB identity at startup and acquires the device
session on authorization.

## Seal the Board and simulation release

Use `python3 build/release_assets.py seal` with the Board and simulation
archives and their replay evidence. Pass the same approved Board schema 2
records and SHA-256 used by `onboard assemble` as `--build-records` and
`--build-records-sha256`. Pass the approved simulation export materials and
SHA-256 as `--simulation-materials` and `--simulation-materials-sha256`.
Use `--hwi-manifest` and `--hwi-manifest-sha256` for HWI executables. The HWI
manifest pins the released provider bytes, and the Board records retain the
original provider build evidence SHA-256.

## Install from the release files

Start with the trusted external `release.json`, the matching `board-runtime.tar` and the approved board profile. Read the expected archive digest from `archive_sha256` and the installer digest from the `onboard` artifact's `build.sha256`. Verify the archive first and the extracted installer before executing it.

```sh
set -eu
archive=release/board-runtime.tar
printf '%s  %s\n' "$APPROVED_ARCHIVE_SHA256" "$archive" | sha256sum --check
bootstrap=$(mktemp -d)
tar -xOf "$archive" onboard > "$bootstrap/onboard"
printf '%s  %s\n' "$APPROVED_INSTALLER_SHA256" "$bootstrap/onboard" | sha256sum --check
chmod 700 "$bootstrap/onboard"
"$bootstrap/onboard" install --manifest release/release.json \
  --archive "$archive" --profile "$APPROVED_PROFILE" --destination "$BOARD_INSTALL"
"$BOARD_INSTALL/payload/onboard" inspect --installation "$BOARD_INSTALL"
```

Installation, inspection, and provider launch require ARM64 Linux. Assembly
and installation verify the architecture of every ELF member. Executable
script members require an absolute interpreter available on the board.

### Linux runtime requirements

The ARM64 installer uses `/lib/ld-linux-aarch64.so.1`, glibc 2.34 or later,
and `libgcc_s.so.1`. Verify installed providers against the selected board
rootfs, including versioned imports and runtime-loaded libraries. The highest
versioned GLIBC import sets the reported minimum, including weak imports.

```sh
readelf --program-headers --dynamic --version-info --wide onboard
```

## Locked inputs and profile

### Select artifacts and SDKs

The schema 7 assembly lock supplies a release version, a robot identity, and
`board_runtime.artifacts` in archive order. Each artifact entry supplies `id`,
`build` (its SHA-256), `executable`, and `config_version`. Stage each build input
at `artifacts/<artifact-id>`. An optional `path` sets the relative archive and
installed payload path. An entry without `path` uses its ID as its filename.
Paths cannot escape the payload, repeat another path, or treat a file as a
directory. Configuration assets and launch arguments select files by ID.
Include the ARM64 ELF artifact `onboard` from `mimicverse/onboard` with build
contract `onboard-release-v8`.

The lock's `sdks` object pins `hardware_interface`, `robot_control`,
`skill_execution`. Each layer lists its SDK components.
Each component supplies `asset` (its filename) and `build` (its SHA-256).
Skill Execution supplies both the standalone Task API and the full Skill SDK.
Supply the SDK files under
`sdk-artifacts/<layer>/<asset>`, with hyphens in the layer directory names.
Use the SDK archives selected by the assembly lock. Verify their digests against the SDK pins reported by the installation.

Collect build records from the fixed provider outputs and verify them against
the original build evidence. Pass the approved records file and its
independently approved SHA-256 to assembly. The schema 2 file has
`schema_version` and a `records` array. Each record supplies `sha256`,
`repository`, `source_commit`, `version`, `contract_version`, `platform`
(or `null` for a platform-independent file), `evidence_sha256` (the original
build evidence digest), and `sdk_inputs` (the SHA-256 of each direct SDK
input). The standalone Task API is a same-layer input to the full Skill
SDK.

Build the three board applications with the
[board application build entry](../apps/README.md) from the same clean
Onboard commit as the installer. Each application must be an ARM64 ELF.

The Console record pins the Hardware Interface SDK, the Robot Control SDK,
and both archives from the matching Skill Execution pair. The Recorder record
pins the Hardware Interface and Robot Control SDK archives. The Task CLI
record pins the matching Skill Execution pair. Use the
schema 2 build records emitted with the actual ARM64 executables.

Assembly resolves every selector against the approved records and rejects
records without a selector. It checks each provider dependency against a
selected component in the same or preceding layer and rejects a cycle between
SDK components. Managed Skill Runtime artifacts come from Skill Execution and
declare only the digest of the single Robot Control SDK pin.

Board `robot-control` and `gimbal-control` use separate role records from
the same Robot Control release. Their `sdk_inputs` pin the same Hardware
Interface and Robot Control SDK archives. `robot-control` also pins the
matching Skill SDK and Task API for read-only motion qualification. Use
the same Robot Control SDK when selecting the Skill Runtime handoff.

The external `release.json` carries the
resolved build records, the approved records file SHA-256, and the Board
Runtime archive SHA-256. Assembly checks SDK and payload bytes and computes
the digest as it writes the archive. Installation verifies the archive
and stages its payload in one read before publishing the complete image.
The same fixed inputs reproduce the manifest and archive. Install and inspect
report the build records file SHA-256 and the resolved supply pins.

Approved build records identify the HWI providers' wire protocols and
configuration versions. Camera uses `ONBCAM01` with `hwi-camera-config-v1`,
tactile uses `ONBTAC01` with `hwi-tactile-config-v2`, and body attitude uses
`onboard-body-attitude-v2` with `hwi-attitude-config-v3`. Register each
artifact once in the release. Select camera and tactile instances in the
profile's `media` and the attitude provider in `inputs`. The installer
validates the selected arguments before publishing the installation.

The attitude provider build record pins the matching Hardware Interface
SDK digest.

The Board Runtime release records software provenance. Hardware acceptance
records the exact installed firmware and its pairing with this software
release separately. Follow the firmware providers' installation and readback
instructions for physical deployment.

### Resolve the board profile

Supply the installer with a schema 7 profile. Select the artifact ID and configuration version for each provider in `inputs`. Use the entry appropriate to each provider:

| Provider | Profile entry and launch |
| --- | --- |
| Command-line provider | Set `config` to `null` and supply its startup `arguments`. |
| Camera or Tactile | Define each instance in `media`. Its ID must be unique across artifacts and instances. Select the executable with `artifact` and supply the full argument list. Start it by instance ID with `onboard exec --artifact`. |
| File-configured provider | Set `config_entry` in the assembly lock to `"native"` or a packaged entry such as `{"artifact": "s2-host-entry"}`. Supply `config.settings` and `config.assets`; omit `arguments`. The installer resolves assets and writes `config/<artifact-id>.json`. The launcher uses `serve --config` with the verified file. Relative settings paths resolve from the installation root. |
| Skill Runtime with device access | Set `service_uid` and run the service under that UID. The installer compares its connection demand with the dedicated Control socket and passes the UID and device selections to Control for authorization. History-only connections require capacity but select no device for dispatch. |

Use the same media argument values for cold checks and service startup. Each provider configuration check has a 30-second limit. The installer terminates the check's process group before collecting the result. A timeout fails installation and removes the staged image.

### Bind motion and skill inputs

For a profile with motion enabled, set `motion_scene` to the approved scene’s artifact ID. Include the released Skill Library, each enabled entry’s verification report and the evidence file named by its `test_evidence_sha256`.

Before publishing, the installer calls `robot-control check-motion-evidence`. It checks the installed Skill Runtime, Control SDK, method and binding, Fleet policy assets and tracking grid, and the resolved observation basis against the approval. The approval also binds the Fleet Control build target, artifact SHA-256 and loaded configuration’s `motion_protection_sha256`. That protection digest covers Control and hardware limits, policy mapping, locomotion bounds and the loaded ONNX Runtime digest. It excludes host paths, run identities and receipt capacity.

The method must dispatch through the selected Fleet endpoint. Allow enough receipts for one complete approved plan and its preceding `HoldAndEnable`. Before each plan, Fleet checks remaining capacity in the live ledger. Skill Runtime and Fleet must share the current run binding. The evidence retains the binding from verification.

Use the fixture’s scene and approvals for software checks. For deployment, use the approved M3.2 scene, observation calibration and matching evidence. To replace an enabled motion policy, approve a new installation with matching evidence.

The M3.2 locomotion profile uses these Skill IDs:
`bipedal_walk`, `quadrupedal_walk`, `bipedal_to_quadrupedal`, and
`quadrupedal_to_bipedal`. Use the corresponding approved Library, entry
artifacts, reports, evidence, models, and scene in the Release Lock.
Keep the observation and S2 choice fixtures, test-only motion assets, and
their software replay Profiles in the software acceptance inputs.

When a Skill Runtime selects S2 methods, configure the corresponding S2 Host
in the same profile. Project the same socket path and frame limit into both
providers and derive the Host's release digest from the approved Skill Library
asset. The installer checks both providers' effective configuration reports
before publishing. Identical method selections can share a Host. Each Host
socket must have one provider and match an enabled method. The Host still
verifies the release identity on each request.

An asset's `field` is an array of object keys and zero-based array indices.
A nested binding such as
`["control", "modes", 0, "tracking", "policy", "model"]` requires the parent
objects and array element to exist in `settings`. Omit a destination object
field from `settings`. For an array destination, place `null` at the exact
index, such as `["control", "sources", 0, "modes", 1]`. The installer rejects duplicate destinations, unknown
artifact IDs, and paths with missing parents or invalid indices.

Put a value shared by providers in the profile's top-level `values` object.
A value is a string, a nonnegative integer, or the SHA-256 of an asset at an
existing approved binding such as
`{"sha256_of":{"provider":"skill-runtime","field":["library","manifest"]}}`.
Select a shared value in `arguments` using `{"value":"recorder_socket"}`.
For a file destination, add a record such as
`{"field":["library","sha256"],"value":"library_digest"}` to `config.values`.
These records use the same field paths as `config.assets`. The installer
rejects unused or unknown names, missing asset bindings, and settings that also declare
the projected field. Values keep their types in configuration files and
become individual text arguments for providers that use argv.

Use `skill-runtime-profile-v5` for the managed Skill Runtime. Its
`schema_version` is 5. Project the approved Library manifest, each enabled
entry's artifact and verification report, and the manifest SHA-256. Set
`limits.max_api_connections` to the approved number
of concurrent ordinary Task and Skill API streams. This capacity is separate
from the Control endpoint used for device readback.

A device-enabled Skill Runtime selects the installed Board Control Skill
socket in its effective profile. Its readback concurrency plus one execution
connection and one settlement connection must fit the selected endpoint's
configured connection limit. When multiple installed Skill Runtimes use the
same endpoint, their connection requirements count toward that same limit.

### Control modes and tracking policies

Declare each permitted mode in its Control source's `modes` list. Control verifies the requested resources against both the installed fleet and the source's permissions.

| Mode | Scope and configuration |
| --- | --- |
| Whole fleet, Walk or teaching playback | Use `"fleet"`. Supply the tracking policy and budgets for the selected tracking mode. |
| Single joint | Use `"joint"`. Discrete modes omit `tracking`. |
| Teaching capture | Use a `teaching` scope with explicit `period` and `read_budget`. Omit `tracking`. |

#### Walk

Set `control.device.policy_setup` once for a Fleet process that runs Walk.
Bind its `runtime` field to the matching ONNX Runtime library. Its `attitude`
configures the absolute `socket` and `provider_uid` of the board-local source.
Set `gravity_norm_tolerance` in the same process setup. Start that source
first, with a socket directory accessible to Control and owned by the source.

On RK3576, register `onboard-attitude-provider` from the pinned HWI Linux
AArch64 build and its build record. It uses `onboard-body-attitude-v2` and
`hwi-attitude-config-v3`. Add it to the profile's `inputs` with `config: null`.
Use the HWI CLI's `arguments` pairs for both IIO paths, I²C identities, axis
mapping, sample rates, mount rotations, gyro biases, and timing. Use
`--sample-age-ms` to limit observation age and `--sample-skew-ms` to limit
skew between the two sensors. Use `--read-budget-ms` for the read deadline.
Set calibration and timing limits from measurements on the target board.

The installer gets the socket and provider UID from Fleet's
`control.device.policy_setup.attitude` and the reader UID from the Fleet
input's `service_uid`. When G474 uses body attitude, reference the same socket
and provider UID in `hardware.body.attitude` through the profile's `values`.
Give the G474 input a different `service_uid`.

The installer derives one
listener address and two authorized readers from those configurations.
It checks the service's effective UID at startup. Leave the subcommand,
`--socket`, and `--reader-uid` out of the supplied argument list.

Installation runs `check-config`. Startup uses the same arguments through
`onboard exec` to run `serve`. Select only the provider instances used on
the target board.

For the attitude provider input, use the target profile's approved positive
decimal strings for `bmi088_iio.accel_scale`, `bmi088_iio.gyro_scale`, and
`bmi088_iio.trigger_hz`. Preparation reads both IIO paths, decimal I²C bus
and address, and sample rate from the same provider arguments. The root
filesystem provides `/usr/lib/mimic/prepare-bmi088-iio`. The boot image and
modules provide `iio-trig-hrtimer` and both `conversion_capture` endpoints.

Add the provider and Fleet to the system `policy_services.units`. Order the
provider after the required devices and `sys-kernel-config.mount`. Add the
provider to Fleet's `Wants=` and `After=`. If G474 reads body attitude, do the
same for its unit.

Use `SupplementaryGroups=onboard-attitude-readers` for
each reader. The provider creates the socket in this group and checks the
peer UID against `--reader-uid` on each connection. Group members can
traverse the directory and connect to the socket.

Give the provider an
account with access to both IIO devices, a dedicated `RuntimeDirectory`,
`RuntimeDirectoryPreserve=no`, and `KillMode=control-group`. Use the same
installed launcher and activation path for both commands. Substitute the
deployment's paths and accounts in the example.

```ini
[Unit]
Requires=sys-kernel-config.mount
After=sys-kernel-config.mount

[Service]
Type=exec
User=onboard-attitude
Group=onboard-attitude-readers
UMask=0007
RuntimeDirectory=onboard-attitude
RuntimeDirectoryMode=0750
RuntimeDirectoryPreserve=no
KillMode=control-group
ExecStartPre=+/opt/onboard/onboard exec --activation /var/lib/onboard/activation.json --artifact onboard-attitude-provider --prepare-attitude
ExecStart=/opt/onboard/onboard exec --activation /var/lib/onboard/activation.json --artifact onboard-attitude-provider
```

`ExecStartPre` loads the kernel modules as root, then runs the root
filesystem preparation command. It checks both I²C identities, sets and
reads back the ranges and sample rates, and enables XYZ scanning, the
shared trigger, and both buffers. A failed step prevents the provider
from starting. The provider reads sample intervals from
`conversion_capture`. Fleet accepts only v2 observations from the same
boot and time namespace.

On normal startup, Fleet authenticates the connection within its startup
deadline. The runtime checks fresh attitude data from that connection
before listening or announcing readiness. A `null` frame means alignment
is still in progress. Before opening task admission and when confirming
the selected installation, the deployment command automatically queries
each configured attitude reader with `status --config`. It confirms the
installation only when Fleet and any configured G474 reader report
`body_feedback_available: true` in the same probe round. The command may
retry within the probe deadline. Each subprocess uses the remaining time,
and confirmation fails when that time expires.

If the provider disconnects, Fleet withdraws the observation. A
settlement-only startup can still drain the original ledger with admission
closed when the provider is absent. Drain Fleet and any configured G474
service before stopping the provider. Restart through the same entry
point and wait for alignment again. Both IIO buffers remain enabled
after the provider exits. Before an upgrade stops the old services, it
checks that the two devices, ranges, sample rates, and trigger frequency
match between installations. Different settings prevent the upgrade.

Each Walk mode supplies its own tracking budgets, joint mapping, velocity
limits, inference threads, observation age and span, and submission budget.
Bind its `model` and `manifest` fields to the approved ONNX model and
published model manifest. Launch through `onboard exec` to verify payload
members, their digests, and the resolved profile. Walk opens the configured
library and attitude connection once per Fleet process and creates a model
session per mode. The read-only policy check loads the selected model and
validates the joint layout without opening the attitude source or Fleet.

The velocity Walk modes for M3.2 are Bipedal Walk (`bipedal_walk`) and
Quadrupedal Walk (`quadrupedal_walk`). Give each mode its own model, manifest,
joint projection and velocity bounds. Qualify the selected Board Profile
against the actual device mapping and calibration before enabling motion.
Bipedal to Quadrupedal Transition (`bipedal_to_quadrupedal`) and Quadrupedal to
Bipedal Transition (`quadrupedal_to_bipedal`) require transition command and
posture bindings. They cannot be installed as velocity Walk policies. See the
[motion function matrix](simulation.md#m32-motion-functions) for the current
inputs and qualification boundaries.

**Feedback identity and sample age.** Board Control verifies the Unix peer UID. The `onboard-body-attitude-v2`
provider sends a little-endian `u32` length followed by at most 512 bytes of
UTF-8 JSON. Valid frames contain `version: 2`, `boot_id`, `time_namespace`,
a nonzero `source_generation`, `first_observed_ns`, `last_observed_ns`,
`orientation_wxyz`, `angular_velocity_rad_per_s`, and `projected_gravity`.
The timestamps describe the `CLOCK_MONOTONIC` conversion interval in the
same boot and time namespace. Angular velocity and projected gravity use
the configured body frame.

The provider aligns samples and estimates
attitude. Fleet consumes the time interval and the two vectors.

`null` or a disconnect withdraws the observation immediately. Drain
Control and reconnect through the managed startup entry point. Input I/O
runs outside the control period. Isolated software replay uses the same
v2 observation contract.

#### Teaching playback

For playback, use a `"fleet"` scope and select the packaged Teaching policy
with `tracking.policy.teaching` and the mode's `tracking` budgets. The `teaching`
object supplies a `submission_budget` and a `joints` map keyed by the fleet
joint names. Each name appears exactly once and supplies explicit
`max_velocity_rad_per_s` and `max_tracking_error_rad` from the approved
profile. Set the mode and list it for the authorized source in the same profile.

Submit timed waypoints through Robot Control's authorized `Playback` request.
Robot Control validates the joint bounds, admits and retimes the trajectory,
and owns slot outcomes and handback. The linked Teaching policy evaluates the
timed reference. The client supplies the trajectory through the request.

Installation publishes a new directory atomically on Linux. Its parent must
exist and the destination must be absent. After interruption, retry the same
command if the destination is absent. The installer stages work in a private
sibling directory, which can remain after a forced exit. Use `inspect` to
verify a published directory and read its package, manifest, profile, artifact
and effective configuration identities.

## Launch a verified installation

Use `onboard exec` as the service manager's entry point for a packaged
provider. Pin the published manifest SHA-256 and approved profile SHA-256 in the service definition. Configure its installation as
read-only for the service. Put writable provider state in its designated
state or runtime directory.

```sh
"$BOARD_INSTALL/payload/onboard" exec --installation "$BOARD_INSTALL" \
  --manifest-sha256 "$APPROVED_MANIFEST_SHA256" \
  --profile-sha256 "$APPROVED_PROFILE_SHA256" \
  --artifact skill-runtime
```

When service units share an installation selection, their `onboard exec`
commands can use `--activation <path>` in place of the installation,
manifest pin, and profile pin options. The activation file is a regular JSON
file with `schema_version` 1, an absolute `installation` path,
`manifest_sha256`, and `profile_sha256`. Keep it in a directory writable
only by the deployment owner. Publish the installation and both pins
together with an atomic file replacement. Each launch reads the complete
file once and applies the same digest and provider checks.

The launcher checks the approved digests before reading
the installed payload. It verifies the installed payload and configuration
before replacing itself with the named executable. A command-line provider
receives its startup arguments from the verified profile. Use an argument such as
`{"artifact": "control-model"}` for a path to another installed
artifact.

The launcher passes its absolute installed path. Use literal
arguments for provider-specific values and a profile value reference for a
socket address shared with another provider.
An artifact without a configuration version accepts arguments after `--`.

For a notifying provider, use `Type=notify` and
`NotifyAccess=main` so the service manager receives readiness from the
provider process. Device ownership, readiness, and handoff are provider
responsibilities.

After installing and inspecting the release, run the Task CLI from the
read-only installation directory as a principal authorized for the Task
socket. The example uses the default artifact path. If the manifest assigns
`onboard-task` a different path, use that path under `payload/`.

```sh
"$BOARD_INSTALL/payload/onboard-task" "$TASK_SOCKET" "$TASK_IO_TIMEOUT_MS" preflight 0
```

The service test uses an active systemd user manager to exercise the installed
entry with two explicit profiles, provider readiness, a duplicate launch,
normal termination, and an abnormal provider exit.

### Deploy an external Walk policy

On the board, run the installed launcher as the authorized deployment owner:

```sh
onboard policy deploy ./export --target lab-board --mode walk
```

The export directory contains `model.onnx` and `manifest.json`. Configure
`ONBOARD_POLICY_TARGET_DIRECTORY` with an absolute, owner-managed directory.
Each named target file, such as `lab-board.json`, has `schema_version` 3 and
specifies the existing absolute `activation` file and the absolute
`installations` directory.

In the approved Profile, set `policy_services.manager` to `system` or
`user` and map each configured Fleet Control or Skill Runtime artifact ID to
its persistent systemd service name in `policy_services.units`. A Control-only
profile maps only `robot-control`. Each unit must launch the approved Onboard
executable directly with `exec --activation <path> --artifact <id>` and use the
target's activation file. Reload the manager after changing a unit definition.
Deployment verifies each bound unit before changing the selection. Activation
launches verify the calling process's systemd unit against the same Profile.
Use installed manifest and profile pins for board services outside the target.

The activation closes both policy service launch entries before it stops Skill
or drains Fleet Control. It records the confirmed drain before stopping Control.
Rollback closes the failed selection before checking whether its Control has
stopped.

The selected Control can start during validation. Skill can start
after Control confirms the installed policy identity and the activation is
committed.

If a stopped Control may have run without a confirmed drain,
deployment reopens that selection on its existing ledger in settlement-only
mode. Control closes admission before it reports ready, while original receipt
queries and management drain remain available. Repeat the mode, model and
manifest of an interrupted deployment to resume its recorded stage using the
same service unit.

Set `probe_timeout_seconds` to the local provider command deadline in seconds.
It bounds the deployment's read-only qualification and preflight checks as
well as its live queries. Control can start from a qualified pending selection
under its systemd startup deadline. Skill Runtime starts from the confirmed
selection after the Control readiness and model identity checks.
Set `supervisor_user` and `operator_user` to the existing Linux accounts when
the deployment owner must call the management and QueryMode endpoints under
different identities. An omitted account uses the deployment owner's
identity. Authorize each account through the profile's existing provider
permissions.

#### Qualify the replacement

The deployment reads the selected binding, mode and pinned asset paths from
the installed Control provider. It uses that provider's read-only
`query-mode` to confirm the loaded model under the approved operator account.
Before changing either digest, it runs the installed Skill Runtime's
read-only `check-config` against the same resolved
configuration and verification material used at startup.

An enabled motion
entry bound to the selected mode blocks replacement. This covers Walk and
posture transitions. Approve a new installation with matching Skill
verification to change an approved motion policy. A failed qualification
stops the change.

#### Stage and activate the policy

When qualification permits replacement, the Control loader
qualifies the export before services are stopped. The probe stages the imported
model and manifest with the pinned ONNX Runtime library reported by Control.
The archive reads the remaining assets directly from the verified installation.
Each imported asset has an explicit data role and a digest of its preflight
receipt. Its record does not require a Git provenance claim.

The new
installation reuses the pinned Board Runtime executables and retains the
previously approved assets for providers that reference their installed paths.
The original selection remains available until Control confirms drain and
handback. During activation, the same selection file retains the previous
installation pins until the candidate passes live readback. The confirmed
selection is persisted before starting the configured Skill unit. Running
the command again reconciles an interrupted selection.

Before starting a
provider from a pending selection, the launcher verifies the installed
bytes and repeats the same `check-config` qualification. A failed Control
startup rolls back after systemd confirms the candidate has stopped. A
running candidate that needs reconciliation keeps its selection and any
newly admitted work.

On success the command reports the activated install and
the model digest read from the live Control provider in Standby. Repeating a
successful deployment of the same bytes reads back that installation.

## Run the board Web Console

Include the ARM64 Application `onboard-console`, `onboard-recorder` and
`onboard-task` artifacts and the approved Robot 3D assets in the Board Runtime
lock. Retain their actual build records and SDK inputs.

Give the Console its own systemd
service and service account. Give Recorder its own service and account.
Start Recorder after its observation provider. Start the Console once its
required socket providers are available.

For each application use
`Type=exec` and the same verified installation selection as the other board
services. Use the shared activation file in both service commands. The Task CLI
runs on demand. An installer copies the Recorder executable into the package
payload. The Recorder service runs when it is configured and started.

```sh
"$BOARD_INSTALL/payload/onboard" exec --activation "$ACTIVATION" --artifact onboard-recorder
"$BOARD_INSTALL/payload/onboard" exec --activation "$ACTIVATION" --artifact onboard-console
```

In the profile, give `onboard-recorder` the version `recorder-service-v1`.
After `serve`, pass the absolute Recorder control socket, absolute durable
archive directory, absolute Robot Control observation socket, authorized
Console UID, I/O timeout in milliseconds, and Playback input byte limit, in
that order. Create the archive directory before startup and give Recorder
write access. Authorize the Recorder account on the observation socket and
allow the Console account to connect to the Recorder control socket. Use the
same profile value for that socket and the Console's `--recorder-control`
argument.

Set the board's approved HTTP address and port, Application lane port range,
and absolute Task, Control, observation, Camera, Tactile and Recorder socket
references in the same profile. Select the Robot 3D manifest by artifact ID.
The Console and Recorder connect directly to their declared Control and
observation sockets. Declare each independent Control scope
with the binding and mode of its providing service. The Console account uses
only the IPC groups and peer permissions approved for those sources.

### Open the RK Console

Start the Console with the installed `onboard exec` command. Give its service account a private runtime directory in the unit:

```ini
[Service]
RuntimeDirectory=onboard-console
RuntimeDirectoryMode=0700
RuntimeDirectoryPreserve=no
```

Bind the Console and its media lanes to loopback on the board. Terminate HTTPS on the board IP with a certificate valid for that IP. Set `--public-origin` to the proxy origin and route the reported lane prefixes to their private listeners. From the operator network, open that HTTPS origin. See [Console proxy settings](../apps/README.md#configure-https-and-http-workers).

### Configure the Realtime relay

Build `onboard-realtime-relay` from the same Onboard source as the installer.
Use the wire contract from the
[protocol version file](../apps/realtime-wire/protocol-version) in that source.
Declare native file configuration version `realtime-relay-config-v1` and
assign the relay its own approved non-root `service_uid`.
Give the relay and Console matching socket settings and the other service's
approved UID. The installer reads both configuration reports and checks their
agreement before publishing the installation.

Run the installed relay through `onboard exec` under its dedicated service
account. Use a service-owned `RuntimeDirectory` with mode `0750`, the approved
Console IPC group, `UMask=0007`, and `RuntimeDirectoryPreserve=no`. Give the
Console access to this IPC group and keep its request state directory private.
Configure a systemd `LoadCredential` named `qwen-realtime` from the approved
secret source. The relay reads the credential from its systemd credential
directory. The release carries the approved WSS endpoint, model, and voice in
the relay profile. Publish the private Console and media listeners through the
approved same-origin HTTPS ingress. See the [voice setup guide](../apps/docs/realtime-voice.md).

For a whole-release switch, bind the Relay unit in `policy_services.units`
and launch it through the same activation as the Console. Use
`KillMode=control-group`. The deployment confirms the Relay listener's PID and
UID before it starts the Console. During a switch or rollback, the Console
stops before the Relay. A release switch can replace an installation whose
Relay is already stopped.

## Manage the two Board Runtime services

Select the independent Robot Control and Skill Execution provider artifacts
as `robot-control` and `skill-runtime` in the Board Runtime. Configure their
versioned inputs in the same profile. The profile supplies each provider's
absolute socket path and durable state path.

Give each service its own
systemd `RuntimeDirectory` for sockets and `StateDirectory` for its durable
store. The provider verifies the actual location of its own data file
against its assigned state directory before opening it. Keep
`RuntimeDirectoryPreserve=no` so systemd removes that service's stale
socket paths on exit and recreates its directory for the next start.

Run the two processes under their configured service accounts. Give Skill
access to the Control directory and its Skill socket through the deployed
IPC group. Set the directory and socket permissions for those accounts and
keep both durable state directories private. File permissions allow the
connection. Robot Control still authenticates the caller and execution
scope through its provider entry point.

Each service runs the installed `onboard exec` with the same external
manifest and profile pins and its own artifact ID. Set `Type=notify`
and `NotifyAccess=main`. Order Skill Execution after Robot Control. Read
Control's `status --config` through its authorized management endpoint
to confirm `Standby` for the selected binding before starting Skill.
Record the systemd process readiness and the provider's state separately.

Stop Skill Execution first so Control remains available during task drain.
As the configured Control supervisor, run the installed Control provider's
`drain --config` and read back `status --config` for the same binding.
Once the provider reports `Drained`, stop its systemd service. With
`Draining` or `NeedsSettlement`, preserve the running provider, its Backend
and original-operation queries. Keep Control's `TimeoutStopSec=infinity`
so the service manager cannot force a timed stop during settlement. The
acceptance caller's timeout bounds the test observation only.

Run the reusable systemd acceptance entry on an isolated ARM64 installation
with fresh runtime directories and an already retained Control receipt.
Pass the socket paths from that installation's profile. Run the check with
access to the configured Control management endpoint. The probe is the
provider's public read-only command for the original operation, and the
receipt file holds its expected stdout. Use the provider accounts configured
for the test deployment.

```sh
python3 -m tests.board_runtime.board_services --system --installation "$BOARD_INSTALL" \
  --manifest-sha256 "$APPROVED_MANIFEST_SHA256" \
  --profile-sha256 "$APPROVED_PROFILE_SHA256" \
  --control-socket "$CONTROL_SOCKET" --skill-socket "$SKILL_SOCKET" \
  --control-state-directory "$CONTROL_STATE_DIR" --skill-state-directory "$SKILL_STATE_DIR" \
  --control-user "$CONTROL_USER" --skill-user "$SKILL_USER" \
  --control-group "$CONTROL_IPC_GROUP" --skill-group "$TASK_IPC_GROUP" \
  --timeout-seconds "$SERVICE_TIMEOUT_SECONDS" --evidence "$EVIDENCE" \
  --control-receipt "$ORIGINAL_RECEIPT" --control-probe "$CONTROL_OPERATOR" \
  --socket "$CONTROL_SOCKET" query-release "$ORIGINAL_NUMBER"
```

The entry checks two distinct main PIDs and readiness, rejects duplicate
launches of the same units, and terminates the Skill service with SIGKILL.
systemd removes the Skill runtime directory and starts the same service
with a fresh invocation at its original socket path. Control retains its
PID, invocation, socket, and original readback through both operations and
the subsequent ordered stop.

The output records the install identity,
manager observations and the Control provider's disposition. If control
settlement is pending, the entry exits with status 2 and records the
Control unit it kept available. After a completed stop, the check restarts
Control with the same persistent directory and probes the same original
receipt. Device protection and task recovery have their own provider results.

## Replay the installed Board Runtime

Run the replay on a Linux development host with user and network namespaces, binfmt registration, ARM64 userspace and the test tools. Supply the directory containing the verified archive and release manifest, the software fixture profile, and the matching input file and digest.

```sh
QEMU_CPU=cortex-a72 bash tests/board_runtime/replay.sh \
  --release "$BOARD_RELEASE" --profile "$SOFTWARE_PROFILE" \
  --inputs "$FIXTURE_INPUTS" --inputs-sha256 "$FIXTURE_INPUTS_SHA256" \
  --output "$REPLAY_EVIDENCE"
```

The input JSON contains `manifest_sha256`, `profile_sha256`, `sysroot`,
and `files`. The `sysroot` leads to an ARM64 userspace with
`lib/ld-linux-aarch64.so.1`. Each member of `files` has `path` and
`sha256` fields. Paths may be absolute or relative to the input JSON.
Provide these entries.

- `qemu`, `chrome`, `node`, and `cross_gcc` for the test executables.
- `camera_fixture` and `touch_fixture` for the C device fixtures.
- `hd1910_fixture` and `g474_fixture` for the standalone Robot Control
  test modules. Supply the files from a fixed provider source revision.
- `s2_authority` and `s2_model` for the loopback Recall fixtures.
- `choice_client` and `application_client` for the task clients built
  against the applicable Skill APIs.
- `board_operator` for a standalone ARM64 Robot Control Operator test client.
- `export_mixed` and `export_pose` for the Recorder MCAP fixtures.

The replay uses the archive's installer against a fresh destination and
compares its receipt with installed `inspect`. It records the exercised
profile after assigning isolated paths and loopback S2 endpoints. The
installed services use verified `onboard exec`. Task requests use the
installed CLI directly.

The replay checks the Console from a separate
network namespace, the Recorder and media lanes, both task progression
modes, Recall, and Control drain. Keep the output directory as evidence,
including the resulting profile, receipt, original operation responses
and service logs. The device and external service inputs are software
fixtures. Use the systemd acceptance entry for service account isolation.

## Reproduce the file-level checks

Build the development-host assembler and ARM64 installer from the same
checkout as shown above. Pass the published `installer-build/onboard` and its
source commit to both checks. The offline test extracts that installer from
the verified archive and runs the installed copy for identity readback. It
uses QEMU, an ARM64 sysroot, a fixture image sidecar, and a fixture kernel
release. The service check also requires a running systemd user manager.

```sh
source_commit=$(git rev-parse HEAD)
python3 -m tests.offline --onboard target/release/onboard \
  --board-onboard installer-build/onboard \
  --onboard-source "$source_commit" --arm64 qemu-aarch64 /usr/aarch64-linux-gnu
python3 -m tests.service --onboard target/release/onboard \
  --board-onboard installer-build/onboard \
  --onboard-source "$source_commit" \
  --arm64 qemu-aarch64 /usr/aarch64-linux-gnu
```

The script generates the lock, two profiles and file artifacts, reproduces
the archive and manifest, and exercises installation and readback
through the production CLI. It rejects firmware fields in the software manifest and profile,
Linux sidecar, running kernel, G474 image and protocol archive. It also
exercises a foreign ELF declared as ARM64, invalid profiles, competing
installers and interruption after extraction begins. It rejects missing or
changed SDKs, mismatched lower SDK build inputs, changed or missing build
records, lock overrides, and attempts to replace approved launch arguments. Provider startup and
release qualification require a pinned, independently reviewed combination
of real provider artifacts.

The ARM64 systemd test installs two socket-listening fixture
providers and uses the same acceptance entry with the QEMU installer.
It checks each provider's injected config, stable Control connection during
Skill recovery, retained fixture state outside the runtime directories,
and a negative case in which Control reports pending settlement and remains
available for original-number readback. A second negative case installs a
profile whose database path resolves through a directory alias into the
runtime directory. The fixture provider rejects it before opening the store.
