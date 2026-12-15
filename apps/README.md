<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Onboard applications

The **Web Console** is the browser interface to Onboard. It shows the skills, controls and observations enabled for the current target. The current public release supports MuJoCo simulation on Linux x86-64.

The **Task CLI** submits and queries tasks through the same Task API as the Web Console. Skill Execution owns task state, and Robot Control owns device grants.

The **Recorder** captures authorized observations in a separate process. Recording and export require their own configuration and permissions.

- [Operate the Console](#operator-console) or [configure Assistant voice](docs/realtime-voice.md).
- [Build and test a Task client](#reference-task-client).
- [Record observations](#recorder-archives) or [export a recording](docs/recorder-export.md).

## Reference task client

Set `ONBOARD_SDK_DIR` to the absolute directory containing the four checksum-verified
versioned SDK `.crate` archives from the matching release. For local verification,
`ONBOARD_SDK_DIR=/absolute/path/to/release-sdks tests/task-client.sh --build-only <output-directory>`
builds the Task CLI and Console for the build host.

Each application has its own Cargo manifest and lockfile. The build stages its locked dependencies and sibling libraries in a temporary workspace so that moving the checkout preserves crate identities.

Set `RUNTIME_SOCKET` to the local Skill Runtime socket. To inspect an existing run, use the IDs returned by the runtime. The second argument is the I/O timeout in milliseconds.

```sh
onboard-task "$RUNTIME_SOCKET" 3000 preflight 0
onboard-task "$RUNTIME_SOCKET" 3000 query "$TASK_ID"
onboard-task "$RUNTIME_SOCKET" 3000 query-execution "$EXECUTION_ID"
onboard-task "$RUNTIME_SOCKET" 3000 query-report "$EXECUTION_ID" "$REVISION"
```

For the operations below, append the command and its arguments after `onboard-task "$RUNTIME_SOCKET" 3000`. Each row describes a separate operation.

| Intent | Command and arguments |
| --- | --- |
| Read the original submission or amendment by ID | `query-submission request-id.pb` or `query-amendment amendment-id.pb` |
| Submit or amend a task | `submit submission.pb retained-submission.pb` or `amend amendment.pb retained-amendment.pb` |
| Answer a pending choice | `answer-choice choice-answer.pb retained-choice-answer.pb` |
| Start or revise an execution | `start execution-start.pb retained-execution-start.pb` or `revise revision.pb retained-revision.pb` |
| Request cancellation | `cancel-execution <execution-id>` or `cancel-start retained-execution-start.pb` |
| Look up a mutation after a lost reply | Pass its retained file to `recover-submission`, `recover-amendment`, `recover-choice`, `recover-start` or `recover-revision`. |

A preflight deadline of zero selects the configured window. Use the saved binary `RequestId` from the provider binding for original-ID queries. `query-amendment` reads the outcome of one amendment or withdrawal. `query` reads the current task revision and state. On an unsuccessful provider disposition, the CLI prints JSON with the numeric code and exits 1.

Encode mutation inputs with the pinned SDK's `SubmitTask`, `AmendTask`, or `AnswerTaskChoice` type. To withdraw, use the provider's `Amendment::Withdraw(true)` variant with `amend`. For a choice answer, use the provider's disclosed event ID, execution binding and revisions, and one of its typed options. Each mutation publishes and synchronizes a new retained request file before contacting the Runtime. Select a new destination for each operation. After a lost reply, use the corresponding `recover-*` command with that retained file to query the original request.

For an application-driven task, use the accepted task ID and the Skill Execution API's discovery result to encode the provider's `Start` type. Include the discovered task revision, release, entry, binding, and admission window. For a planned method, use the provider's next step and planned target. Run `start` for each eligible step and retain each original separately. `recover-start` queries the original start identity and returns the execution receipt.

Use the provider's `Revise` type with the current task and execution revisions, binding, admission window, deadline and event ID where applicable. `recover-revision` reads the original revision disposition from Skill Execution. `query-execution` shows the admitted and effective revisions separately, and `query-report` reads a specific revision's report. Its raw program facts, sampled observation and effect verdicts are separate fields.

To cancel a child execution, use its execution ID or supply the original `Start` file to `cancel-start`. The returned disposition comes from Skill Execution. `Requested` means the execution is still settling. After a lost cancellation reply, use `query-execution` with a known ID, or use `recover-start` to discover the admitted execution or cancelled pre-admission identity. To withdraw the whole task, submit an amendment.

For the paired software check, use `read-only-fixture-host` and
`observation_skill_fixture.wasm` from the matching Skill Execution commit.
The provider's [composition check](https://github.com/mimicverse/onboard-skill-execution/blob/main/ci/test_composition.sh)
writes both files to its evidence directory when run through
`ci/check.sh <evidence-directory>`. Place the matching Task API archive beside
the SDK archive. Set the four variables to the SDK archive, fixture executable, fixture Wasm and output directory, then run this command from `apps/`.

```sh
tests/task-client.sh "$SKILL_SDK" "$FIXTURE_HOST" "$FIXTURE_WASM" "$OUTPUT_DIR"
```

Start the released Runtime with `serve --config <profile>` for installed
checks. The paired software check supplies scenario arguments to the fixture
host. The check verifies both archives against the workspace lock and remaps build paths in the emitted binaries. It runs both clients against the provider's Unix socket and uses `curl` to verify Console HTTP replies. It exercises both orchestration modes, reply loss and original disposition recovery, pre-admission and in-flight cancellation, capacity return, withdrawal, choice answers and refuted report readback.

## Open a local simulation

Check [Onboard releases](https://github.com/mimicverse/onboard/releases/latest) for available downloads. With a Linux runtime installed, [try your first walk](../docs/simulation.md#use-the-web-console).

Open the local Web Console URL printed by the launcher, or let the desktop profile open it. To open a different local simulation, start it first. Then select **Change target** → **Local MuJoCo** and enter the port printed by that launcher. The Web Console checks the current target before switching.

<a id="operator-console"></a>

## Web Console

### Run and cancel a skill

Under **Skill**, choose an action from the **Skill library** and select **Start**. The selector leaves the current run unchanged.

| What you want to do | Console action |
| --- | --- |
| Adjust a walk | Use the speed sliders, or focus **Walk speed**. Up and down change forward speed. Left and right change turning speed. The readback shows the adopted command. |
| Pause a walk | Select **Stop** or press **X** while focused on the speed controls. Stop sets the commanded speed to zero. The skill stays active. Adjust the speed to move again. |
| Change posture | Run the transition once. On completion it holds the resulting posture. Speed controls apply only to walking. |
| Switch simulation skills | Choose the next skill and select **Start**. The robot slows a walk, maintains support and aligns with the next skill. Robot Control verifies the measured entry pose before transferring control. Run details shows the result for each execution. |
| End a run | Select **Cancel** to end the current skill. Open **Run details** to check device release. |

**Skill cancelled** describes the task. **Device released** confirms that the run gave up control. During a simulation reset, **Returned to the starting posture** confirms that cancellation restored the pose.

Reset is a world operation. Control admits it after the writer is gone and torque is off, including after a failed stop with a fenced writer. A verified reset restores the pose and clears that generation’s occupancy. The original stop and cancellation receipts retain their outcomes. Select **Reset** to restore the initial pose of the selected simulation skill. With no skill pose mapping, Reset restores the launch pose. Wait for confirmation before starting again.

For a pending handback, open **Run details** and select **Check device release**. If a reset is pending, select **Check reset** to read its outcome before starting another skill.

Use **Run history** to look up a **Task ID**. Each execution has its own **Execution ID**. Save the original request file to look up the corresponding submission or amendment after a lost reply.

Run history checks the Task endpoint independently of the Skill library.
If the tab cannot read its original skill or reset request, it pauses new
requests that would depend on that record. Run history remains available.

With `task.motion_actions` set in the `console-config-v1` JSON, the Console validates the action file before
opening its listeners and subscriptions. Run `onboard-console check-config
--motion --config <config.json>` to print the SHA-256 of the
parsed file and its available selections. Each resolved row identifies the installed
library, entry, contract, method version, device binding and Control mode.
Use the release launcher for Linux simulation. It generates those identities from
the installed library and its deployment bindings before starting the Console.
A Console configured with `task.motion_actions` rejects any action row that lacks
these verified identities, in both simulation and board deployments.

The browser and Voice select by the opaque row ID. The Console sends the
method to Task, verifies the discovered entry and binding for manual Start, and
resolves the numbered simulation Reset to the selected mode and pose digest. The running
`GET /api/motion/actions` reports that same projection. `GET /api/preflight`
reports Task service readiness. `GET /api/task-handbacks/<task_id>` reports the
original execution and its device receipts. A numbered cancellation can also
be queried with `GET /api/task-handbacks/<task_id>/cancel-release/<execution_id>/<release_number>`.

The selected row supplies its display name, maturity and warning text. Task
submission retains the configured goal even when the display name changes.
New selections use the revision returned with the action list. A Voice command
also binds the capability set presented for its turn. The Console checks the
Relay's completed selection and the owning run before preparing a speed change
or stopping the walk. Retrying that turn uses the original Start request.
Cancellation and receipt queries refer to the original task.

Continuous walking
uses `manual_walk` with the installed initial target. Its speed and Stop controls
require live limits and an adopted device grant. Posture changes use
`manual_transition`. The skill list, text and Voice dispatch the same selections.
Changing the menu selection leaves the active execution and its cancellation receipt intact.

### Move one motor in MuJoCo

The four bundled starting poses enable **Single motor**. In **Single motor control**, choose a **Motor** from the axes exposed by Robot Control for the loaded model. The bundled model includes 23 body axes and three head axes. Walking and posture changes use the 23 body axes.

Check **Configured range**, then drag **Target** to command the selected motor. Selecting an axis only reads its configuration. **Measured position** shows feedback from the simulator, and a missing reading is shown as unavailable. Select **Release control** to hand the grant back. Use **Authorization and receipts** to look up the original operation or release number if its outcome is unclear.

Closing the tab (`pagehide`) or hiding an unsubmitted preparation requests protective settlement. Hiding or blurring the tab during an active run commands zero walking velocity while keeping upright support active; when browser heartbeats stop on a robot target (the default `"target_kind": "robot"`, or explicit `"motion_idle_policy": "upright-hold"`), the Console commands board-local zero velocity and holds upright until explicit cancellation or tab return (under `"target_kind": "simulation"`, or explicit `"motion_idle_policy": "withdraw"`, idle expiry withdraws the original authority through Skill Execution and checks handback). A new tab can look up the original receipts. Set `control.idle_timeout_ms` for manual motion over the Task socket, and supply entries in `control.scopes` only for direct Control sessions.

For a dedicated loopback MuJoCo run started from protected main, pass the
printed Console URL on stdin to the Chromium driver. Use a separate qualified
start pose for each skill. Use `manual-walk` to check keyboard speed and both
zero-speed controls, or `manual-transition` to check the original execution,
subsequent support cycles, and absence of Walk speed controls. Both checks
cancel the original run and confirm device handback.

The normal Walk replay
also dispatches `pagehide` while a new run is waiting on handback and checks
that the browser sends no new Prepare request. It also holds a fixture voice
Prepare reply across a tab hide and return. The browser withdraws that original
request without sending Submit.

```sh
printf '%s\n' "$console_url" | node apps/tests/console-browser.mjs \
  "$chromium" "$evidence_directory" manual-walk "$installed_skill_id"
```

Append `expired-cancel` to a separate `manual-walk` run to drop the confirmed
Cancel response and reproduce an expired Submit lookup. The browser waits for
the same original execution's cancellation receipt before enabling another run.

**Devices and sensors** shows readings for the current target. Each configured row names its source and shows a reading or status. **Not configured** means the active Console configuration has no source for that row.

Select **Camera** to preview the configured main camera. A local MuJoCo target without a configured main stream asks for permission to use this computer’s camera. A configured **Voice** session can share frames from the displayed camera during the current turn. **Camera sharing on** identifies that state. For the left or right tactile image, select **Start preview** in its row. Pressure and contact have their own readings.

When a world-pose source is configured, body pose, angular velocity and projected gravity use the same observation frame as the 3D view. On the board, set `body_feedback: true` on the Console’s Control observation socket to display the body sample’s angular velocity and projected gravity. The values expire on the producer’s boot clock. Disconnecting or invalidating the observation clears them. Joint and gimbal readings appear when their source is available.

<a id="connect-a-board-console"></a>

### Remote deployment reference

Physical robot deployments use the same Web Console and task and control interfaces. The current public release supports MuJoCo on Linux x86-64. In a deployed system with its own verified profile and authorized providers, open the robot host over HTTPS with a trusted certificate. Console API availability is scoped by the deployed operator network. Task admission, device control grants and handback keep their existing lifetimes.

Configure `onboard-console serve --config <config.json>` (validated via
`onboard-console check-config [--motion | --activation] --config <config.json>`)
with `"version": 1`, the board's concrete numeric `"listen"` address and fixed
TCP port, `"io_timeout_ms"`, and `"http_workers"`. Omit `"task.socket"` when
running without task queries or motion. Motion and managed Task readiness
require `"task.socket"`. Set the `onboard-console` profile entry's `version` to
`console-config-v1` with native file configuration, as recorded by the ARM64
build.

All Console surfaces — web UI, observations NDJSON stream, camera fMP4/MJPEG/NV12
endpoints, 3D robot assets, tactile & vision-tactile states, Recorder control,
board health telemetry (`board_monitor_socket`), direct audio (`audio_socket`),
and full-duplex realtime voice WebSocket (`/api/realtime/ws`) — share that single
same-origin TCP port without auxiliary lane ports or CORS preflights.

Allow the Console port on the operator network. Use loopback with an automatic
port (`127.0.0.1:0`) for local software tests.

### Configure HTTPS and HTTP workers

To publish the Console through a TLS proxy, set `"public_origin": "<https-origin>"`
with a fixed private Console port (every route is served on the primary port).

The proxy validates the public Host, forwards HTTP/1.1 and WebSocket upgrades to the
private listener, sets the actual upstream Host, and preserves the browser's Origin
and X-Console-Instance. A same-origin GET may omit Origin. Requests that supply
Origin and all writes require the exact Console origin. State-changing requests and
streams name the instance that served the current page. Reload the page if that
Console has restarted.

The primary HTTP/1.1 listener supports keep-alive connections and WebSocket
upgrades, applying a per-request I/O deadline and explicit `Content-Length` for
request bodies. The worker count selects how many concurrent primary requests
can be served at once. The host provides the primary TCP listen queue.

Control scopes and Motion each require at least three primary workers so that
Task reads, Control requests, and control-session close can proceed
concurrently. Task reads and network writes do not hold the Control session lock.

Task
requests and device handback reads have one provider exchange slot each.
Both use the HTTP connection deadline. A handback read can overlap a
withdrawal.
Closing a control session withdraws its ability to submit and leaves the
worker to settle any operation already sent.

### Recover an original request

In **Run history**, look up a run ID or the original binary request. The Console uses the same lookup as the CLI. The record shows pending choices the runtime has disclosed. If the connection check fails, the displayed result stays stale until a lookup succeeds.

To start a skill by name, open **Run details**, enter the displayed name or exact ID and select **Run skill**. Use **Cancel** to end a run or **Reset** to restore the selected simulation skill’s initial pose. Use **Check original request** to look up the submission.

If handback is unconfirmed, select **Check device release** in **Run details**. If Skill Execution reports that recovery is ready, **Retry device release** retries handback for the original execution. For an explicit cancellation, each retry uses the latest confirmed failure in that device generation. If the reply is lost, use **Check device release** to read the existing receipts.

**Run history** shows the original Release, ordinary recovery, explicit cancellation and each numbered cancellation retry separately. In the same world, wait for confirmed settlement before starting another run.

Set `ONBOARD_CONSOLE_BROWSER` to a local Chrome executable when running `tests/task-client.sh` to also exercise the page in Chrome with Node.js. The browser check covers current and historical records, pending choice details and their removal after the provider consumes the events, a lost connection, and a fresh lookup after reconnection.

Enable the grant release panel by configuring `control.idle_timeout_ms` and a `control.scopes` entry (`{"name": "joint", "socket": "/absolute/path/to/control.sock", "binding": "<binding>", "mode": "<mode>"}`). The Console connects to Robot Control with the pinned SDK. Run it under the UID configured for the operator source.

Open a control session in the browser. Enter the existing grant ID and a new release number from that source’s operation namespace. The Console confirms the configured mode on the same provider connection when the session opens and on each heartbeat. A timely confirmation renews the idle period. The browser schedules heartbeats from the last send time, with at most one in flight. Each HTTP request has its own I/O deadline. When the idle period expires, the provider connection closes.

If the reply is lost, enter the original number and select **Look up release**. The provider checks the source and grant, then returns the disposition, device generation and handback evidence. See the [grant release and observations check](docs/software-acceptance.md#grant-release-and-observations) to exercise this path.

Configure `observations.body.socket` (`"/absolute/path/to/observations.sock"`) to enable the observation panel. To enable both panels, supply `control.scopes` and `observations.body.socket` with distinct paths. Robot Control authorizes the Console process on the observation socket. The process keeps one subscription for its browser sessions and reconnects after the configured I/O interval.

The panel shows the provider binding and boot ID, source time, joint feedback, device generation, and the latest receipt. The sample age is unavailable by default. If Onboard places the two processes in the same monotonic clock domain, it can set `observations.body.local_max_age_ms`. The Console then uses the provider's finish time and checks the boot ID before comparing it with the local monotonic clock.

On disconnect the panel reports unknown coverage and clears the disconnected stream's values. See the [grant release and observations check](docs/software-acceptance.md#grant-release-and-observations).

### Camera and Robot 3D

Onboard may configure either preview inside the `media` object of `console-config-v1`:

```json
{
  "media": {
    "camera": {
      "socket": "/absolute/path/to/camera.sock",
      "stream": "head-camera",
      "sensor": "Head camera",
      "max_frame_bytes": 1048576
    },
    "robot_preview": "payload/robot-preview.json"
  }
}
```

Camera preview uses the Hardware Interface camera provider's authorized
`ONBCAM01` subscription. Onboard supplies the endpoint, reader credentials and
expected binding. The provider can serve two separately authorized Linux UIDs
from the same camera stream. Onboard assigns distinct reader UIDs to the
Console and Recorder. A slow reader loses its own subscription.

Start and stop
preview from the browser. The Console
drops the subscription after demand expires and clears the current frame on
end of stream or read timeout. It uses local arrival time for display freshness
and keeps the source receive timestamp for inspection. Supported camera formats
include NV12, MJPEG, H.264, and HEVC (H.265): encoded H.264/HEVC streams are
remuxed into fMP4 for browser MSE playback (`avc1` / `hvc1`), MJPEG streams are
decoded directly, and NV12 frames are converted for preview while Recorder keeps
the original stream bytes.

The Console retains only the latest camera frame on its single same-origin HTTP
port, with a bounded deadline per request. Camera I/O and browser pixel
conversion run independently of task lookup and control handback. For desktop
MuJoCo runs, `onboard-simulation-camera` supplies an `ONBCAM01` stream rendered
from the live simulation world; see [Simulated camera](../docs/simulation.md#simulated-camera).

### Emergency stop, `/setup`, telemetry, and realtime voice

- **Emergency stop**: Available in the top bar whenever motion or a direct control scope is configured. **Emergency stop** latches the Console stop state and triggers protective withdrawal/fencing across active control and task sessions; **Clear stop** is a separate explicit control that unlatches only after the server confirms state. Network failures show an unknown status rather than fabricating a latched stop.
- **Hardware verification (`/setup`)**: Open `/setup` to run read-only pre-flight checks for torque-off safety, per-joint telemetry, IMU/attitude status, camera/tactile previews, and audio. Torque-off confirmation is computed server-side and turns green only when the binding matches, all configured axes are present and fresh, and every axis has a verified torque-off reading.
- **Board health & machine audio**: Set `"board_monitor_socket": "<socket>"` to stream CPU, memory, disk, voltage, and thermal readings (`GET /api/v1/system`, displayed as **Host system telemetry** in local simulation). Set `"audio_socket": "<socket>"` to enable direct machine microphone monitoring and playback controls.
- **Full-duplex realtime voice**: Configure `"realtime": {"relay_socket": "<socket>", "relay_uid": <uid>, "history": {"directory": "<state-dir>", "capacity": <count>, "retention_ms": <ms>}}` (or `--voice-config` via the simulation launcher) to enable the single-path WebSocket session at `/api/realtime/ws` (`ONBRTS02`), supporting continuous microphone PCM16 streaming, instant barge-in, session-authorized 1 Hz camera frame sharing, and typed skill and hardware tool execution. See [Assistant voice](docs/realtime-voice.md).

Onboard verifies and installs the model manifest alongside the paired URDF
and binary STL visual meshes. Bind the manifest as an installed artifact
argument. The Console resolves the named files relative to that manifest's
directory, so the same profile works after installation at a different path.
The named files are the only available assets under that directory.
URDF cylinder visuals are drawn in the browser from their radius, length,
and visual origin. They do not need an asset entry. Assets are loaded without
external network requests. The manifest also maps
Robot Control feedback names to URDF joints explicitly.

```json
{
  "urdf": "urdf/robot.urdf",
  "meshes": ["meshes/body.stl"],
  "binding": "example-observation-binding",
  "joints": {
    "feedback-joint": {"name": "model-joint", "direction": 1, "offset_rad": 0.0}
  }
}
```

Use the observation binding from the installed profile. Joint rendering applies
`direction * position_rad + offset_rad` to recent measurements from that binding.
When source age cannot be compared, the view labels the age unknown and expires
the position using the Console's local receive interval. Unmapped, missing and
expired positions use the reference pose. URDF limits do not affect control or
authorization.

## Recorder archives

`onboard-recorder inspect-live <absolute-observation-socket> <io-timeout-ms>` checks an authorized Robot Control observation subscription. The I/O timeout bounds the wait for the first complete Started frame. The command reads one subscription until the provider closes it and emits JSON Lines with its source start, inclusive missing intervals, and final coverage counts. Provider sequence values remain unsigned 64-bit integers, including zero. The first and final records declare the tail unknown.

A denied start exits with an error. The inspection ends when the source closes and each new subscription requires a new invocation. It emits coverage diagnostics to stdout. Archive sealing uses the producer's native Protobuf and its descriptor.

Run `onboard-recorder record <absolute-observation-socket> <io-timeout-ms> <output.mcap>` to record one authorized Robot Control subscription. Recorder writes standard MCAP with an embedded Protobuf descriptor. Each record preserves the original SDK observation as JSON bytes, including the source identity, sample and receipt details, and device transaction or operation ID.

The channel identifies the robot-boot epoch and provider boot ID. Both MCAP time fields use source monotonic nanoseconds. The end record uses the last verified source time. The MCAP header sequence is zero. The Protobuf field holds the full mixed-stream sequence. The archive records inclusive gaps and marks an unknown tail. Inspection, extraction and export verify the recorded clock, sequence and gaps against the stored source frames.

Send SIGINT or SIGTERM to seal the accepted prefix and close the subscription. The provider can also close its permit with `revoke-observation`. In either case, the end record identifies how capture ended and marks the tail unknown. Recorder publishes the file atomically. After a process interruption, use `inspect --prefix` to inspect a complete prefix.

Recorder encodes Protobuf and writes to disk on its side of the provider’s bounded queue. Export requires separate disclosure permission.


An authorized `BodyFeedback` sample retains its observation interval and validity deadline. A withdrawal retains its stream sequence and a null sample. It has no `source_time_ns`, and its required MCAP header times repeat the last verified source time for indexing.

If Robot Control closes the connection mid-frame after a valid start, `record` publishes the verified prefix with end reason `source_incomplete` and exits with an error. The partial frame is excluded. An incomplete start or invalid complete frame fails without publishing.

Robot Control emits torque-off `TeachingFeedback` and a final `TeachingEnded` on an authorized observation subscription. The Recorder preserves their original bytes.

Run `onboard-recorder playback-input <input.mcap> <binding> <teaching-grant> <first-sequence> <last-sequence> <max-bytes>` to convert an inclusive range into the JSON waypoints accepted by Robot Control Playback. The strict archive reader requires a successful Recorder stop, the provider end for the selected binding and grant, and every zero-based sample index up to the provider's required count. The selected sequences must be contiguous and the teaching grant must have a stable joint layout. Times are relative to the first selected batch finish time.

Set the byte limit according to the receiving operation budget and reserve space for its request fields. Playback requires a separate grant and Robot Control applies the configured joint limits, retiming and handoff.

`onboard-recorder seal <manifest.json> <output.mcap>` seals locally collected Protobuf payloads. The manifest contains a `channels` list and an ordered `messages` list. Each channel defines a unique `topic`, a fully qualified `message_type`, the path to a complete Protobuf `descriptor_set`, and string-to-string `metadata`. Each message contains its `topic`, original `sequence`, `log_time_ns`, `publish_time_ns` and `payload` path. Relative paths resolve against the manifest directory. The command validates each payload against its declared message type and writes the original bytes as uncompressed MCAP. It publishes the destination after the writer finishes and flushes. An existing destination is preserved.

`onboard-recorder inspect <input.mcap>` reads uncompressed MCAP through the footer and checks required section records, recorded CRCs and payloads declared as Protobuf. It prints per-channel message counts, the last recorded sequence, and sequence coverage in archive order. Coverage counts skipped values between adjacent, increasing nonzero sequences and locates the first such jump. It counts zero sequences and repeated or decreasing nonzero transitions separately. Interpret counts as missing provider messages only for an ordered channel from one source generation with a contiguous counter.

The `observed_span` summarizes distinct sequence values after accounting for out-of-order arrivals and duplicates. A backfill is the first appearance of a value between two previously observed values. `missing_values` counts values still absent between the first and last numerical values seen in the archive. `missing_intervals` lists every remaining missing interval in ascending order, with inclusive endpoints. `first_missing` gives the observed values on either side of the first remaining gap. A channel containing zero has unknown span coverage. Inferring producer loss requires a single generation and a contiguous counter without wraparound. Coverage describes the readable interior of the file.

`onboard-recorder inspect --prefix <input.mcap>` can inspect the readable records of a file interrupted after a valid header. At an unexpected end of file, the result includes `incomplete.tail_coverage` set to `unknown`. `incomplete.data_crc_validated` is true if a complete DataEnd record supplied a matching data section CRC. Available checksum mismatches and malformed complete records fail inspection. Use strict inspection to qualify a complete archive.

`onboard-recorder extract <input.mcap> <topic> <output.mcap>` derives a local shard for one complete Protobuf channel from a sealed archive. The new MCAP retains the selected channel's schema, metadata, message bytes, sequence and timestamps. The source remains intact. Use this operation for a disclosure unit that covers the entire channel, including its schema and metadata. Field-level permission requires a projection at the payload boundary. The command performs local file I/O. Delivery requires a current disclosure decision and the destination's receipt for the matching export.

`onboard-recorder export <profile.json> <input.mcap>` sends sealed Protobuf channels through the authorized export service interface. Its profile binds the experience and source digest to one purpose and destination, with explicit authority and receiver endpoints. Only a verified receiver receipt yields exit 0. See [Recorder export v1](docs/recorder-export.md) for the profile and service contract.

`onboard-recorder record-camera <absolute-camera-socket> <stream> <sensor> <max-frame-bytes> <io-timeout-ms> <output.mcap>` records one authorized NV12 stream from the Hardware Interface camera provider v1. Use the stream and verified CSI sensor entity from the Onboard profile. The byte limit bounds each frame and the timeout bounds acceptance of the stream header. A camera session uses its own process and archive.

The MCAP channel records the negotiated layout, frame interval, stream, sensor, binding ID and source boot and Linux time namespace identities. Each frame stores the original driver sequence, missing count when comparable, sampling timestamp, V4L2 flags and unmodified pixels. MCAP times use the provider's receive monotonic nanoseconds and the channel records its mapping error bound. The archive retains an end marker with unknown tail coverage. On a stop request or disconnect, Recorder publishes the complete prefix. A partial frame stays outside the archive. `inspect` reports the provider's known missing count and the number of incomparable frame transitions.

Run `tests/check.sh` from this directory on the build host. It builds a
direct Task API consumer outside the checkout and verifies the Console,
Task CLI, and Recorder. Download the versioned SDK `.crate` assets for your
source revision as described in [Build from source](../docs/simulation.md#build-from-source).
Builds verify the Cargo lockfiles and the applicable source pins in `build/inputs/`.
Set `CARGO_ARCHIVES_FETCH=1`
to fetch checksum-locked public archives when populating the cache.
Set `APPLICATION_CHECK_OUTPUT` to retain the output. Provide
`ONBOARD_TASK_RUNTIME` and `ONBOARD_TASK_FIXTURE_WASM` to exercise the paired task tests.

```sh
export ONBOARD_SDK_DIR=/absolute/path/to/release-sdks
python3.12 -m venv /tmp/onboard-recorder-reader
/tmp/onboard-recorder-reader/bin/python -m pip install --only-binary=:all: --require-hashes -r tests/reader-requirements.txt
CARGO_ARCHIVES_FETCH=1 RECORDER_CHECK_PYTHON=/tmp/onboard-recorder-reader/bin/python tests/check.sh
```

### Multi-stream session recording and quiesce

- `onboard-recorder record-session <output-dir> [--observations <sock>]... [--camera <sock> <stream> <sensor> <max-bytes>]... [--tactile <pressure|touch> <sock> <stream> <bus> <addr>]... [--audio <sock>] [--io-timeout-ms <ms>] [--chunk-bytes <bytes>] [--max-segment-bytes <bytes>] [--min-free-bytes <bytes>]` records a synchronized multi-channel MCAP session with optional segment rotation and free-space guards.
- `onboard-recorder quiesce <absolute-control-socket> <io-timeout-ms> <expected-peer-pid> <expected-peer-uid> [<recording-id> [recording | teaching <binding> <grant>]]` verifies the target Recorder peer identity and cleanly stops and seals an active capture before shutdown or handoff.

### Recorder service

Onboard can run `onboard-recorder serve` as the owner of a private archive directory. The configured Unix socket admits the assigned peer UID. Start and stop accept an opaque numeric recording ID. Inspection reads the actual sealed MCAP for that ID. Waypoint lookup uses the recording ID and original teaching binding and grant to read the entire checked trajectory within the configured byte budget. The service accepts one versioned request per connection and keeps one active capture. A repeated Start for the same ID reads back its current disposition. Configure `recorder_socket` in the `console-config-v1` JSON to open the recording panel.

Place the socket in the Recorder service's private, non-preserved Onboard runtime directory and place the archives in its separate durable directory. The Recorder syncs the archive root when reserving a new recording ID and syncs the output file and its parent when sealing without replacement. On restart the service binds a freshly created runtime path and reads existing archives in place.

The archive reader verifies the sealed file and syncs both directories before returning an archive result, including when a final file survived a failed directory sync. A directory sync failure rejects that lookup and allows the same ID to be checked again.

The Recorder indexes teaching end numbers only after their original frames are written and flushed. The active index is bounded by the control response budget expressed in grant numbers. A repeated teaching stop checks the sealed MCAP for the original binding and grant's provider end frame. Ordinary stop remains available at the index limit, and Playback checks coverage in the sealed archive itself.

Sealed archive reads and their responses use one worker and one waiting slot, leaving the capture controls available during a slow archive read.

The Console serves recording requests on its same-origin HTTP port. It checks the Console origin and requires the current Console instance for writes, applying a bounded per-request deadline while keeping Recorder waits outside the Control session lock.

Onboard can supply separate control entries to one Console as elements of `control.scopes` (`{"name": "joint"|"gimbal"|"teaching"|"playback", "socket": "<absolute-socket>", "binding": "<binding>", "mode": "<mode>"}`). The page selects a configured entry. Each browser control token applies to its original entry.

If the Console sent a complete Acquire request and its outcome is still unknown, the Console uses `QueryAcquire` on the original provider before opening another session. A durable denial or confirmed handback permits the switch. For an absent request, the Console sends the exact original request once the original board deadline has elapsed or the provider reports a different boot. It then reads the original number again to obtain the provider's durable disposition.

When the Console also has a Control connection for the teaching binding, enter the original release number to save teaching or check Playback input. The Recorder listener reads the provider's original reply and uses its confirmed grant for the Recorder request. The panel displays handback and sample coverage separately.

Configure `observations.gimbal` (`{"socket": "<absolute-socket>", "binding": "<binding>"}`) in the `console-config-v1` JSON to display
independently authorized Gimbal feedback without opening a control session.
When a writable `gimbal` scope is configured, its binding supplies the default
and an explicit observation binding must agree with it. The Console checks
the observation stream against the expected binding. It keeps the source timestamp with each pose and reports loss of that stream separately from body feedback.

Configure `media.tactile_previews` (`left` / `right`) for approved UVC MJPEG providers and `media.tactile_states` (`pressure` / `touch`) for approved tactile snapshot providers in the `console-config-v1` JSON. Each entry must use a distinct socket path. The Console verifies the declared source against the provider binding and releases failed subscriptions. Each source uses its own response and deadline on the same page. The pressure panel reports raw counts, millivolts, calibration revision, and optional newtons. The contact panel preserves unknown state, lost events, the original time domains, and the independent strength status.

Pressure and contact panels use the configured stream name as their identity. To display a subset of a contact stream, set `electrodes` (mapping physical indices to labels) on that `media.tactile_states` entry. The Console checks the indices when opening the stream and displays each key code from the provider's scan map. Without a selection, the panel displays every physical electrode.

Licensed under [GPL-3.0-only](../LICENSE).
