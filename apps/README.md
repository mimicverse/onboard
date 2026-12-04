<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Onboard board applications

The Web Console, Task CLI, and Recorder ship in the ARM64 Board Runtime.
The Console and Task CLI use Skill Execution's Task API directly. The
Console uses the matching Skill Execution SDK for device handback lookup.
The CLI uses it to dispatch and manage individual executions.
The Console uses the pinned Hardware Interface SDK for camera and tactile
inputs. The independently built Recorder service records authorized Robot
Control observations. Its separate `record-camera` command uses the Hardware
Interface camera contract.

Use the provider's `onboard-task-api` package in external clients. See
[software acceptance](docs/software-acceptance.md) for the direct consumer
and the installed application checks.

## Reference task client

On Linux, install Python 3.11 or later, a C linker and the Rust toolchain
specified in [rust-toolchain.toml](../rust-toolchain.toml), including Clippy.
From the repository root, build the Console and Task CLI into a fresh directory:

```sh
output_dir="$(mktemp -d)"
CARGO_ARCHIVES_FETCH=1 apps/tests/task-client.sh --build-only "$output_dir/bin"
```

The first build can fetch locked third-party crates from crates.io. Use the
[ARM64 board build](docs/software-acceptance.md#arm64-board-build) for Board Runtime inputs.

The Task CLI, Console and Recorder each own a Cargo manifest and lock in their
source directory. Shared libraries are sibling path dependencies. The build
entry points prepare the archives required by each executable's lock.
The build stages the selected Cargo graph's local crates and its unchanged
lock in a temporary workspace. This keeps relative crate identities stable
across checkout paths and leaves the source checkout available during builds.

```sh
onboard-task /absolute/path/to/runtime.sock 3000 preflight 0
onboard-task /absolute/path/to/runtime.sock 3000 query <task-id>
onboard-task /absolute/path/to/runtime.sock 3000 query-execution <execution-id>
onboard-task /absolute/path/to/runtime.sock 3000 query-report <execution-id> <revision>
onboard-task /absolute/path/to/runtime.sock 3000 query-submission /absolute/path/to/original-request-id.pb
onboard-task /absolute/path/to/runtime.sock 3000 query-amendment /absolute/path/to/amendment-request-id.pb
onboard-task /absolute/path/to/runtime.sock 3000 submit submission.pb retained-submission.pb
onboard-task /absolute/path/to/runtime.sock 3000 amend amendment.pb retained-amendment.pb
onboard-task /absolute/path/to/runtime.sock 3000 answer-choice choice-answer.pb retained-choice-answer.pb
onboard-task /absolute/path/to/runtime.sock 3000 start execution-start.pb retained-execution-start.pb
onboard-task /absolute/path/to/runtime.sock 3000 revise revision.pb retained-revision.pb
onboard-task /absolute/path/to/runtime.sock 3000 cancel-execution <execution-id>
onboard-task /absolute/path/to/runtime.sock 3000 cancel-start retained-execution-start.pb
onboard-task /absolute/path/to/runtime.sock 3000 recover-submission retained-submission.pb
onboard-task /absolute/path/to/runtime.sock 3000 recover-amendment retained-amendment.pb
onboard-task /absolute/path/to/runtime.sock 3000 recover-choice retained-choice-answer.pb
onboard-task /absolute/path/to/runtime.sock 3000 recover-start retained-execution-start.pb
onboard-task /absolute/path/to/runtime.sock 3000 recover-revision retained-revision.pb
```

Pass the endpoint and I/O timeout for the connected Runtime. A zero preflight deadline asks the Runtime for its configured window. Original-ID queries use the saved binary `RequestId` from the provider's public binding. `query-amendment` reads the recorded disposition of that amendment or withdrawal. Use `query` to read the current task revision and state. The CLI prints unsuccessful provider dispositions as JSON with their numeric code and exits 1.

Encode mutation inputs with the pinned SDK's `SubmitTask`, `AmendTask`, or `AnswerTaskChoice` type. To withdraw, use the provider's `Amendment::Withdraw(true)` variant with `amend`. For a choice answer, use the provider's disclosed event ID, execution binding and revisions, and one of its typed options. Each mutation publishes and synchronizes a new retained request file before contacting the Runtime. Select a new destination for each operation. After a lost reply, use the corresponding `recover-*` command with that retained file to query the original request.

For an application-driven task, use the accepted task ID and the Skill Execution API's discovery result to encode the provider's `Start` type. Include the discovered task revision, release, entry, binding, and admission window. For a planned method, use the provider's next step and planned target. Run `start` for each eligible step and retain each original separately. `recover-start` queries the original start identity and returns the execution receipt.

Use the provider's `Revise` type with the current task and execution revisions, binding, admission window, deadline and event ID where applicable. `recover-revision` reads the original revision disposition from Skill Execution. `query-execution` shows the admitted and effective revisions separately, and `query-report` reads a specific revision's report. Its raw program facts, sampled observation and effect verdicts are separate fields.

To cancel a child execution, use its execution ID or supply the original `Start` file to `cancel-start`. The returned disposition comes from Skill Execution. `Requested` means the execution is still settling. After a lost cancellation reply, use `query-execution` with a known ID, or use `recover-start` to discover the admitted execution or cancelled pre-admission identity. To withdraw the whole task, submit an amendment.

For the paired software check, use `read_only_fixture_host` and
`observation_skill_fixture.wasm` from the matching Skill Execution commit.
The provider's [composition check](https://github.com/mimicverse/onboard-skill-execution/blob/main/ci/test_composition.sh)
writes both files to its evidence directory when run through
`ci/check.sh <evidence-directory>`. Place the matching Task API archive beside
the SDK archive, then run this command from `apps/`.

```sh
tests/task-client.sh <skill-sdk.crate> <read_only_fixture_host> <observation_skill_fixture.wasm> <output-directory>
```

Start the released Runtime with `serve --config <profile>` for installed
checks. The paired software check supplies scenario arguments to the fixture
host. The check verifies both archives against the workspace lock and remaps build paths in the emitted binaries. It runs both clients against the provider's Unix socket and uses `curl` to verify Console HTTP replies. It exercises both orchestration modes, reply loss and original disposition recovery, pre-admission and in-flight cancellation, capacity return, withdrawal, choice answers and refuted report readback.

## Open a local simulation

Use the Linux x86-64 computer that will run MuJoCo and display the Console.
The current launcher prints a local URL that you can open in your existing
browser. The Profile's `browser` command is optional and can open that URL
automatically.

For a desktop release, follow the [Linux desktop installation instructions](../docs/simulation.md#安装-linux-桌面发行包)
to verify and unpack the archive, install from its wheelhouse and create the
traversable `runtime` directory with mode `0711`. Single-joint control and
Realtime require `services` and a host supervisor running with effective UID 0.
A Profile without those features or separate service identities can launch
directly.

The launcher prints the local Console URL. Open it in your browser or let a
configured desktop Profile open it. **Change target** selects one target at a
time. Choose **Real robot** and enter the robot’s IP, or choose **Local MuJoCo**
and enter the port printed by the running local launcher.

## Operator Console

With `--motion-actions <profile>`, the Console validates the action file before
opening its listeners and subscriptions. Run `onboard-console check-config
--motion` with the same application arguments to print the SHA-256 of the
parsed file and its action IDs, names, and method versions. The running
`GET /api/motion/actions` reports that same projection. Use the Task preflight separately to check Runtime reachability.

In **Skills**, select one action and click **Run skill**. The assembled motion
file records each action once, using its approved Skill method and object.
For a manual method, use `manual_walk` with its installed initial target or
`manual_transition`. Voice and text use the same method as the skill list.

For an active Walk, use the speed sliders or focus **Walk speed**. The up and
down arrows change forward speed, and the left and right arrows change turn
speed. **Stop** and **X** send zero speed on the same run so the robot keeps
support and remains ready for speed changes. The readback shows the speed
the device adopted. A transition executes once and holds the resulting
posture. Its controls have no Walk speed input.

**Cancel skill** withdraws the original run and requests its return to
support. The page keeps the observed pose after a fall or protective stop
and displays device release independently. Check the original run in **Run
details**. Closing or hiding the tab requests protective settlement. If the
heartbeat stops, the Console uses the configured Control idle interval to
withdraw the original authorization through Skill and check device handback.
A new tab can query original receipts. Set `--control-idle-ms <ms>` for
manual motion using the Task socket. Configure a `--control-scope` only when
the Console also opens a direct Control session.

For a dedicated loopback MuJoCo run started from protected main, pass the
printed Console URL on stdin to the Chromium driver. Use a separate qualified
start pose for each skill. Use `manual-walk` to check keyboard speed and both
zero-speed controls, or `manual-transition` to check the original execution,
subsequent support cycles, and absence of Walk speed controls. Both checks
cancel the original run and confirm device handback. The normal Walk replay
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

**Devices and sensors** lists the body pose, angular velocity, projected gravity,
main camera, left and right tactile images, pressure, and contact for the
current target. Configured rows show the source and reading or its current
status. The **Camera** button beside **Voice** turns the preview on or off.
It shows the configured main camera for the current target. In Local MuJoCo
without a configured main camera, **Camera** opens this computer’s camera
after you allow access. The main camera row shows its configured source and
preview status. With **Voice** off, the preview stays in this tab. With
**Voice** and **Camera** on, Assistant shares frames from the displayed camera
in the current voice turn. Use **Start preview** in a tactile row to view its
configured image stream. Body readings
use the same observation frame as the 3D view when a world-pose source is
configured. On the Board, enable `body_feedback: true` for the Console's
Control observation socket to show angular velocity and projected gravity from
the Fleet sample. The Board reports those values until the producer's stated
expiry in the same boot clock. An invalidated or disconnected observation
clears both values. A row marked **Not configured** has no source in the active Console
configuration. Joint and gimbal feedback appear when their source is available.

Start the installed ARM64 Console as `onboard exec --artifact onboard-console`
with the verified installation selection under the configured Console UID.
See the [board launch procedure](../docs/assembly.md#run-the-board-web-console).
From the operator network, open the RK IP over HTTPS or enter it under **Real
robot** in the Console. The IP must be served by the approved HTTPS ingress
with a trusted certificate for that IP. Console API availability is scoped
by the deployed operator network. Task admission, device control grants and
handback keep their existing lifetimes.

Configure `onboard-console <http-address> [<runtime-socket>] <io-timeout-ms> --http-workers <count>`
with the board's concrete numeric address and a fixed TCP port. Omit the Task
socket when running without task queries or motion. Motion and managed Task
readiness require the Task socket. Set the
`onboard-console` profile entry's `version` to `task-api-v1`, as recorded by
the ARM64 build. Add
`--http-lane-start-port <port>` after the worker count when the profile
enables media or Recorder. The same board address serves those bounded lanes on
consecutive ports starting at that value. Ports are allocated to Camera and
Robot 3D together, each tactile camera in left/right order, each tactile
snapshot stream in name order, and Recorder. Omitted lanes use no ports.
Allow the control port and configured lane ports on the operator network.
Use loopback with automatic ports for local software tests.

To publish the Console through a TLS proxy, set `--public-origin <https-origin>`
and fixed private ports. Run `onboard-console check-config --http-routes` with
the same application arguments to obtain the public origin, private upstream
addresses and hosts, and the enabled lanes' URL prefixes, paths, and methods.
The prefix ends at its private port segment. A reported path ending in a slash
matches descendants. Other paths match exactly.

The proxy validates the public Host, routes each reported prefix to its
private listener, removes exactly that prefix, sets the actual upstream Host,
and preserves the browser's Origin and X-Console-Instance. It rejects unknown
lane prefixes and keeps private listeners reachable only from the proxy.
A same-origin lane GET may omit Origin. Requests that supply Origin and all
writes require the exact Console origin. State-changing requests name the
instance that served the current page. Reload the page if that Console has
restarted.

Each connection has one request and response with a shared I/O deadline.
Requests with a body use an explicit Content-Length. The worker count selects
how many primary connections can be served at once. The host provides the
primary TCP listen queue. Media and Recorder keep independent listeners.
Control scopes and Motion each require at least three primary workers.
This lets a Task read and a Control request run while a separate worker
handles control session close.
Task reads and network writes do not hold the Control session lock. Task
requests and device handback reads have one provider exchange slot each.
Both use the HTTP connection deadline. A handback read can overlap a
withdrawal.
Closing a control session withdraws its ability to submit and leaves the
worker to settle any operation already sent.

**Run history** uses the same lookup logic as the CLI for a run ID or a
binary original request. The run record shows pending choices disclosed by
the Runtime. After a failed
connection check, the page marks the displayed result stale until a lookup
succeeds.

To use text instead of the skill list, open **Run details**, enter a
displayed skill name or its exact ID, and select **Run skill**. Use **Cancel skill**
and **Check original request** to settle the same submission. If a device release
or explicit cancellation is unconfirmed, open **Run details**. **Check device
release** reads the receipts. When Skill Execution reports that recovery is ready,
**Retry device release** retries the original execution. For explicit
cancellation, each click uses the latest confirmed failure on that device
generation. If a reply is lost, **Check device release** reads the existing
receipts. **Run history** shows the original Release, ordinary recovery, explicit
cancellation and each numbered cancellation retry separately. A new run requires
confirmed settlement of the original run.

Set `M3_CONSOLE_BROWSER` to a local Chrome executable when running `tests/task-client.sh` to also exercise the page in Chrome with Node.js. The browser check covers current and historical records, pending choice details and their removal after the provider consumes the events, a lost connection, and a fresh lookup after reconnection.

Enable the grant release panel with `--control-idle-ms <ms> --control-scope joint /absolute/path/to/control.sock <binding> <mode>`. The Console opens the configured Robot Control socket using the pinned SDK. Run it under the UID assigned to the operator source by Robot Control. Open a control session in the browser, then enter the existing grant ID and a new release number from that source's operation namespace. The Console confirms the configured mode on the same provider connection when the browser opens a control session and on each heartbeat. A timely confirmation renews the configured idle period. The browser schedules heartbeats from the previous send time and keeps at most one heartbeat in flight. The HTTP I/O deadline still applies to each request. The provider connection closes when the idle period expires. To reconcile a lost response, enter the same number and choose **Look up release**. The provider returns the disposition, device generation and handback evidence. The Unix service owns source and grant checks. See the [fixed provider check](docs/software-acceptance.md#grant-release) for the software reproduction.

Append `--observation-socket /absolute/path/to/observations.sock` to enable the observation panel. To enable both panels, supply `--control-scope` and `--observation-socket` with distinct paths. Robot Control authorizes the Console process on the observation socket. The process keeps one subscription for its browser sessions and reconnects after the configured I/O interval. The panel shows the provider binding and boot ID, source time, joint feedback, device generation, and the latest receipt. The sample age is unavailable by default. If Onboard places the two processes in the same monotonic clock domain, it can supply `--observation-local-max-age-ms <ms>`. The Console then uses the provider's finish time and checks the boot ID before comparing it with the local monotonic clock. On disconnect the panel reports unknown coverage and clears the disconnected stream's values. See the [observation check](docs/software-acceptance.md#robot-control-observations).

### Camera and Robot 3D

Onboard may add either preview after the task and control arguments.

```sh
--camera-preview <absolute-unix-socket> <stream> <sensor-entity> <max-frame-bytes>
--robot-preview <absolute-model-manifest>
```

Camera preview uses the Hardware Interface camera provider's authorized
`ONBCAM01` subscription. Onboard supplies the endpoint, reader credentials and
expected binding. The provider can serve two separately authorized Linux UIDs
from the same camera stream. Onboard assigns distinct reader UIDs to the
Console and Recorder. A slow reader loses its own subscription. Start and stop
preview from the browser. The Console
drops the subscription after demand expires and clears the current frame on
end of stream or read timeout. It uses local arrival time for display freshness
and keeps the source receive timestamp for inspection. The wire format omits
colorimetry. The display applies an NV12 preview conversion and Recorder keeps
the original pixels.

The Console retains only the latest camera frame. Media uses a separate
listener with a bounded connection backlog and a deadline for each
connection. The media listener sends one response and closes the connection.
It accepts the configured Console origin. Camera I/O and
browser pixel conversion run independently of task lookup and control
handback.

Onboard verifies and installs the model manifest alongside the paired URDF
and binary STL visual meshes. Bind the manifest as an installed artifact
argument. The Console resolves the named files relative to that manifest's
directory, so the same profile works after installation at a different path.
The named files are the only available assets under that directory.
Assets are loaded without external network requests. The manifest also maps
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

Build the board executables with `build/arm64.sh <console|task|recorder|realtime-relay> <cross-gcc> <sysroot> <output-directory>` and the [locked toolchain and sysroot](docs/software-acceptance.md#arm64-board-build).

`onboard-recorder inspect-live <absolute-observation-socket> <io-timeout-ms>` checks an authorized Robot Control observation subscription. The I/O timeout bounds the wait for the first complete Started frame. The command reads one subscription until the provider closes it and emits JSON Lines with its source start, inclusive missing intervals, and final coverage counts. Provider sequence values remain unsigned 64-bit integers, including zero. The first and final records declare the tail unknown. A denied start exits with an error. The inspection ends when the source closes and each new subscription requires a new invocation. It emits coverage diagnostics to stdout. Archive sealing uses the producer's native Protobuf and its descriptor.

`onboard-recorder record <absolute-observation-socket> <io-timeout-ms> <output.mcap>` records one authorized Robot Control subscription to standard MCAP. It embeds the Protobuf descriptor and records the original SDK observation projected as JSON bytes, source time, full-width mixed stream sequence, inclusive gaps and unknown tail. The original frame retains the provider's source identity, sample and receipt details, and transaction or operation identity. The MCAP channel declares the robot-boot epoch and provider boot ID. Both MCAP time fields use source monotonic nanoseconds. The end record carries the last verified source time in its MCAP header. The MCAP header sequence is zero and the Protobuf field carries the full source sequence. Inspection, extraction and export use the Recorder archive reader to verify the recorded clock, sequence and gap fields against the stored source frames. Send SIGINT or SIGTERM to seal the accepted prefix and close the Recorder subscription. The provider can also close its capture permit with `revoke-observation`. The end record identifies the termination and marks the tail unknown in either case. The output is published atomically. A complete prefix from an interrupted process can be inspected with `inspect --prefix`. Disk writes and Protobuf encoding run in the Recorder process beyond the provider's bounded observation queue. Disclosure permissions are resolved separately.


An authorized `BodyFeedback` sample retains its observation interval and validity deadline. A withdrawal retains its stream sequence and a null sample. It has no `source_time_ns`, and its required MCAP header times repeat the last verified source time for indexing.

If Robot Control closes the connection mid-frame after a valid start, `record` publishes the verified prefix with end reason `source_incomplete` and exits with an error. The partial frame is excluded. An incomplete start or invalid complete frame fails without publishing.

Robot Control emits torque-off `TeachingFeedback` and a final `TeachingEnded` on an authorized observation subscription. The Recorder preserves their original bytes. Run `onboard-recorder playback-input <input.mcap> <binding> <teaching-grant> <first-sequence> <last-sequence> <max-bytes>` to convert an inclusive range into the JSON waypoints accepted by Robot Control Playback. The strict archive reader requires a successful Recorder stop, the provider end for the selected binding and grant, and every zero-based sample index up to the provider's required count. The selected sequences must be contiguous and the teaching grant must have a stable joint layout. Times are relative to the first selected batch finish time. Set the byte limit according to the receiving operation budget and reserve space for its request fields. Playback requires a separate grant and Robot Control applies the configured joint limits, retiming and handoff.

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
Task CLI, and Recorder. The fixed Skill Execution and Hardware Interface
archives, source records, and ARM64 link input lock are in `inputs/`.
Set `CARGO_ARCHIVES_FETCH=1`
to fetch checksum-locked public archives when populating the cache.
Set `APPLICATION_CHECK_OUTPUT` to retain the output. Provide
`M3_TASK_RUNTIME` and `M3_TASK_FIXTURE_WASM` to exercise the paired task tests.

```sh
python3.12 -m venv /tmp/onboard-recorder-reader
/tmp/onboard-recorder-reader/bin/python -m pip install --only-binary=:all: --require-hashes -r tests/reader-requirements.txt
CARGO_ARCHIVES_FETCH=1 RECORDER_CHECK_PYTHON=/tmp/onboard-recorder-reader/bin/python tests/check.sh
```

Licensed under [GPL-3.0-only](../LICENSE).

Onboard can run `onboard-recorder serve` as the owner of a private archive directory. The configured Unix socket admits the assigned peer UID. Start and stop accept an opaque numeric recording ID. Inspection reads the actual sealed MCAP for that ID. Waypoint lookup uses the recording ID and original teaching binding and grant to read the entire checked trajectory within the configured byte budget. The service accepts one versioned request per connection and keeps one active capture. A repeated Start for the same ID reads back its current disposition. Configure the Console with `--recorder-control <absolute-socket>` to open the recording panel.

Place the socket in the Recorder service's private, non-preserved Onboard runtime directory and place the archives in its separate durable directory. The Recorder syncs the archive root when reserving a new recording ID and syncs the output file and its parent when sealing without replacement. On restart the service binds a freshly created runtime path and reads existing archives in place. The archive reader verifies the sealed file and syncs both directories before returning an archive result, including when a final file survived a failed directory sync. A directory sync failure rejects that lookup and allows the same ID to be checked again. The Recorder indexes teaching end numbers only after their original frames are written and flushed. The active index is bounded by the control response budget expressed in grant numbers. A repeated teaching stop checks the sealed MCAP for the original binding and grant's provider end frame. Ordinary stop remains available at the index limit, and Playback checks coverage in the sealed archive itself. Sealed archive reads and their responses use one worker and one waiting slot, leaving the capture controls available during a slow archive read.

The Console sends recording requests through a dedicated listener. The listener checks the Console origin and requires the current Console instance for writes. It handles one bounded response per connection and keeps Recorder waits outside the task and control listener.

Onboard can supply separate control entries to one Console with repeated `--control-scope <joint|gimbal|teaching|playback> <absolute-socket> <binding> <mode>` arguments. The page selects a configured entry. Each browser control token applies to its original entry. If the Console sent a complete Acquire request and its outcome is still unknown, the Console uses `QueryAcquire` on the original provider before opening another session. A durable denial or confirmed handback permits the switch. For an absent request, the Console sends the exact original request once the original board deadline has elapsed or the provider reports a different boot. It then reads the original number again to obtain the provider's durable disposition.

When the Console also has a Control connection for the teaching binding, enter the original release number to save teaching or check Playback input. The Recorder listener reads the provider's original reply and uses its confirmed grant for the Recorder request. The panel displays handback and sample coverage separately.

Supply `--gimbal-observation-socket <absolute-socket> <binding>` to display
independently authorized Gimbal feedback without opening a control session.
When a writable `gimbal` scope is configured, its binding supplies the default
and an explicit observation binding must agree with it. The Console checks
the observation stream against the expected binding. It keeps the source timestamp with each pose and reports loss of that stream separately from body feedback.

Use `--tactile-preview <left|right> <socket> <stream> <max-frame-bytes>` for an approved UVC MJPEG provider. Use `--tactile-state <pressure|touch> <socket> <stream> <i2c-bus> <i2c-address>` for an approved tactile snapshot provider. Both arguments can be repeated for distinct sources. The Console verifies the declared source against the provider binding and releases failed subscriptions. Each source uses its own response and deadline on the same page. The pressure panel reports raw counts, millivolts, calibration revision, and optional newtons. The contact panel preserves unknown state, lost events, the original time domains, and the independent strength status.

Pressure and contact panels use the configured stream name as their identity. To display a subset of a contact stream, repeat `--tactile-electrode <stream> <index> <point>` with the configured physical indices and labels. The Console checks the indices when opening the stream and displays each key code from the provider's scan map. Without a selection, the panel displays every physical electrode.
