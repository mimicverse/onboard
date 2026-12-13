<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Verify the Onboard applications

Choose the check for the interface you changed. Test the Web Console, Task CLI or Recorder against its provider. Record the application commit and lockfile, the provider version and digest, the startup configuration and the result.

## Linux release acceptance

Use the fixed Linux x86-64 archive, its installed Profile and the normal launcher. Record the package and executable digests. Repeat from the independently rebuilt archive. Browser and device fixtures exercise software behavior. Keep historical results attached to the bytes and configuration they tested.

| Input | Observe | Pass condition |
| --- | --- | --- |
| Start a configured walk and select **Stop** | Adopted speed and original task | The commanded speed reaches zero and the same task stays active. |
| Open **Single motor** in each bundled starting pose | Configured range, adopted position, measured feedback, and original release | List the 23 body axes and three head axes from Control. Selecting an axis sends no motion command. For each axis, confirm a position change from feedback and its numbered release on the same grant. Record visible, operable, and confirmed axes separately. |
| Select **Reset** in an idle simulation after releasing a motor | Original reset number, world and measured pose | Confirm the selected skill’s initial pose and a single reset. Checking the same number after a refresh must only read the original result. |
| Select **Reset** during a manual simulation skill | Original task, device generation and measured pose | Check handback of the original execution, then the numbered reset and its selected target. Compare the base pose and all 26 joints with the selected skill’s pose. |
| After a skill is interrupted, reset and start another skill on the same page | Reset receipt and next execution | After the pose is confirmed, select Start. Check that the new execution adopts its first command. |
| Lose a reply or reopen **Run history** | Task ID, execution ID and numbered cancellation | The original evidence remains readable. A pending or unconfirmed receipt offers the applicable original lookup or authorized retry. |
| Start with default media settings, then use an approved Assistant configuration | Browser permissions, preview, sharing and transcript | Startup leaves capture off. Camera preview alone sends no Assistant frames. A denied permission offers a way to retry. |
| Disconnect each enabled observation source | Observation values, source label and timestamp | The affected readings expire or clear. Valid independent sources remain available. |

Check both desktop and narrow layouts with keyboard navigation. Confirm the run status is exposed as a live status and that **Run details** contains the original evidence. Record the capabilities actually enabled by the Profile.

## HTTP deadlines and lost replies

The HTTP I/O timeout covers request parsing, upstream provider work, and response delivery. Stall an upstream service and check that the Console returns a readable error before the deadline. Then drop a reply after the original request is saved and recover the outcome by its original ID.

## Task API and out-of-tree install

1. Obtain the matching provider runtime, Task API and Skill SDK. Check the archive and executable digests before building.
2. From `apps/`, run `tests/sdk-consumer.sh --build-only <output-directory>` for an out-of-tree consumer. Verify that the Task API is its only first-party dependency. For the paired check, use the SDK archive, fixture host and Wasm from the [reference task client check](../README.md#reference-task-client).
3. Exercise preflight, submit, query, amend and withdraw on one task. For a two-step method, verify a separate execution ID for each step. Check choices, stale revisions, cancellation before and after admission, capacity return and report readback.
4. Drop a reply after the provider accepts a request. Restart the client and look up the saved original ID. Verify one dispatch and the same task or execution. Also check pre-admission loss, expiry, an unavailable service and an unsupported protocol version.

## Telemetry projection

Feed the Console controlled session changes and timestamps through the documented provider interface. Check what the operator sees in the read-only view.

| Input | Expected view |
| --- | --- |
| A sample from the subscribed source and current generation arrives within the configured freshness interval | Show its value, source and source timestamp as current. |
| The connection drops before the freshness interval elapses | Mark the last sample stale immediately. |
| A connection stays open without fresh data past the configured interval | Mark the last sample stale. |
| The client reconnects and a delayed event from the old generation arrives | Keep the view stale until an accepted sample from the current subscription arrives. |
| The current subscription receives a fresh sample | Show fresh data and the actual source identity and timestamp. |
| The operator closes the Console | Confirm board processes and enabled collection through the provider's lifecycle and status interfaces. |

Run these cases for each supported read-only capability against the exact provider revision under test. Use the Onboard manifest for the matching URDF, mesh and device configuration. Repeat the relevant cases with two valid configurations and an omitted required input through the assembly entry point.

## Grant release and observations

The Console uses the Robot Control SDK directly to submit a grant release and keeps one provider connection for the active browser page. An original-number lookup can use a separate connection. The configured Control idle limit closes the provider connection if a heartbeat fails to complete in time. The HTTP I/O timeout applies to each request independently.

Verify the SDK peer and Console binaries from this checkout (with `ONBOARD_SDK_DIR` set to the absolute directory containing the checksum-verified release SDK `.crate` archives):

```sh
export ONBOARD_SDK_DIR=/absolute/path/to/release-sdks
tests/task-client.sh --console-only "$OUTPUT_DIR"
tests/control-sdk-peer.sh "$OUTPUT_DIR"
```

Compare each browser reply with the provider's record in the desktop MuJoCo simulation. Check a lost reply, a missing or stale session ID, the wrong origin, and a full unsigned operation number. Open a second tab and verify that it gets its own session. After heartbeat expiry, look up the original release from a new tab. A failed handback must remain unconfirmed. Both submission and lookup must reject malformed handback values.

Run `tests/task-client.sh --console-only` from two clean checkouts of the same source and compare the executables with `cmp`. The build prepares a verified directory source for the locked registry archives. It stages the selected local Cargo closure with its original relative paths and uses the executable's unchanged lock.

The optional observation endpoint uses a separate provider socket. Configure the local freshness threshold only when the Console and the source share one monotonic clock domain. The observed boot ID identifies the source. Console keeps the time and marks the age unavailable when it cannot compare clocks.

| Configuration | What to verify |
| --- | --- |
| Observation socket only | The grant panel is absent. Release submission and lookup return HTTP 404. Compare the observed result with the original numbered receipt. |
| Observation and control sockets | Compare the displayed sample and timestamps with the API snapshot. Verify expiry on a quiet connection, immediate staleness after disconnect, a fresh subscription with no inherited values, and subscriber cleanup on exit. Check the release against the original Control receipt. |

## Managed observation recording

Start the fixed Robot Control runtime with the assembly's effective profile. Give the Recorder and Console their own collection sockets and explicit stream permissions. Give each process its assigned observation socket.

```sh
"$ONBOARD_RECORDER" record "$RECORDER_SOCKET" 3000 "$ARCHIVE"
```

Submit known events through the authorized control client. Exercise each way capture can end.

- **Permission withdrawn.** Run `revoke-observation --config "$CONTROL_CONFIG" "$RECORDER_SOCKET"` on the provider. Recorder must publish the archive and exit. The Console must still receive the original numbered outcome. A new capture on the revoked socket must fail.
- **Recorder stopped.** In a fresh run, send SIGTERM while the authorized stream is idle. Check the sealed prefix for the Recorder stop reason. The Console must still receive control outcomes, and the same permitted socket must accept a new Recorder subscription.
- **No data at startup.** A silent observation endpoint must time out within the configured startup budget and leave no archive.
- **Disk write fails.** In a separate run, restrict the capture volume. The provider must still settle the control operation.

Read the MCAP with both `inspect` and an independent Protobuf reader. Check the start frame, source times, original transaction or operation ID, full sequence, recorded gaps and unknown tail.

## Media archive and disclosure

Use a synthetic NV12 stream and pose recording for the MCAP format check. Verify both channels with an independent Protobuf reader. It exercises `extract` on the pose topic, confirms the derived shard contains only its channel, and checks byte-for-byte reproduction with an equivalent chunked source. Corrupt, unfinished and ambiguous source archives fail without publishing a shard.

For live camera acceptance, subscribe through the camera producer's authorized endpoint configured by Onboard. Verify the source binding and generation, negotiated frame layout, original sequence, driver timestamp domain and capture gaps against the producer. Exercise stream interruption and bounded capture under Recorder backpressure. Keep the fixture results as evidence for the local format and writer.

For export acceptance, collect through the producer's capture grant and obtain the separate disclosure decisions applicable to the selected destination, purpose and data. Recheck them before an initial send or resume. If image disclosure is withdrawn, close the old transfer and rebuild using the remaining pose data. Verify that a partial acknowledgement for the old transfer cannot authorize reuse and that delivery requires the destination's complete receipt for the new manifest. Use a whole-channel shard only when every retained element is covered by the disclosure decisions.
