<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Verify the Onboard applications

Choose the check for the interface you changed. Test the Web Console, Task CLI or Recorder against its provider. Record the application commit and lockfile, the provider version and digest, the startup configuration and the result.

## HTTP deadlines and lost replies

The HTTP I/O timeout covers the entire connection, from reading headers to writing the response. The Console reserves the smaller of 25 ms or one eighth of that budget to send its reply. Request bodies and upstream work share the rest. Stall an upstream service and check that the Console returns a readable error before the deadline. Then drop a reply after the original request is saved and recover the outcome by its original ID.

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

## Grant release

The Console uses the Robot Control SDK directly to submit a grant release and keeps one provider connection for the active browser page. An original-number lookup can use a separate connection. The configured Control idle limit closes the provider connection if a heartbeat fails to complete in time. The HTTP I/O timeout applies to each request independently.

Use the managed Robot Control executable and its `robot-control.build.json`. Set `CONTROL_SOURCE` to a matching [Robot Control checkout](https://github.com/mimicverse/onboard-robot-control). The runner checks the executable digest, matched public Control SDK and fixture digest. Build the SDK peer from this checkout. The check starts Console and uses Node.js and Chrome to exercise the grant panel.

```sh
sha256sum --check "$CONTROL_ARTIFACT_CHECKSUMS"
CONTROL_DEVICE_FIXTURE="$CONTROL_SOURCE/ci/fixtures/hd1910_device.py"
tests/task-client.sh --console-only "$OUTPUT_DIR"
tests/control-sdk-peer.sh "$OUTPUT_DIR"
python3 -B tests/control-console.py "$CONTROL_EXECUTABLE" "$CONTROL_BUILD_RECORD" \
  "$CONTROL_DEVICE_FIXTURE" "$OUTPUT_DIR/control-sdk-peer" \
  "$OUTPUT_DIR/onboard-console" "$CHROME" "$EVIDENCE_DIR" --release
```

Set `CONTROL_SERVICE_RUNNER` to the QEMU command and sysroot arguments when the supplied executable is ARM64 and the host is x86-64. The SDK peer runs on the host and connects to the managed service over its local socket.

Compare each browser reply with the provider’s record. Try a lost reply, a missing or stale session ID, the wrong origin and a full unsigned operation number. Open a second tab and verify that it gets its own session. After heartbeat expiry, look up the original release from a new tab. A failed handback must remain unconfirmed. Both submission and lookup must reject malformed handback values.

Use the [ARM64 board build](#arm64-board-build) for the installed check.
Launch the Console through Onboard's board installation and configure its provider socket. In a browser on another network endpoint, exercise grant
release, original-number lookup, and media and Recorder isolation. Verify that
a different Host or Origin cannot dispatch a request and that the browser
does not need a board-side tool on its own host.

Run `tests/task-client.sh --console-only` from two clean checkouts of the same source and compare the executables with `cmp`. The build prepares a verified directory source for the locked registry archives. It stages the selected local Cargo closure with its original relative paths and uses the executable's unchanged lock.

## Robot Control observations

Reuse the managed Control executable, device fixture and SDK peer from the grant release check. The optional observation endpoint uses a separate provider socket. Configure the local freshness threshold only when the Console and the source share one monotonic clock domain. The observed boot ID identifies the source. Console keeps the time and marks the age unavailable when it cannot compare clocks.

```sh
python3 -B tests/control-console.py "$CONTROL_EXECUTABLE" "$CONTROL_BUILD_RECORD" \
  "$CONTROL_DEVICE_FIXTURE" "$OUTPUT_DIR/control-sdk-peer" \
  "$OUTPUT_DIR/onboard-console" "$CHROME" "$OBSERVATION_EVIDENCE_DIR" --observations
```

Run the real Console against the provider’s PTY fixture in two configurations.

| Configuration | What to verify |
| --- | --- |
| Observation socket only | The grant panel is absent. Release submission and lookup return HTTP 404. Submit a release through the provider fixture and compare the observed result with the original numbered receipt. |
| Observation and control sockets | Compare the displayed sample and timestamps with the API snapshot. Verify expiry on a quiet connection, immediate staleness after disconnect, a fresh subscription with no inherited values, and subscriber cleanup on exit. Check the release against the original Control receipt. |

Use the Recorder co-run below to check simultaneous subscribers.

## Live Recorder inspection

The Recorder and Console share the application consumer that uses the Robot Control SDK. The provider owns the subscription and its authorization. Live inspection checks coverage through the normal Recorder executable. The standard archive path uses the producer's authorized native Protobuf and descriptor.

```sh
python3 -B tests/recorder-live.py "$CONTROL_EXECUTABLE" "$CONTROL_BUILD_RECORD" \
  "$CONTROL_DEVICE_FIXTURE" "$OUTPUT_DIR/control-sdk-peer" "$ONBOARD_RECORDER" \
  "$ONBOARD_CONSOLE" "$CHROME" "$RECORDER_EVIDENCE_DIR" native
```

Run again with `withdraw` in a fresh evidence directory. The runner calls the managed service's `revoke-observation` command. Recorder reports an unknown tail and exits upon withdrawal, and Console still receives the subsequent original release. The `clock` mode starts the same executable in a separate Linux time namespace. Chrome verifies the original timestamp and unavailable sample age with and without a matching boot ID.

## ARM64 board build

Prepare the pinned Rust toolchain and its `aarch64-unknown-linux-gnu` target. The locked cross compiler is Ubuntu `gcc-15-aarch64-linux-gnu 15.2.0-16ubuntu1cross1` with `binutils-aarch64-linux-gnu 2.46-3ubuntu2.1`. Prepare an AArch64 Rocky Linux 9 sysroot from `glibc-2.34-290.el9_9`, `glibc-devel-2.34-290.el9_9` and `libgcc-11.5.0-17.el9_9`. Use Rocky's merged `/usr` layout with `/lib` and `/lib64` resolving to `usr/lib` and `usr/lib64` inside the sysroot. The command checks the exact compiler, linker, startup objects and libraries listed in [the link input lock](../inputs/arm64-link-inputs.sha256). [Rocky Linux 9 package repositories](https://download.rockylinux.org/pub/rocky/9/)

Populate the Cargo archive cache before going offline. Run the build from two clean checkouts with separate Cargo caches and temporary directories and compare the executables with `cmp`.

```sh
build/arm64.sh console "$CROSS_GCC" "$ARM64_SYSROOT" "$OUTPUT/console"
build/arm64.sh task "$CROSS_GCC" "$ARM64_SYSROOT" "$OUTPUT/task"
build/arm64.sh recorder "$CROSS_GCC" "$ARM64_SYSROOT" "$OUTPUT/recorder"
```

### Verify the resulting binaries

The build uses the verified archive directory as Cargo's registry source and remaps the path that Cargo passes to rustc. Its output includes the ELF requirements, link input paths and executable digest. Run the resulting ELF with the real AArch64 loader from the sysroot, verify its loaded library paths and exercise `tests/recorder.py` with the pinned Python reader. Run the live observation case with the chosen Robot Control package and the actual runtime libraries selected by Onboard. The Rocky loader check qualifies the 2.34 compatibility floor. The installed board configuration has its own runtime acceptance.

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
