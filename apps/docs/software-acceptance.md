<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Software acceptance

Bind each run to the Application commit and lockfile, the provider's contract version, source commit and artifact digest, and the configuration used to start the processes. Record the commands and results with the candidate.

The configured HTTP I/O timeout bounds the complete connection, including header reads and the response write. The Console reserves up to 25 milliseconds from that budget for local response writes, capped at one eighth of the configured timeout for shorter connections. Request bodies and upstream work share the earlier cutoff. Check that a stalled upstream returns a readable error within the configured total, and that a lost reply after an original request has been retained can be recovered by the same identity.

## Task API and out-of-tree install

The CLI uses Skill Execution's separately packaged Task API for preflight, submission, amendment, withdrawal, choice answers, task lookup, and original request recovery. The API supplies the request and reply types, original identity, admission window, versioned transport, and failure codes. The CLI also uses the matching Skill Execution SDK for child execution operations.

1. Obtain the Skill Execution candidate's published Task API binding and matching Runtime. Verify the archive and Runtime digests and supported contract versions before building Application.
2. In a fresh workspace outside the checkout, build the direct Task API consumer with `tests/sdk-consumer.sh --build-only <output-directory>`. Verify that the Task API is the sole first-party dependency in its locked graph. To exercise the script's paired mode, pass the matched Task API archive and the same fixture host and Wasm used by the [reference task client check](../README.md#reference-task-client).
3. Start the matching Runtime using its published assembly input. Run the consumer through submit, query, amend and withdraw. Bind assertions to the Task API's accepted identity and revisions. Run the reference CLI through the application-driven two-step path on one task with separate execution IDs. Check stale revisions, original revision readback after reply loss, early and in-flight child cancellation, and capacity return through the authoritative API. Compare raw facts, sampled observation and verdicts on a refuted report. Exercise a pending choice through CLI and Console lookup, answer using the provider event ID and typed option, and compare the recovered receipt to the accepted revision and consumed event. Requery the task after completion to confirm the pending choice has cleared.
4. Intercept the response after the real service has accepted a request. Restart the client and query with the original scope, operation and saved request ID. Verify that the authoritative task or execution matches the accepted one and that the dispatch count is one. Also drop a request before admission and query an expired identity. Display the provider's distinct dispositions for unaccepted, expired and pending reconciliation. If the service is unreachable, keep the original request available for the next query.
5. Connect the same consumer binary to a service with an unsupported contract version and exercise the error through the public entry point. Preserve the configured provider endpoint and identity across reconnects. Exercise both caller-driven and executor-driven progression as their published contracts become available.

## Telemetry projection

Drive the Console's read-only view over the documented provider interface using controlled session changes and timestamps. Assert against rendered values and status.

| Input | Expected view |
| --- | --- |
| A sample from the subscribed source and current generation arrives within the configured freshness interval | Show its value, source and source timestamp as current. |
| The connection drops before the freshness interval elapses | Mark the last sample stale immediately. |
| A connection stays open without fresh data past the configured interval | Mark the last sample stale. |
| The client reconnects and a delayed event from the old generation arrives | Keep the view stale until an accepted sample from the current subscription arrives. |
| The current subscription receives a fresh sample | Show fresh data and the actual source identity and timestamp. |
| The operator closes the Console | Confirm board processes and enabled collection through the provider's lifecycle and status interfaces. |

Run the projection cases against each supported read-only capability when its fixed provider candidate is available. Use the Onboard manifest for the matching URDF, mesh and device configuration. Repeat the relevant cases with two valid configurations and an omitted required input through the assembly entry point.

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

The check compares the exact browser reply and readback to the provider's original outcome. It covers lost HTTP replies, writes from a previous Console instance, missing control-session identifiers,
an incorrect origin, and the full unsigned operation number. A second page cannot renew an existing control session or send with its identifier absent. When the heartbeat stops, the next page must open a new session. The old page's session identifier then fails while the original release remains queryable. A real negative handback remains unconfirmed. The fixture changes only its boolean to a string in the provider response and checks that both release and lookup reject it.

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

The check uses the provider's PTY fixture and the real Console executable. It runs with only the observation socket and with both sockets. It compares the displayed sample identity and source time with the API snapshot. It verifies expiry during an open connection, disconnection, a fresh subscription without inherited values, and release of the idle subscriber when the Console exits. It compares the observed release outcome against the same original numbered receipt through the control service. In the observation-only run, the provider fixture submits the release directly. The Console omits the grant release panel and returns HTTP 404 for release submission and lookup. Use the Recorder co-run to check simultaneous access separately.


## Live Recorder inspection

The Recorder and Console share the application consumer that uses the Robot Control SDK. The provider owns the subscription and its authorization. Live inspection checks coverage through the normal Recorder executable. The standard archive path uses the producer's authorized native Protobuf and descriptor.

```sh
python3 -B tests/recorder-live.py "$CONTROL_EXECUTABLE" "$CONTROL_BUILD_RECORD" \
  "$CONTROL_DEVICE_FIXTURE" "$OUTPUT_DIR/control-sdk-peer" "$ONBOARD_RECORDER" \
  "$ONBOARD_CONSOLE" "$CHROME" "$RECORDER_EVIDENCE_DIR" native
```

Run again with `withdraw` in a fresh evidence directory. The runner calls the managed service's `revoke-observation` command. Recorder reports an unknown tail and exits upon withdrawal, and Console still receives the subsequent original release. The `clock` mode starts the same executable in a separate Linux time namespace. Chrome verifies the original timestamp and unavailable sample age with and without a matching boot ID.

## ARM64 board build

Prepare the pinned Rust toolchain and its `aarch64-unknown-linux-gnu` target. The locked cross compiler is Ubuntu `gcc-15-aarch64-linux-gnu 15.2.0-16ubuntu1cross1` with `binutils-aarch64-linux-gnu 2.46-3ubuntu2.1`. Prepare an AArch64 Rocky Linux 9 sysroot from `glibc-2.34-290.el9_9`, `glibc-devel-2.34-290.el9_9` and `libgcc-11.5.0-17.el9_9`. Use Rocky's merged `/usr` layout with `/lib` and `/lib64` resolving to `usr/lib` and `usr/lib64` inside the sysroot. The command checks the exact compiler, linker, startup objects and libraries listed in [the link input lock](../inputs/arm64-link-inputs.sha256). [Rocky Linux 9 package repositories](https://dl.rockylinux.org/pub/rocky/9/)

Populate the Cargo archive cache before going offline. Run the build from two clean checkouts with separate Cargo caches and temporary directories and compare the executables with `cmp`.

```sh
build/arm64.sh console "$CROSS_GCC" "$ARM64_SYSROOT" "$OUTPUT/console"
build/arm64.sh task "$CROSS_GCC" "$ARM64_SYSROOT" "$OUTPUT/task"
build/arm64.sh recorder "$CROSS_GCC" "$ARM64_SYSROOT" "$OUTPUT/recorder"
```

The build uses the verified archive directory as Cargo's registry source and remaps the path that Cargo passes to rustc. Its output includes the ELF requirements, link input paths and executable digest. Run the resulting ELF with the real AArch64 loader from the sysroot, verify its loaded library paths and exercise `tests/recorder.py` with the pinned Python reader. Run the live observation case with the chosen Robot Control package and the actual runtime libraries selected by Onboard. The Rocky loader check qualifies the 2.34 compatibility floor. The installed board configuration has its own runtime acceptance.

## Managed observation recording

Start the fixed Robot Control runtime with the assembly's effective profile. Give the Recorder and Console their own collection sockets and explicit stream permissions. Give each process its assigned observation socket.

```sh
"$ONBOARD_RECORDER" record "$RECORDER_SOCKET" 3000 "$ARCHIVE"
```

While recording, submit known events through the authorized control client. Use the provider's `revoke-observation --config "$CONTROL_CONFIG" "$RECORDER_SOCKET"` command to close the capture. Verify Recorder exits and publishes the archive and that Console still receives the original numbered outcome. A new capture on the revoked socket must fail. In a fresh run, send SIGTERM to the Recorder while its authorized stream is idle. Verify the prefix seals with the recorder stop reason, the Console still receives control outcomes, and a new Recorder subscription on the same permitted socket is admitted. A silent observation endpoint must fail within the configured startup budget and leave no archive. Check the MCAP with `inspect` and an independent Protobuf reader. Read back the start frame, source times and transaction or operation identity, full sequence, recorded gaps, and unknown tail. Restrict the capture volume in a separate run to exercise write failure while the provider still settles the control operation.

## Media archive and disclosure

The formal MCAP check seals a synthetic NV12 stream alongside pose and verifies both with an independent Protobuf reader. It exercises `extract` on the pose topic, confirms the derived shard contains only its channel, and checks byte-for-byte reproduction with an equivalent chunked source. Corrupt, unfinished and ambiguous source archives fail without publishing a shard.

For live camera acceptance, subscribe through the camera producer's authorized endpoint configured by Onboard. Verify the source binding and generation, negotiated frame layout, original sequence, driver timestamp domain and capture gaps against the producer. Exercise stream interruption and bounded capture under Recorder backpressure. Keep the fixture results as evidence for the local format and writer.

For export acceptance, collect through the producer's capture grant and obtain the separate disclosure decisions applicable to the selected destination, purpose and data. Recheck them before an initial send or resume. If image disclosure is withdrawn, close the old transfer and rebuild using the remaining pose data. Verify that a partial acknowledgement for the old transfer cannot authorize reuse and that delivery requires the destination's complete receipt for the new manifest. Use a whole-channel shard only when every retained element is covered by the disclosure decisions.
