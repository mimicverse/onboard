<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Recorder export v1

Before exporting, obtain permission to disclose the selected Protobuf channels for the stated purpose and destination. Use a sealed MCAP recording that passes strict inspection and an export profile that identifies the authority and receiver. The source’s collection and retention policy applies throughout the transfer.

Set `PROFILE` to the export profile and `RECORDING` to the sealed MCAP file.

```sh
onboard-recorder export "$PROFILE" "$RECORDING"
```

The profile specifies the purpose, receiver, expected peer UIDs and private staging directory. The Recorder uses the configured principal to connect over Unix sockets.

## Profile

- `scope` — `experience_id`, `source_sha256`, `destination` and `purpose`. The source SHA-256 binds the sealed archive to the experience named in all requests.
- `producers` — Map from exact MCAP topic to the endpoint of the producer that can authorize disclosure of the entire channel, including its schema, metadata, timing and payload.
- `asset_service` — Endpoint for the user trust domain. It is required when a producer identifies personal data in an allowed channel.
- `receiver` — Endpoint that owns durable active exports, complete shards and receipts for the configured destination.
- `staging_directory` — Absolute directory owned by the Recorder principal for temporary copies and the scope lock.
- `max_staging_bytes` — Positive limit for the source snapshot and all derived shards together.
- `io_timeout_ms` — Positive I/O deadline for each service connection.

Set a distinct absolute `socket` and Linux `uid` for each authority and the receiver. Recorder checks the peer UID. Service owners restrict socket access and authenticate clients. Disclosure applies to a whole channel, including metadata and timing. If only some fields may leave the device, publish an authorized projection first.

Recorder verifies the source, takes a snapshot and extracts one shard per selected channel. Each shard has a `topic`, SHA-256 and byte length. The manifest lists the scope and the shards in topic order. Hash its compact UTF-8 JSON with keys sorted recursively. Use lowercase hexadecimal for SHA-256.

## Service exchange

Each control message is UTF-8 JSON preceded by a little-endian 32-bit length in bytes. A frame is at most 131072 bytes. Requests use `{"version":1,"request":{...}}` with an `operation` in the request. Replies use `{"version":1,"response":{...}}` with a `result` in the response. Each operation uses a fresh connection. The `put` exchange also carries the raw shard on that connection.

| Operation | Request fields | Response fields |
| --- | --- | --- |
| `authorize` | `scope`, `shard` | `decision` result with identical `scope` and `shard`, plus `grant`. The grant has `decision` equal to `allow`, `deny` or `unavailable`. An allow also supplies `personal_data`. |
| `begin` | `manifest`, `manifest_sha256` | `active` with the selected `transfer` identity, the same manifest hash, an array `present` of complete shard hashes verified for the scope, and an optional `receipt`. |
| `put` | `transfer`, `manifest_sha256`, shard `sha256` | `ready` with the same three fields authorizes the byte stream for that transfer. After current disclosure is confirmed, exactly the declared shard bytes follow. `stored` echoes the same identity after complete length, digest and durable storage verification. |
| `complete` | `transfer`, `manifest_sha256` | `complete` with a durable `receipt` after the receiver verifies every shard in the current manifest. |

### Resume an interrupted export

Run the same command with the same profile and recording. The receiver keeps the transfer state. On a retry it can return the existing receipt or reuse complete shards it verified for that scope. The receiver lists only complete, verified shards in `present`. Recorder sends an incomplete shard again from the beginning.

Recorder checks permission when it selects channels, after the receiver accepts an upload and before it completes an export or returns a recovered receipt. If permission is unknown, the export pauses. If permission narrows, a new manifest retires the old transfer atomically. The receiver rejects uploads under the old ID. If no channels remain, it retires the transfer without issuing a receipt.

| Exit | Result |
| --- | --- |
| 0 | `delivered`, with the complete receipt for the current manifest. |
| 75 | `paused` when authorization cannot be established, `no_authorized_data` when all channels are denied, or `pending_reconciliation` when transfer or receipt status needs a retry. |
| Other | Invalid local input or inconsistent protocol data. |

## Software verification

From `apps/`, run `tests/check.sh`. The checks exercise the CLI over Unix sockets using a synthetic MCAP and a receiver with persistent SQLite storage. They cover incomplete uploads, changing permissions, retired transfers and recovery of a lost receipt after restart. A deployed system uses the authorities and receiver in its own profile.
