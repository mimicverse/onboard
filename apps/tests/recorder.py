# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

import json
import os
from pathlib import Path
import signal
import socket
from struct import pack
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from google.protobuf.descriptor_pb2 import FileDescriptorProto, FileDescriptorSet
from google.protobuf.descriptor_pool import DescriptorPool
from google.protobuf.message_factory import GetMessageClass
from mcap.reader import NonSeekingReader
from mcap.writer import CompressionType, Writer
from mcap_protobuf.decoder import DecoderFactory

from control_wire import listen, packet

if not __debug__:
    raise SystemExit("CI verification scripts must not run under Python optimized mode (-O)")


def check_quiesce_peer(executable: Path, directory: Path) -> None:
    endpoint = directory / "managed-recorder.sock"
    pid, uid = os.getpid(), os.getuid()
    with socket.socket(socket.AF_UNIX) as listener:
        listener.bind(str(endpoint))
        listener.listen()
        listener.settimeout(3)
        for expected_pid, expected_uid in ((pid, uid), (pid + 1, uid), (pid, uid + 1)):
            matches = (expected_pid, expected_uid) == (pid, uid)
            with subprocess.Popen(
                [executable, "quiesce", endpoint, "1500", str(expected_pid), str(expected_uid), "741"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            ) as process:
                connection, _ = listener.accept()
                with connection:
                    connection.settimeout(3)
                    if matches:
                        with connection.makefile("rb") as stream:
                            assert stream.read(8) == b"ONBREC01"
                            size = int.from_bytes(stream.read(4), "big")
                            assert json.loads(stream.read(size)) == {"Quiesce": {"id": 741, "finish": None}}
                        response = b'{"Quiescence":{"Waiting":{"id":741}}}'
                        connection.sendall(b"ONBREC01" + pack(">I", len(response)) + response)
                    else:
                        assert connection.recv(1) == b"", "Recorder quiesce wrote to an unapproved listener"
                output, error = process.communicate(timeout=3)
                if matches:
                    assert process.returncode == 0, error
                    assert json.loads(output) == {"Waiting": {"id": 741}}
                else:
                    assert process.returncode != 0 and output == b""
                    assert b"different process or UID" in error, error
    endpoint.unlink()


def check_recorder(executable: Path, directory: Path) -> None:
    check_quiesce_peer(executable, directory)
    descriptor = FileDescriptorProto(name="sample.proto", package="fixture", syntax="proto3")
    sample = descriptor.message_type.add(name="Sample")
    sample.field.add(name="label", number=1, type=9, label=1)
    pool = DescriptorPool()
    pool.Add(descriptor)
    sample_type = GetMessageClass(pool.FindMessageTypeByName("fixture.Sample"))
    schema = FileDescriptorSet(file=[descriptor]).SerializeToString()
    (directory / "sample.desc").write_bytes(schema)

    expected = [
        ("/fixture/a", 41, 300, 250, "fixture-session-alpha"),
        ("/fixture/b", 8, 100, 90, "fixture-session-bravo"),
        ("/fixture/a", 43, 400, 350, "fixture-session-charlie"),
    ]
    manifest = {
        "channels": [
            {
                "topic": topic,
                "message_type": "fixture.Sample",
                "descriptor_set": "sample.desc",
                "metadata": {"source": topic},
            }
            for topic in ("/fixture/a", "/fixture/b")
        ],
        "messages": [],
    }
    for index, (topic, sequence, log_time, publish_time, label) in enumerate(expected):
        payload = f"{index}.pb"
        (directory / payload).write_bytes(sample_type(label=label).SerializeToString())
        manifest["messages"].append(
            {
                "topic": topic,
                "sequence": sequence,
                "log_time_ns": log_time,
                "publish_time_ns": publish_time,
                "payload": payload,
            }
        )
    manifest_path = directory / "manifest.json"
    manifest_path.write_text(json.dumps(manifest) + "\n", encoding="utf-8")
    archive = directory / "recording.mcap"

    def invoke(*args, error=None):
        result = subprocess.run([executable, *args], capture_output=True, text=True, timeout=30)
        if error is None:
            assert result.returncode == 0, result.stderr
        else:
            assert result.returncode != 0, result
            assert error in result.stderr, result.stderr
        return result.stdout

    invoke("seal", manifest_path, archive)
    check_torn_observation(invoke, directory, executable)
    check_media_extraction(invoke, directory)
    subprocess.run(
        [sys.executable, "-B", Path(__file__).with_name("recorder_export.py"), executable, directory / "capture"],
        check=True,
    )
    summary = json.loads(invoke("inspect", archive))
    assert summary["messages"] == 3, summary
    counts = {channel["topic"]: channel["messages"] for channel in summary["channels"].values()}
    assert counts == {"/fixture/a": 2, "/fixture/b": 1}, summary
    gap = summary["channels"]["1"]["sequence_coverage"]
    assert gap == {
        "forward_jumps": 1, "skipped_values": 1, "repeated_or_decreasing": 0,
        "zero_sequences": 0, "first_jump": {"after": 41, "before": 43},
        "observed_span": {
            "first": 41, "last": 43, "distinct_values": 2, "missing_values": 1,
            "duplicate_sequences": 0, "backfilled_sequences": 0,
            "first_missing": {"after": 41, "before": 43},
            "missing_intervals": [{"first": 42, "last": 42}],
        },
    }, summary
    contiguous = {**manifest, "messages": [dict(item) for item in manifest["messages"]]}
    contiguous["messages"][0]["sequence"] = 42
    contiguous_manifest = directory / "contiguous.json"
    contiguous_manifest.write_text(json.dumps(contiguous) + "\n", encoding="utf-8")
    contiguous_archive = directory / "contiguous.mcap"
    invoke("seal", contiguous_manifest, contiguous_archive)
    contiguous_summary = json.loads(invoke("inspect", contiguous_archive))
    assert contiguous_summary["channels"]["1"]["sequence_coverage"] == {
        "forward_jumps": 0, "skipped_values": 0, "repeated_or_decreasing": 0,
        "zero_sequences": 0,
        "observed_span": {
            "first": 42, "last": 43, "distinct_values": 2, "missing_values": 0,
            "duplicate_sequences": 0, "backfilled_sequences": 0,
            "missing_intervals": [],
        },
    }, contiguous_summary
    assert summary["channels"]["2"] == contiguous_summary["channels"]["2"]

    def inspect_sequences(name, sequences):
        archive = directory / f"{name}.mcap"
        with archive.open("wb") as output:
            writer = Writer(output, compression=CompressionType.NONE)
            writer.start()
            schema_id = writer.register_schema("fixture.Sample", "protobuf", schema)
            channel_id = writer.register_channel("/fixture/sequence", "protobuf", schema_id)
            payload = (directory / "0.pb").read_bytes()
            for sequence in sequences:
                writer.add_message(channel_id, 30, payload, 20, sequence)
            writer.finish()
        with archive.open("rb") as stream:
            reader = NonSeekingReader(stream, validate_crcs=True)
            assert [message.sequence for _, _, message in reader.iter_messages(log_time_order=False)] == sequences
        return json.loads(invoke("inspect", archive))["channels"]["1"]["sequence_coverage"]

    assert inspect_sequences("irregular-sequence", [41, 41, 39, 0, 43, 44]) == {
        "forward_jumps": 0, "skipped_values": 0, "repeated_or_decreasing": 2,
        "zero_sequences": 1, "observed_span": None,
    }
    missing = inspect_sequences("remaining-gap", [41, 43, 42, 43, 45])
    recovered = inspect_sequences("recovered-gap", [41, 43, 42, 44, 45])
    assert missing.pop("observed_span") == {
        "first": 41, "last": 45, "distinct_values": 4, "missing_values": 1,
        "duplicate_sequences": 1, "backfilled_sequences": 1,
        "first_missing": {"after": 43, "before": 45},
        "missing_intervals": [{"first": 44, "last": 44}],
    }
    assert recovered.pop("observed_span") == {
        "first": 41, "last": 45, "distinct_values": 5, "missing_values": 0,
        "duplicate_sequences": 0, "backfilled_sequences": 1,
        "missing_intervals": [],
    }
    assert missing == recovered
    for sequences, second_missing in (([41, 43, 45, 46], 44), ([41, 43, 44, 46], 45)):
        span = inspect_sequences(f"multiple-gaps-{second_missing}", sequences)["observed_span"]
        assert span["missing_values"] == 2, span
        assert span["missing_intervals"] == [
            {"first": 42, "last": 42}, {"first": second_missing, "last": second_missing},
        ], span
    extreme = inspect_sequences("sparse-sequence-range", [1, 2**32 - 1])["observed_span"]
    assert extreme["missing_values"] == 2**32 - 3, extreme
    assert extreme["missing_intervals"] == [{"first": 2, "last": 2**32 - 2}], extreme

    with archive.open("rb") as stream:
        reader = NonSeekingReader(stream, validate_crcs=True, decoder_factories=[DecoderFactory()])
        actual = []
        for index, (entry, channel, message, sample) in enumerate(
            reader.iter_decoded_messages(log_time_order=False)
        ):
            assert entry.data == schema, entry
            assert channel.metadata == {"source": channel.topic}, channel
            assert message.data == (directory / f"{index}.pb").read_bytes()
            actual.append(
                (channel.topic, message.sequence, message.log_time, message.publish_time, sample.label)
            )
        assert actual == expected, actual

    original = archive.read_bytes()
    invoke("seal", manifest_path, archive, error="Publish archive")
    assert archive.read_bytes() == original

    source = directory / "seal-inputs"
    nested = source / "nested"
    nested.mkdir(parents=True)
    os.mkfifo(source / "pipe")
    (source / "outside").symlink_to(directory, target_is_directory=True)
    for name in ("sample.desc", "0.pb", "1.pb", "2.pb"):
        (nested / name).write_bytes((directory / name).read_bytes())
    candidate = json.loads(manifest_path.read_bytes())
    for channel in candidate["channels"]:
        channel["descriptor_set"] = "nested/sample.desc"
    for event in candidate["messages"]:
        event["payload"] = "nested/" + event["payload"]
    candidate_path = source / "manifest.json"
    candidate_path.write_text(json.dumps(candidate), encoding="utf-8")
    invoke("seal", candidate_path, source / "nested.mcap")
    for item, field, name, kind in (
        (candidate["channels"][0], "descriptor_set", "sample.desc", "descriptor set"),
        (candidate["messages"][0], "payload", "0.pb", "payload"),
    ):
        link = source / name
        link.symlink_to(directory / name)
        for index, (path, reason) in enumerate((
            (str(directory / name), "path must be relative"),
            (f"../{name}", "path escapes"),
            (f"outside/{name}", "path contains a symlink"),
            (name, "path contains a symlink"),
            ("nested", "path must name a regular file"),
            ("pipe", "path must name a regular file"),
        )):
            item[field] = path
            candidate_path.write_text(json.dumps(candidate), encoding="utf-8")
            rejected = source / f"rejected-{field}-{index}.mcap"
            invoke("seal", candidate_path, rejected, error=f"{kind} {reason}")
            assert not rejected.exists()
        item[field] = f"nested/{name}"
    print("Recorder seal rejected absolute paths, parent traversal, symlinks and non-files.")

    manifest["messages"][-1]["payload"] = "absent.pb"
    incomplete_manifest = directory / "missing-payload.json"
    incomplete_manifest.write_text(json.dumps(manifest) + "\n", encoding="utf-8")
    rejected = directory / "missing-payload.mcap"
    invoke("seal", incomplete_manifest, rejected, error="Read payload")
    assert not rejected.exists()

    (directory / "malformed.pb").write_bytes(b"\x0a\x05ab")
    manifest["messages"][-1]["payload"] = "malformed.pb"
    malformed_manifest = directory / "malformed-payload.json"
    malformed_manifest.write_text(json.dumps(manifest) + "\n", encoding="utf-8")
    rejected = directory / "malformed-payload.mcap"
    invoke("seal", malformed_manifest, rejected, error="on channel /fixture/a at sequence 43")
    assert not rejected.exists()

    for payload_name in ("0.pb", "malformed.pb"):
        external = directory / f"chunked-{payload_name}.mcap"
        with external.open("wb") as output:
            writer = Writer(output, compression=CompressionType.NONE)
            writer.start()
            schema_id = writer.register_schema("fixture.Sample", "protobuf", schema)
            channel_id = writer.register_channel("/fixture/external", "protobuf", schema_id)
            writer.add_message(channel_id, 30, (directory / payload_name).read_bytes(), 20, 10)
            writer.finish()
        if payload_name == "0.pb":
            assert json.loads(invoke("inspect", external))["messages"] == 1
            chunk_corrupt = directory / "chunked-corrupt.mcap"
            chunk_corrupt.write_bytes(
                external.read_bytes().replace(b"fixture-session-alpha", b"fixture-session-Alpha", 1)
            )
            assert not invoke("inspect", chunk_corrupt, error="CRC")
        else:
            assert not invoke("inspect", external, error="Decode Protobuf payload")

    truncated = directory / "truncated.mcap"
    truncated.write_bytes(original[:-1])
    assert not invoke("inspect", truncated, error="Read archive")
    footer_prefix = json.loads(invoke("inspect", "--prefix", truncated))
    assert footer_prefix["messages"] == summary["messages"]
    assert footer_prefix["incomplete"] == {"tail_coverage": "unknown", "data_crc_validated": True}

    interrupted = directory / "interrupted.mcap"
    last_payload = (directory / "2.pb").read_bytes()
    interrupted.write_bytes(original[: original.index(last_payload) + 1])
    assert not invoke("inspect", interrupted, error="Read archive")
    observed = json.loads(invoke("inspect", "--prefix", interrupted))
    assert observed["messages"] == 2
    assert observed["incomplete"] == {"tail_coverage": "unknown", "data_crc_validated": False}
    assert {
        channel["topic"]: channel["last_recorded_sequence"]
        for channel in observed["channels"].values()
    } == {"/fixture/a": 41, "/fixture/b": 8}

    corrupt = directory / "corrupt.mcap"
    corrupt.write_bytes(original.replace(b"fixture-session-alpha", b"fixture-session-Alpha", 1))
    assert not invoke("inspect", corrupt, error="CRC")
    assert not invoke("inspect", "--prefix", corrupt, error="CRC")
    magic = b"\x89MCAP0\r\n"
    header = pack("<BQII", 1, 8, 0, 0)
    data_end = pack("<BQI", 15, 4, 0)
    footer = pack("<BQQQI", 2, 20, 0, 0, 0)
    for name, records, error in (
        ("empty", header + data_end + footer, None),
        ("no-header", data_end + footer, "Header record"),
        ("no-data-end", header + footer, "DataEnd record"),
    ):
        framing = directory / f"{name}.mcap"
        framing.write_bytes(magic + records + magic)
        result = invoke("inspect", framing, error=error)
        if error is None:
            assert json.loads(result)["messages"] == 0
        else:
            assert not result

    missing_header = directory / "incomplete-header.mcap"
    missing_header.write_bytes(magic + header[:-1])
    assert not invoke("inspect", "--prefix", missing_header, error="Read archive")

    print(json.dumps(summary))
    print("Independent MCAP and Protobuf reader matched all three samples.")
    print("Sequence coverage distinguishes missing, backfilled, duplicate and unavailable values.")
    print("Archive publication, required records, section and chunk CRCs, and payload checks passed.")
    print("Incomplete archive inspection reported the readable prefix and unknown tail coverage.")


def check_torn_observation(invoke, directory: Path, executable: Path) -> None:
    stream = directory / "observation-input.jsonl"
    hold = directory / "hold-observations"

    def observe(peer):
        for frame in stream.read_bytes().splitlines(keepends=True):
            if frame.endswith(b"\n"):
                peer.sendall(packet(frame[:-1]))
            else:
                peer.sendall(packet(frame, missing=1))
        if hold.exists():
            peer.recv(1)

    with TemporaryDirectory(prefix="onboard-observation-") as runtime:
        with listen(Path(runtime) / "observations.sock", observe) as endpoint:
            check_observation_stream(invoke, directory, executable, endpoint, stream, hold)


def check_observation_stream(invoke, directory, executable, endpoint, stream, hold):
    start = b'{"Started":{"binding":"fixture","started_at":{"boot":"fixture-boot","ns":1},"next_sequence":0}}'
    feedback = (b'{"Feedback":{"sequence":0,"transaction":{"generation":1,"request":1},'
                b'"started_at":{"boot":"fixture-boot","ns":1},"finished_at":{"boot":"fixture-boot","ns":2},'
                b'"synchronized":true,"samples":[]}}')
    arguments = ("record", endpoint, "3000")
    output = directory / "interrupted-observations.mcap"
    stream.write_bytes(b"\n".join((start, feedback, b'{"Receipt":{"sequence":1,')))
    invoke(*arguments, output, error="Incomplete Robot Control observation")
    summary = json.loads(invoke("inspect", output))
    assert summary["channels"]["1"]["source_coverage"] == {
        "first_expected_sequence": 0, "last_sequence": 0, "missing_intervals": [],
        "end_reason": "source_incomplete", "tail_coverage": "unknown",
    }
    with output.open("rb") as source:
        reader = NonSeekingReader(source, validate_crcs=True, decoder_factories=[DecoderFactory()])
        messages = list(reader.iter_decoded_messages(log_time_order=False))
    assert [row.decoded_message.source_json for row in messages] == [start, feedback, b""]
    assert messages[-1].message.log_time == 2 and messages[-1].decoded_message.tail_unknown

    stream.write_bytes(b"\n".join((start, feedback, b"")))
    hold.touch()
    try:
        prefix = interrupted_writer(executable, directory, endpoint, feedback)
    finally:
        hold.unlink()
    invoke("inspect", prefix, error="Read archive")
    observed = json.loads(invoke("inspect", "--prefix", prefix))
    assert observed["messages"] == 2, observed
    assert observed["incomplete"] == {"tail_coverage": "unknown", "data_crc_validated": False}
    with prefix.open("rb") as source:
        reader = NonSeekingReader(source, decoder_factories=[DecoderFactory()])
        messages = reader.iter_decoded_messages(log_time_order=False)
        assert [next(messages).decoded_message.source_json for _ in range(2)] == [start, feedback]
    print("The killed writer left a readable MCAP prefix and no published archive.")

    for data, error in (
        (start[:10], "Incomplete Robot Control observation"),
        (b"\n".join((start, feedback, b"{}", b"")), "Read Robot Control observation"),
    ):
        rejected = directory / "rejected-observations.mcap"
        stream.write_bytes(data)
        invoke(*arguments, rejected, error=error)
        assert not rejected.exists()
    print("Recorder sealed the verified prefix of a torn observation stream and reported failure.")

    grant, first = 2**64 - 1, 2**53 + 1
    def stamp(ns):
        return {"boot": "fixture-boot", "ns": ns}

    start = {"Started": {"binding": "fixture", "started_at": stamp(10), "next_sequence": first}}
    samples = [
        {"TeachingFeedback": {
            "sequence": first + offset * 2, "binding": "fixture", "grant": grant,
            "sample_index": offset,
            "started_at": stamp(51 + offset * 100), "finished_at": stamp(54 + offset * 100),
            "synchronized": True, "samples": [[17, "elbow", {"Measured": {
                "first_observed_at": stamp(52 + offset * 100),
                "last_observed_at": stamp(53 + offset * 100),
                "position_rad": rad, "velocity_rad_per_s": 0,
                "torque_enabled": False, "alarm": False,
            }}]],
        }}
        for offset, rad in ((0, 0.125), (1, -0.25))
    ]
    gimbal = {"GimbalFeedback": {
        "sequence": first + 1, "grant": 19, "device_generation": 2**64 - 2,
        "device_frame_sequence": 17, "observed_at": stamp(100),
        "state": 1, "active_axis": 0, "calibrated_mask": 3, "fault": 0,
        "uptime_ms": 120, "last_request_sequence": 18,
        "estimate": {"yaw_deg": 5.0, "pitch_deg": -2.0, "yaw_rate_deg_per_s": 1.25},
    }}
    events = (samples[0], gimbal, samples[1])
    end = {"sequence": first + 3, "binding": "fixture", "grant": grant,
           "ended_at": stamp(160), "required_samples": 2}

    def encode(frames):
        return [json.dumps(frame).encode() for frame in frames]

    expected = encode((start, *events, {"TeachingEnded": end}))
    complete = b"\n".join((*expected, b""))
    teaching = directory / "teaching.mcap"
    def stop_capture(path, encoded):
        stream.write_bytes(b"\n".join((*encoded, b"")))
        hold.touch()
        try:
            with subprocess.Popen([executable, *arguments, path]) as writer:
                try:
                    deadline = monotonic() + 5
                    while True:
                        partials = directory.glob(".tmp*")
                        if any(json.loads(invoke("inspect", "--prefix", partial))["messages"] == len(encoded)
                               for partial in partials if partial.stat().st_size):
                            break
                        assert writer.poll() is None and monotonic() < deadline, "Teaching capture did not retain its frames"
                        sleep(0.01)
                    writer.terminate()
                    assert writer.wait(timeout=5) == 0
                finally:
                    if writer.poll() is None:
                        writer.kill()
        finally:
            hold.unlink()

    stop_capture(teaching, expected)
    coverage = json.loads(invoke("inspect", teaching))["channels"]["1"]["source_coverage"]
    assert coverage["missing_intervals"] == []
    assert coverage["end_reason"] == "recorder_stopped"
    assert coverage["tail_coverage"] == "unknown"
    extracted = directory / "teaching-extracted.mcap"
    invoke("extract", teaching, "/robot-control/observations", extracted)
    with extracted.open("rb") as source:
        reader = NonSeekingReader(source, validate_crcs=True, decoder_factories=[DecoderFactory()])
        captured = [row.decoded_message.source_json for row in reader.iter_decoded_messages(log_time_order=False)]
        assert captured[-1] == b""
        assert list(map(json.loads, captured[:-1])) == list(map(json.loads, expected))
    selected = ["fixture", str(grant), str(first), str(first + 2)]
    waypoints = invoke("playback-input", extracted, *selected, "2048")
    assert json.loads(waypoints) == [
        {"elapsed_ns": 0, "positions": [{"joint": "elbow", "position_rad": 0.125}]},
        {"elapsed_ns": 100, "positions": [{"joint": "elbow", "position_rad": -0.25}]},
    ]
    exact = len(waypoints.removesuffix("\n"))
    assert invoke("playback-input", teaching, *selected, str(exact)) == waypoints
    assert not invoke("playback-input", teaching, *selected, str(exact - 1), error="exceeds the byte limit")
    for binding, wrong_grant in (("fixture", "2"), ("foreign-binding", str(grant))):
        assert not invoke("playback-input", teaching, binding, wrong_grant, *selected[2:], "2048",
                          error="does not belong to the teaching binding and grant")
    assert not invoke("playback-input", teaching, "fixture", str(grant), str(first), str(first + 3), "2048",
                      error="complete selected teaching range")
    other_grant = grant - 1
    other_samples = [
        {"TeachingFeedback": dict(frame["TeachingFeedback"], grant=other_grant)}
        for frame in samples
    ]
    check_teaching_service(
        executable, directory, endpoint, stream, hold, grant, other_grant,
        b"\n".join((*encode((start, *events)), b"")),
        complete,
        b"\n".join((*encode((start, other_samples[0], gimbal, other_samples[1],
                             {"TeachingEnded": dict(end, grant=other_grant)})), b"")),
    )
    for name, frames, error in (
        ("required-tail", (start, *events, {"TeachingEnded": dict(end, required_samples=3)}),
         "does not confirm complete sample coverage"),
        ("absent-end", (start, *events), "lacks the provider teaching end"),
        ("foreign-end", (start, *events, {"TeachingEnded": dict(end, grant=1)}),
         "lacks the provider teaching end"),
        ("missing-index", (start, samples[0], gimbal,
                           {"TeachingFeedback": dict(samples[1]["TeachingFeedback"], sample_index=2)},
                           {"TeachingEnded": dict(end, required_samples=3)}),
         "missing or unexpected samples"),
    ):
        partial = directory / f"teaching-{name}.mcap"
        stop_capture(partial, encode(frames))
        assert json.loads(invoke("inspect", partial))["messages"] == len(frames) + 1
        assert not invoke("playback-input", partial, *selected, "2048", error=error)
    truncated = directory / "teaching-truncated.mcap"
    truncated.write_bytes(teaching.read_bytes()[:-1])
    assert not invoke("playback-input", truncated, *selected, "2048", error="Read archive")
    for filename, source, record_error, reason in (
        ("teaching-eof.mcap", complete, None, "source_closed"),
        ("teaching-torn.mcap", b"\n".join((*expected[:3], expected[3][:30])),
         "Incomplete Robot Control observation", "source_incomplete"),
    ):
        capture = directory / filename
        stream.write_bytes(source)
        invoke(*arguments, capture, error=record_error)
        ended = json.loads(invoke("inspect", capture))["channels"]["1"]["source_coverage"]
        assert ended["end_reason"] == reason and ended["tail_coverage"] == "unknown"
        assert not invoke("playback-input", capture, *selected, "2048",
                          error="requires a capture ended by the Recorder stop operation")
    samples[0]["TeachingFeedback"]["binding"] = "foreign-binding"
    stream.write_text("\n".join(json.dumps(frame) for frame in (start, *samples)) + "\n")
    rejected = directory / "teaching-wrong-binding.mcap"
    invoke(*arguments, rejected, error="Teaching feedback does not match the observation source")
    assert not rejected.exists()
    print("Recorder preserved the teaching source and required provider-confirmed sample coverage.")


def check_teaching_service(executable, directory, observations, stream, hold, grant, other_grant,
                           without_end, first_capture, second_capture):
    root = directory / "service-archives"
    root.mkdir()

    def call(command, **fields):
        payload = json.dumps({command: fields}).encode()
        with socket.socket(socket.AF_UNIX) as connection:
            connection.settimeout(5)
            connection.connect(str(endpoint))
            connection.sendall(b"ONBREC01" + pack(">I", len(payload)) + payload)
            with connection.makefile("rb") as reply:
                assert reply.read(8) == b"ONBREC01"
                size = int.from_bytes(reply.read(4), "big")
                return json.loads(reply.read(size))

    def wait_for_archived(id, **teaching):
        deadline = monotonic() + 5
        while True:
            if teaching:
                reply = call("StopTeaching", id=id, **teaching)
            else:
                reply = call("Inspect", id=id)
            if isinstance(reply, dict) and "Archived" in reply:
                return reply
            assert reply in ("AwaitingTeachingEnd", "Stopping") and monotonic() < deadline, reply
            sleep(0.01)

    with TemporaryDirectory() as runtime, subprocess.Popen([
        executable, "serve", (endpoint := Path(runtime) / "recorder.sock"), root,
        observations, str(os.getuid()), "3000", "2048",
    ]) as service:
        try:
            deadline = monotonic() + 5
            while not endpoint.exists():
                assert service.poll() is None and monotonic() < deadline, "Recorder service did not bind"
                sleep(0.01)
            authorization = call("Quiesce", id=None, finish=None)
            assert "distinct from the client UID" in authorization.get("Rejected", ""), authorization
            hold.touch()
            sealed = []
            for id, original, frames in ((1, grant, first_capture), (2, other_grant, second_capture)):
                stream.write_bytes(frames)
                assert call("Start", id=id) == "Recording"
                teaching = dict(binding="fixture", grant=original)
                reply = wait_for_archived(id, **teaching)
                archive = root / str(id) / "observations.mcap"
                sealed.append((archive, archive.read_bytes()))
                assert call("StopTeaching", id=id, **teaching) == reply
                assert call("Inspect", id=id) == reply
                assert call("Start", id=id) == reply
                assert "Waypoints" in call("Waypoints", id=id, **teaching)

            stream.write_bytes(without_end)
            assert call("Start", id=3) == "Recording"
            assert call("Stop", id=3) == "Stopping"
            wait_for_archived(3)
            for id, binding, foreign in ((1, "fixture", other_grant), (2, "fixture", grant),
                                         (1, "foreign-binding", grant), (3, "fixture", grant)):
                reply = call("StopTeaching", id=id, binding=binding, grant=foreign)
                assert "binding and grant" in reply.get("Rejected", ""), reply

            for archive, original in sealed:
                assert archive.read_bytes() == original
            archive, original = sealed[0]
            archive.write_bytes(original[:-1])
            reply = call("StopTeaching", id=1, binding="fixture", grant=grant)
            assert "Read archive" in reply.get("Rejected", ""), reply
            archive.write_bytes(original)
        finally:
            hold.unlink(missing_ok=True)
            service.terminate()
    print("Recorder service confirmed sealed teaching by original binding and grant under strict inspection.")


def check_media_extraction(invoke, directory: Path) -> None:
    fixture = directory / "capture"
    fixture.mkdir()

    def message_type(name, field, kind):
        file = FileDescriptorProto(name=f"{name}.proto", package="fixture", syntax="proto3")
        file.message_type.add(name=name).field.add(name=field, number=1, type=kind, label=1)
        (fixture / f"{name}.desc").write_bytes(FileDescriptorSet(file=[file]).SerializeToString())
        pool = DescriptorPool()
        pool.Add(file)
        return GetMessageClass(pool.FindMessageTypeByName(f"fixture.{name}"))

    image_type = message_type("Image", "pixels", 12)
    pose_type = message_type("Pose", "radians", 1)
    image_topic, pose_topic = "/fixture/image", "/fixture/pose"
    clock = {"clock_epoch": "robot-boot", "clock_boot_id": "fixture-boot"}
    channels = [
        {
            "topic": image_topic,
            "message_type": "fixture.Image",
            "descriptor_set": "Image.desc",
            "metadata": {**clock, "fourcc": "NV12", "width": "4", "height": "2"},
        },
        {
            "topic": pose_topic,
            "message_type": "fixture.Pose",
            "descriptor_set": "Pose.desc",
            "metadata": clock,
        },
    ]
    # Two 4-by-2 NV12 frames, interleaved with the independent pose stream.
    frames = (b"frame-one-12", b"frame-two-12")
    media_time = 2**53 + 1
    events = [
        (image_topic, 2**32 - 4, media_time, media_time, image_type(pixels=frames[0])),
        (pose_topic, 7, 200, 190, pose_type(radians=1.25)),
        (image_topic, 2**32 - 2, media_time + 2, media_time + 2, image_type(pixels=frames[1])),
    ]
    manifest = {"channels": channels, "messages": []}
    for index, (topic, sequence, log, published, message) in enumerate(events):
        payload = f"{index}.pb"
        (fixture / payload).write_bytes(message.SerializeToString())
        manifest["messages"].append(
            {
                "topic": topic, "sequence": sequence, "log_time_ns": log,
                "publish_time_ns": published, "payload": payload,
            }
        )
    (fixture / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    mixed = fixture / "mixed.mcap"
    invoke("seal", fixture / "manifest.json", mixed)

    def read(archive):
        with archive.open("rb") as stream:
            reader = NonSeekingReader(stream, validate_crcs=True, decoder_factories=[DecoderFactory()])
            messages = []
            for _, channel, message, decoded in reader.iter_decoded_messages(log_time_order=False):
                assert message.data == decoded.SerializeToString()
                messages.append((
                    channel.topic, message.sequence, message.log_time, message.publish_time,
                    message.data, channel.metadata,
                ))
            return messages

    expected = [
        (
            topic, sequence, log, published, message.SerializeToString(),
            next(channel["metadata"] for channel in channels if channel["topic"] == topic),
        )
        for topic, sequence, log, published, message in events
    ]
    assert read(mixed) == expected
    summary = json.loads(invoke("inspect", mixed))
    assert summary["channels"]["1"]["sequence_coverage"]["observed_span"]["missing_intervals"] == [
        {"first": 2**32 - 3, "last": 2**32 - 3}
    ]
    original = mixed.read_bytes()
    pose = fixture / "pose.mcap"
    invoke("extract", mixed, pose_topic, pose)
    assert read(pose) == [expected[1]]
    image = fixture / "image.mcap"
    invoke("extract", mixed, image_topic, image)
    assert read(image) == [expected[0], expected[2]]
    assert all(frame not in pose.read_bytes() for frame in frames)
    assert mixed.read_bytes() == original

    def write_chunked(archive, duplicate):
        with archive.open("wb") as output:
            writer = Writer(output, compression=CompressionType.NONE)
            writer.start()
            ids = {}
            for channel in channels:
                schema = (fixture / channel["descriptor_set"]).read_bytes()
                schema_id = writer.register_schema(channel["message_type"], "protobuf", schema)
                ids[channel["topic"]] = writer.register_channel(
                    channel["topic"], "protobuf", schema_id, channel["metadata"],
                )
            for topic, sequence, log, published, message in events:
                writer.add_message(ids[topic], log, message.SerializeToString(), published, sequence)
            writer.add_attachment(12, 12, "image-attachment", "application/octet-stream", frames[0])
            if duplicate:
                another = writer.register_channel(
                    pose_topic, "protobuf", schema_id, {**clock, "clock_boot_id": "other-boot"},
                )
                if duplicate == "with-message":
                    writer.add_message(another, 203, events[1][4].SerializeToString(), 193, 8)
            writer.finish()

    chunked = fixture / "chunked.mcap"
    write_chunked(chunked, duplicate=None)
    rebuilt = fixture / "rebuilt.mcap"
    invoke("extract", chunked, pose_topic, rebuilt)
    assert rebuilt.read_bytes() == pose.read_bytes()
    assert read(rebuilt) == [expected[1]]

    duplicate = fixture / "duplicate.mcap"
    write_chunked(duplicate, duplicate="with-message")
    empty_duplicate = fixture / "empty-duplicate.mcap"
    write_chunked(empty_duplicate, duplicate="empty")
    corrupt = fixture / "corrupt.mcap"
    corrupt.write_bytes(original.replace(frames[1], frames[1].upper(), 1))
    truncated = fixture / "truncated.mcap"
    truncated.write_bytes(original[:-1])
    denied = fixture / "unpublished.mcap"
    for source, topic, error in (
        (duplicate, pose_topic, "Topic has multiple source channels"),
        (empty_duplicate, pose_topic, "Topic has multiple source channels"),
        (corrupt, pose_topic, "CRC"),
        (truncated, pose_topic, "Read archive"),
        (mixed, "/fixture/unknown", "No messages on selected topic"),
    ):
        invoke("extract", source, topic, denied, error=error)
        assert not denied.exists()
    invoke("extract", mixed, image_topic, pose, error="Archive destination already exists")
    assert read(pose) == [expected[1]]
    print("Independent MCAP reader verified native image frames and an unchanged pose shard after narrowing.")


def interrupted_writer(executable: Path, directory: Path, endpoint: Path, feedback: bytes) -> Path:
    output_dir = directory / "killed-writer"
    output_dir.mkdir()
    destination = output_dir / "recording.mcap"
    with subprocess.Popen([executable, "record", endpoint, "10000", destination]) as writer:
        try:
            deadline = monotonic() + 5
            while True:
                partials = list(output_dir.iterdir())
                if partials and feedback in partials[0].read_bytes():
                    break
                assert writer.poll() is None, "Recorder exited before writing a prefix"
                assert monotonic() < deadline, "Recorder did not write its first message"
                sleep(0.01)
        finally:
            writer.kill()
    assert writer.returncode == -signal.SIGKILL
    assert not destination.exists()
    (prefix,) = partials
    evidence = directory / "killed-prefix.mcap"
    prefix.rename(evidence)
    return evidence


if __name__ == "__main__":
    recorder = Path(sys.argv[1]).resolve()
    if len(sys.argv) == 3:
        evidence = Path(sys.argv[2]).resolve()
        evidence.mkdir()
        check_recorder(recorder, evidence)
    else:
        with TemporaryDirectory() as scratch:
            check_recorder(recorder, Path(scratch))
