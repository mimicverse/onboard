# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Verify the Recorder export client with separate Unix services and synthetic MCAP."""

from contextlib import ExitStack, closing, contextmanager
from hashlib import sha256
import json
import os
from pathlib import Path
import socket
import sqlite3
from struct import pack, unpack
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic, sleep

if not __debug__:
    raise SystemExit("CI verification scripts must not run under Python optimized mode (-O)")


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()


def digest(value):
    return sha256(value).hexdigest()


def read_request(stream):
    length, = unpack("<I", stream.read(4))
    assert 0 < length <= 128 * 1024
    message = json.loads(stream.read(length))
    assert message["version"] == 1
    return message["request"]


def send_frame(peer, body):
    data = canonical(body)
    peer.sendall(pack("<I", len(data)) + data)


def reply(peer, result, **fields):
    send_frame(peer, {"version": 1, "response": {"result": result, **fields}})


def authority(peer, request, state, role, seen):
    assert request["operation"] == "authorize"
    scope, shard = request["scope"], request["shard"]
    policy = json.loads(state.read_bytes())
    decision = policy.get(shard["topic"], "deny")
    key = (scope["experience_id"], shard["topic"], decision)
    seen[key] = seen.get(key, 0) + 1
    if decision == "allow_once":
        decision = "allow" if seen[key] == 1 else "deny"
    elif isinstance(decision, int):
        # A numeric fixture policy allows that many checks before becoming unavailable.
        decision = "allow" if seen[key] <= decision else "unavailable"
    grant = {"decision": decision}
    if decision == "allow":
        grant["personal_data"] = role == "producer" and shard["topic"] == "/fixture/image"
    reply(peer, "decision", scope=scope, shard=shard, grant=grant)


def receiver(peer, stream, request, db, state):
    operation = request["operation"]
    sha = request["manifest_sha256"]
    if operation == "begin":
        manifest = request["manifest"]
        assert digest(canonical(manifest)) == sha
        key = canonical(manifest["scope"])
        active = db.execute(
            "SELECT id, sha, receipt FROM transfer WHERE scope = ? AND active = 1", (key,),
        ).fetchone()
        if active is None or active[1] != sha:
            with db:
                db.execute("UPDATE transfer SET active = 0 WHERE scope = ?", (key,))
                row = db.execute(
                    "INSERT INTO transfer(scope, sha, manifest, active) VALUES (?, ?, ?, 1)",
                    (key, sha, canonical(manifest)),
                )
            transfer, receipt = row.lastrowid, None
        else:
            transfer, _, receipt = active
        present = [
            shard["sha256"] for shard in manifest["shards"]
            if db.execute("SELECT 1 FROM shard WHERE scope = ? AND sha = ? AND bytes = ?",
                          (key, shard["sha256"], shard["bytes"])).fetchone()
        ]
        reply(peer, "active", transfer=str(transfer), manifest_sha256=sha, present=present,
              receipt=json.loads(receipt) if receipt else None)
        return

    transfer = request["transfer"]
    record = db.execute(
        "SELECT scope, manifest, receipt FROM transfer WHERE id = ? AND sha = ? AND active = 1",
        (transfer, sha),
    ).fetchone()
    if record is None:
        return
    key, manifest, receipt = record
    manifest = json.loads(manifest)
    fault = state.read_text().strip()
    if operation == "put":
        shard, = (item for item in manifest["shards"] if item["sha256"] == request["sha256"])
        identity = {"transfer": transfer, "manifest_sha256": sha, "sha256": shard["sha256"]}
        reply(peer, "ready", **identity)
        if fault == "partial":
            prefix = stream.read(shard["bytes"] // 2)
            with db:
                db.execute("INSERT INTO discarded_prefix VALUES (?, ?, ?)", (transfer, shard["sha256"], prefix))
            return
        data = stream.read(shard["bytes"])
        if len(data) != shard["bytes"] or digest(data) != shard["sha256"]:
            return
        with db:
            db.execute("INSERT OR IGNORE INTO shard VALUES (?, ?, ?, ?)",
                       (key, shard["sha256"], shard["bytes"], data))
            db.execute("INSERT INTO put VALUES (?, ?)", (transfer, shard["sha256"]))
        reply(peer, "stored", **identity)
    else:
        assert operation == "complete" and manifest["shards"]
        assert all(db.execute("SELECT 1 FROM shard WHERE scope = ? AND sha = ? AND bytes = ?",
                              (key, shard["sha256"], shard["bytes"])).fetchone()
                   for shard in manifest["shards"])
        if receipt is None:
            receipt = canonical({"transfer": transfer, "manifest_sha256": sha, "scope": manifest["scope"]})
            with db:
                db.execute("UPDATE transfer SET receipt = ? WHERE id = ?", (receipt, transfer))
        if fault != "lost_receipt":
            reply(peer, "complete", receipt=json.loads(receipt))


def serve(role, endpoint, state, database):
    with ExitStack() as stack:
        listener = stack.enter_context(socket.socket(socket.AF_UNIX))
        if role == "receiver":
            db = stack.enter_context(closing(sqlite3.connect(database)))
            db.executescript("""
                CREATE TABLE IF NOT EXISTS transfer (
                    id INTEGER PRIMARY KEY, scope BLOB, sha TEXT, manifest BLOB, active INTEGER, receipt BLOB
                );
                CREATE TABLE IF NOT EXISTS shard (
                    scope BLOB, sha TEXT, bytes INTEGER, content BLOB, PRIMARY KEY (scope, sha)
                );
                CREATE TABLE IF NOT EXISTS put (transfer INTEGER, sha TEXT);
                CREATE TABLE IF NOT EXISTS discarded_prefix (transfer INTEGER, sha TEXT, content BLOB);
            """)
        listener.bind(str(endpoint))
        listener.listen()
        seen = {}
        while True:
            with listener.accept()[0] as peer, peer.makefile("rb") as stream:
                peer.settimeout(4)
                try:
                    request = read_request(stream)
                    if role == "receiver":
                        receiver(peer, stream, request, db, state)
                    else:
                        authority(peer, request, state, role, seen)
                except (BrokenPipeError, ConnectionResetError, TimeoutError):
                    continue


@contextmanager
def service(role, endpoint, state, result):
    with (result / f"{role}.log").open("ab") as log, subprocess.Popen(
        [sys.executable, "-B", __file__, "--serve", role, endpoint, state, result / "receiver.sqlite"],
        stderr=log,
    ) as child:
        try:
            deadline = monotonic() + 3
            while not endpoint.is_socket():
                assert child.poll() is None and monotonic() < deadline
                sleep(.01)
            yield
        finally:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=3)
            endpoint.unlink(missing_ok=True)


def exercise(executable, fixture, socket_dir):
    result = fixture / "export"
    result.mkdir()
    staging = result / "staging"
    staging.mkdir(mode=0o700)
    source = fixture / "mixed.mcap"
    pose = (fixture / "pose.mcap").read_bytes()
    original = digest(source.read_bytes())
    scope = {"experience_id": "fixture-experience", "source_sha256": original,
             "destination": "fixture-destination", "purpose": "fixture-purpose"}
    image_topic, pose_topic = "/fixture/image", "/fixture/pose"
    image_reference = result / "image-reference.mcap"
    subprocess.run([executable, "extract", source, image_topic, image_reference], check=True, timeout=15)
    image_bytes = image_reference.read_bytes()
    paths = {name: socket_dir / f"{name}.sock" for name in ("producer", "asset", "receiver")}
    address = {name: {"socket": str(path), "uid": os.getuid()} for name, path in paths.items()}
    producer, asset, faults = (result / name for name in ("producer.json", "asset.json", "faults.txt"))
    producer.write_bytes(canonical({image_topic: "allow", pose_topic: "allow"}))
    asset.write_bytes(canonical({image_topic: "allow"}))
    profile = {
        "scope": scope, "producers": {image_topic: address["producer"], pose_topic: address["producer"]},
        "asset_service": address["asset"], "receiver": address["receiver"], "staging_directory": str(staging),
        "max_staging_bytes": 1 << 20, "io_timeout_ms": 4000,
    }
    config = result / "profile.json"

    def run(status, code=75, settings=None):
        config.write_bytes(canonical(settings or profile))
        process = subprocess.run([executable, "export", config, source], capture_output=True, timeout=15)
        assert process.returncode == code, (status, process)
        reply = json.loads(process.stdout)
        assert reply["status"] == status, reply
        return reply

    with ExitStack() as authorities:
        authorities.enter_context(service("producer", paths["producer"], producer, result))
        authorities.enter_context(service("asset", paths["asset"], asset, result))
        faults.write_text("partial")
        with service("receiver", paths["receiver"], faults, result), closing(sqlite3.connect(result / "receiver.sqlite")) as db:
            missing_asset = {**profile, "asset_service": None}
            run("paused", settings=missing_asset)
            assert db.execute("SELECT COUNT(*) FROM transfer").fetchone() == (0,)
            config.write_bytes(canonical({**profile, "max_staging_bytes": source.stat().st_size + 1}))
            too_large = subprocess.run([executable, "export", config, source], capture_output=True, timeout=15)
            assert too_large.returncode == 1 and b"staging budget" in too_large.stderr
            assert db.execute("SELECT COUNT(*) FROM transfer").fetchone() == (0,)
            exact_budget = source.stat().st_size + len(image_bytes) + len(pose)
            config.write_bytes(canonical({**profile, "max_staging_bytes": exact_budget - 1}))
            over_budget = subprocess.run([executable, "export", config, source], capture_output=True, timeout=15)
            assert over_budget.returncode == 1 and b"staging budget" in over_budget.stderr
            assert db.execute("SELECT COUNT(*) FROM transfer").fetchone() == (0,)
            before = run("pending_reconciliation", settings={**profile, "max_staging_bytes": exact_budget})
            old_id, old_sha, original_manifest = db.execute("SELECT id, sha, manifest FROM transfer").fetchone()
            assert old_sha == before["manifest_sha256"]
            assert json.loads(original_manifest)["shards"] == [
                {"topic": topic, "bytes": len(data), "sha256": digest(data)}
                for topic, data in ((image_topic, image_bytes), (pose_topic, pose))
            ]
            image = json.loads(original_manifest)["shards"][0]
            prefix, = db.execute("SELECT content FROM discarded_prefix").fetchone()
            assert 0 < len(prefix) < len(image_bytes) and db.execute("SELECT COUNT(*) FROM shard").fetchone() == (0,)

            asset.write_bytes(canonical({image_topic: "unavailable"}))
            run("paused")
            assert db.execute("SELECT id FROM transfer WHERE active = 1").fetchone() == (old_id,)
            asset.write_bytes(canonical({image_topic: "deny"}))
            faults.write_text("lost_receipt")
            after = run("pending_reconciliation")
            new_id, new_sha, new_manifest, recorded = db.execute(
                "SELECT id, sha, manifest, receipt FROM transfer WHERE active = 1",
            ).fetchone()
            assert new_id != old_id and old_sha != new_sha == after["manifest_sha256"]
            assert json.loads(new_manifest)["shards"] == [{"topic": pose_topic, "bytes": len(pose), "sha256": digest(pose)}]
            assert db.execute("SELECT sha, content FROM shard").fetchall() == [(digest(pose), pose)]
            with socket.socket(socket.AF_UNIX) as stale:
                stale.settimeout(3)
                stale.connect(str(paths["receiver"]))
                send_frame(stale, {"version": 1, "request": {"operation": "put", "transfer": str(old_id),
                           "manifest_sha256": old_sha, "sha256": image["sha256"]}})
                assert stale.recv(1) == b""

        faults.write_text("")
        with service("receiver", paths["receiver"], faults, result), closing(sqlite3.connect(result / "receiver.sqlite")) as db:
            readback = run("delivered", code=0)
            assert readback["receipt"] == json.loads(recorded)
            assert db.execute("SELECT transfer, sha FROM put").fetchall() == [(new_id, digest(pose))]
            producer.write_bytes(canonical({pose_topic: "allow_once"}))
            settings = {**profile, "scope": {**scope, "experience_id": "withdraw-before-bytes"},
                        "producers": {pose_topic: address["producer"]}}
            run("no_authorized_data", settings=settings)
            assert db.execute("SELECT transfer, sha FROM put").fetchall() == [(new_id, digest(pose))]
            assert json.loads(db.execute("SELECT manifest FROM transfer WHERE id = (SELECT MAX(id) FROM transfer)")
                              .fetchone()[0])["shards"] == []

            settings = {**profile, "scope": {**scope, "experience_id": "permit-lost-before-bytes"},
                        "producers": {pose_topic: address["producer"]}}
            producer.write_bytes(canonical({pose_topic: 1}))
            before_bytes = run("paused", settings=settings)
            assert db.execute("SELECT transfer, sha FROM put").fetchall() == [(new_id, digest(pose))]

            settings["scope"] = {**scope, "experience_id": "permit-lost-after-store"}
            key = canonical(settings["scope"])
            producer.write_bytes(canonical({pose_topic: 2}))
            after_store = run("pending_reconciliation", settings=settings)
            transfer, manifest_sha, receipt = db.execute(
                "SELECT id, sha, receipt FROM transfer WHERE scope = ? AND active = 1", (key,),
            ).fetchone()
            assert after_store["manifest_sha256"] == manifest_sha and receipt is None
            assert db.execute("SELECT content FROM shard WHERE scope = ?", (key,)).fetchall() == [(pose,)]

            producer.write_bytes(canonical({pose_topic: 1}))
            after_resume = run("pending_reconciliation", settings=settings)
            assert after_resume == after_store
            assert db.execute("SELECT receipt FROM transfer WHERE id = ?", (transfer,)).fetchone() == (None,)
            producer.write_bytes(canonical({pose_topic: "allow"}))
            after_restoration = run("delivered", code=0, settings=settings)["receipt"]
            assert after_restoration["manifest_sha256"] == manifest_sha
            assert after_restoration["transfer"] == str(transfer)
            assert db.execute("SELECT sha FROM put WHERE transfer = ?", (transfer,)).fetchall() == [(digest(pose),)]
            (result / "permission-loss.json").write_bytes(canonical({
                "before_bytes": before_bytes, "after_store": after_store, "after_resume": after_resume,
                "after_restoration": after_restoration,
            }) + b"\n")

            producer.write_bytes(canonical({image_topic: "allow", pose_topic: "allow"}))
            asset.write_bytes(canonical({image_topic: "allow"}))
            settings = {**profile, "scope": {**scope, "experience_id": "confirmed-shard-reuse"}}
            mixed_receipt = run("delivered", code=0, settings=settings)["receipt"]
            full_uploads = db.execute("SELECT transfer, sha FROM put").fetchall()
            asset.write_bytes(canonical({image_topic: "deny"}))
            pose_receipt = run("delivered", code=0, settings=settings)["receipt"]
            assert mixed_receipt["scope"] == pose_receipt["scope"] == settings["scope"]
            assert pose_receipt["transfer"] != mixed_receipt["transfer"]
            assert pose_receipt["manifest_sha256"] != mixed_receipt["manifest_sha256"]
            assert db.execute("SELECT transfer, sha FROM put").fetchall() == full_uploads
    assert digest(source.read_bytes()) == original
    (result / "receipt.json").write_bytes(canonical(readback["receipt"]) + b"\n")
    print("Recorder export verified independent permissions, scope narrowing, obsolete transfer rejection and durable receipt recovery.")


if __name__ == "__main__":
    if sys.argv[1] == "--serve":
        serve(sys.argv[2], *(Path(value) for value in sys.argv[3:]))
    else:
        with TemporaryDirectory(prefix="onboard-export-") as work:
            exercise(Path(sys.argv[1]), Path(sys.argv[2]), Path(work))
