#!/usr/bin/env python3.12
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Fail-closed pre-publish gate verifying Cloud CI across all public release repositories."""

from __future__ import annotations

import argparse
from collections.abc import Callable
from functools import partial
import io
import json
from pathlib import Path
import subprocess
import sys
import tarfile
from tempfile import TemporaryDirectory
import zipfile

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build.integrity import hex_digest, parse_sha256sums, sha256_bytes, sha256_file
from build.locked_json import json_object
from simulation.profiles import merge_profile_overlay

CONSUMED_SDK_ARTIFACT = "consumed-sdk-sha256"
GH_TIMEOUT_SECONDS = 60
RELEASE_REPOSITORY = "mimicverse/onboard"

REQUIRED_REPOS: tuple[tuple[str, str, tuple[str, ...]], ...] = (
    ("mimicverse/onboard-robot-control", "check.yml", ("onboard-hardware-sdk-",)),
    ("mimicverse/onboard-skill-execution", "check.yml", ("onboard-robot-control-sdk-",)),
    (
        "mimicverse/onboard",
        "check.yml",
        (
            "onboard-hardware-sdk-",
            "onboard-robot-control-sdk-",
            "onboard-skill-execution-sdk-",
            "onboard-task-api-",
        ),
    ),
)

REQUIRED_SDK_PREFIXES: tuple[str, ...] = (
    "onboard-hardware-sdk-",
    "onboard-robot-control-sdk-",
    "onboard-skill-execution-sdk-",
    "onboard-task-api-",
)


def parse_sha256_lines(text: str) -> dict[str, str]:
    parsed = parse_sha256sums(text, strict=True)
    digests: dict[str, str] = {}
    for raw_name, digest in parsed.items():
        name = Path(raw_name).name
        if name in digests:
            raise ValueError(f"Duplicate SDK digest entry in CI artifact: {name}")
        digests[name] = digest
    return digests


def _fetch_paginated(base_endpoint: str, list_key: str, *, gh_bin: str = "gh") -> list[dict]:
    separator = "&" if "?" in base_endpoint else "?"
    items: list[dict] = []
    page = 1
    while True:
        endpoint = f"{base_endpoint}{separator}per_page=100&page={page}"
        raw = subprocess.check_output([gh_bin, "api", endpoint], text=True, timeout=GH_TIMEOUT_SECONDS)
        payload = json.loads(raw)
        batch = payload.get(list_key)
        if not isinstance(batch, list):
            raise ValueError(f"Unexpected GitHub API response for {base_endpoint}")
        items.extend(batch)
        total = payload.get("total_count")
        if not batch or (type(total) is int and len(items) >= total) or len(batch) < 100:
            break
        page += 1
    return items


def fetch_github_workflow_runs(
    repository: str, workflow_file: str, commit_sha: str, *, gh_bin: str = "gh"
) -> list[dict]:
    endpoint = f"repos/{repository}/actions/workflows/{workflow_file}/runs?head_sha={commit_sha}"
    return _fetch_paginated(endpoint, "workflow_runs", gh_bin=gh_bin)


def fetch_github_run_sdks(
    repository: str, run_id: int, *, gh_bin: str = "gh"
) -> dict[str, str]:
    endpoint = f"repos/{repository}/actions/runs/{run_id}/artifacts"
    artifacts = _fetch_paginated(endpoint, "artifacts", gh_bin=gh_bin)
    matches = [a for a in artifacts if a.get("name") == CONSUMED_SDK_ARTIFACT and not a.get("expired")]
    if not matches:
        raise ValueError(
            f"Missing {CONSUMED_SDK_ARTIFACT!r} artifact on {repository} run {run_id}"
        )
    latest_artifact = max(matches, key=lambda artifact: int(artifact["id"]))
    artifact_id = int(latest_artifact["id"])
    archive_bytes = subprocess.check_output(
        [gh_bin, "api", f"repos/{repository}/actions/artifacts/{artifact_id}/zip"],
        timeout=GH_TIMEOUT_SECONDS,
    )
    with zipfile.ZipFile(io.BytesIO(archive_bytes)) as archive:
        members = [name for name in archive.namelist() if not name.endswith("/")]
        if len(members) != 1:
            raise ValueError(
                f"Expected one file inside {CONSUMED_SDK_ARTIFACT!r} artifact for {repository} run {run_id}"
            )
        return parse_sha256_lines(archive.read(members[0]).decode("utf-8"))


def verify_repo_ci(
    repository: str,
    workflow_file: str,
    commit_sha: str,
    expected_sdks: dict[str, str],
    *,
    require_main_push: bool = True,
    fetch_runs: Callable[[str, str, str], list[dict]] = fetch_github_workflow_runs,
    fetch_run_sdks: Callable[[str, int], dict[str, str]] = fetch_github_run_sdks,
) -> dict:
    if not hex_digest(commit_sha, 40):
        raise ValueError(f"Invalid commit SHA for {repository}: {commit_sha!r}")
    runs = fetch_runs(repository, workflow_file, commit_sha)
    matching = [
        run
        for run in runs
        if run.get("head_sha") == commit_sha
        and (
            not require_main_push
            or (run.get("event") == "push" and run.get("head_branch") == "main")
        )
    ]
    if not matching:
        scope = "main push " if require_main_push else ""
        raise ValueError(
            f"No GitHub Actions {scope}run recorded for {repository}@{commit_sha} ({workflow_file})"
        )

    def run_order(run: dict) -> tuple[int, int]:
        return (int(run.get("id", 0)), int(run.get("run_attempt", 1)))

    latest = max(matching, key=run_order)
    if latest.get("status") != "completed" or latest.get("conclusion") != "success":
        raise ValueError(
            f"Latest GitHub Actions run did not pass for {repository}@{commit_sha} ({workflow_file}): "
            f"id={latest.get('id')} attempt={latest.get('run_attempt', 1)} "
            f"status={latest.get('status')} conclusion={latest.get('conclusion')}"
        )

    run_id = int(latest["id"])
    if expected_sdks:
        consumed_sdks = fetch_run_sdks(repository, run_id)
        if set(consumed_sdks) != set(expected_sdks):
            raise ValueError(
                f"GitHub Actions run {run_id} for {repository} consumed unexpected SDK set: "
                f"expected {sorted(expected_sdks)}, got {sorted(consumed_sdks)}"
            )
        for filename, expected_sha in sorted(expected_sdks.items()):
            actual_sha = consumed_sdks.get(filename)
            if actual_sha != expected_sha:
                raise ValueError(
                    f"GitHub Actions run {run_id} for {repository} consumed mismatched SDK {filename}: "
                    f"expected {expected_sha}, got {actual_sha!r}"
                )
    else:
        consumed_sdks = {}

    return {
        "repository": repository,
        "workflow": workflow_file,
        "commit": commit_sha,
        "run_id": run_id,
        "run_attempt": int(latest.get("run_attempt", 1)),
        "html_url": latest.get("html_url"),
        "consumed_sdks": {k: consumed_sdks[k] for k in sorted(expected_sdks)},
    }


def _expected_revisions(release_inputs: dict, *, allow_candidate: bool) -> tuple[str, dict]:
    handoff_state = release_inputs.get("handoff_state")
    allowed_states = {"protected-main", "candidate"} if allow_candidate else {"protected-main"}
    if handoff_state not in allowed_states:
        raise ValueError(
            f"Unsupported handoff_state for publication gate: {handoff_state!r} "
            f"(expected one of {sorted(allowed_states)})"
        )
    expected_key = "source_revisions" if handoff_state == "protected-main" else "source_candidates"
    forbidden_key = "source_candidates" if handoff_state == "protected-main" else "source_revisions"
    if forbidden_key in release_inputs:
        raise ValueError(
            f"release-inputs.json with handoff_state={handoff_state!r} must not contain {forbidden_key!r}"
        )
    revisions = release_inputs.get(expected_key)
    if not isinstance(revisions, dict):
        raise ValueError(f"release-inputs.json must contain a {expected_key!r} object")
    return handoff_state, revisions


def _verify_file_entry(directory: Path, filename: str, entry: object) -> str:
    if not isinstance(filename, str) or not filename or Path(filename).name != filename:
        raise ValueError(f"Invalid asset filename in release-inputs.json: {filename!r}")
    if not isinstance(entry, dict) or not hex_digest(entry.get("sha256"), 64):
        raise ValueError(f"Invalid asset entry for {filename} in release-inputs.json")
    expected_bytes = entry.get("bytes")
    if type(expected_bytes) is not int or expected_bytes <= 0:
        raise ValueError(f"Missing or invalid byte count for {filename} in release-inputs.json")
    archive = directory / filename
    if archive.is_symlink() or not archive.is_file():
        raise ValueError(f"Missing locked archive in {directory}: {filename}")
    actual_bytes = archive.stat().st_size
    if actual_bytes != expected_bytes:
        raise ValueError(
            f"Archive size mismatch for {filename}: expected {expected_bytes}, got {actual_bytes}"
        )
    actual_sha = sha256_file(archive)
    if actual_sha != entry["sha256"]:
        raise ValueError(
            f"Archive SHA-256 mismatch for {filename}: expected {entry['sha256']}, got {actual_sha}"
        )
    return entry["sha256"]


def _require_hex64(value: object, label: str) -> str:
    if not hex_digest(value, 64):
        raise ValueError(f"Missing or invalid 64-hex SHA-256 for {label}: {value!r}")
    return str(value)


def _require_nonempty_str(value: object, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"Missing or empty string for {label}: {value!r}")
    return value


def _collect_tar_qualification_members(
    archive: Path,
    required_prefix: str,
    *,
    collect_runtime_payloads: bool = False,
) -> dict[str, dict[str, bytes]]:
    """Extract qualification profiles, evidence, verifications, libraries, scene, and optional runtime payloads."""
    buckets: dict[str, dict[str, bytes]] = {
        "profiles": {},
        "evidence": {},
        "verifications": {},
        "libraries": {},
        "scene": {},
        "runtime_payloads": {},
    }
    with tarfile.open(archive, "r:gz") as tar:
        for member in tar.getmembers():
            if not member.isfile():
                continue
            name = member.name
            if not name.startswith(required_prefix):
                continue
            rel = name[len(required_prefix):]
            parts = Path(rel).parts
            if not parts or ".." in parts or Path(rel).is_absolute():
                raise ValueError(f"Unsafe archive member path {name!r} in {archive.name}")
            target_bucket: str | None = None
            if rel == "profile.json" or (
                len(parts) == 4
                and parts[0] == "payload"
                and parts[1] == "start-profiles"
                and parts[3] == "profile.json"
            ):
                target_bucket = "profiles"
            elif rel.endswith(".evidence.json"):
                target_bucket = "evidence"
            elif rel.endswith(".verification.pb"):
                target_bucket = "verifications"
            elif parts[-1] == "library.pb":
                target_bucket = "libraries"
            elif rel == "payload/scene/scene.json":
                target_bucket = "scene"
            elif collect_runtime_payloads and (
                parts[0] == "bin"
                or (parts[0] == "skills" and rel.endswith(".wasm"))
                or (len(parts) == 2 and parts[0] == "payload" and rel.endswith(".json"))
                or (
                    len(parts) == 4
                    and parts[0] == "payload"
                    and parts[1] == "models"
                    and parts[3] in ("model.onnx", "manifest.json")
                )
            ):
                target_bucket = "runtime_payloads"
            if target_bucket is None:
                continue
            extracted = tar.extractfile(member)
            if extracted is None:
                raise ValueError(f"Unreadable member {name} in {archive.name}")
            bucket = buckets[target_bucket]
            if rel in bucket:
                raise ValueError(f"Duplicate qualification member {rel} in {archive.name}")
            bucket[rel] = extracted.read()
    return buckets


def _verify_inner_qualification_archives(
    release_inputs: dict,
    archive_dir: Path,
    *,
    handoff_state: str,
    revisions: dict,
    locked_sdks: dict[str, str],
) -> dict:
    """Verify full pose x skill qualification matrix, parity, and cryptographic bindings across BOTH archives."""
    publication = release_inputs.get("publication")
    runtime = publication.get("runtime") if isinstance(publication, dict) else None
    assets = release_inputs.get("assets")
    assembly_entry = assets.get("assembly-inputs.tar.gz") if isinstance(assets, dict) else None

    if not isinstance(runtime, dict) or not isinstance(runtime.get("name"), str):
        raise ValueError("Publication gate requires publication.runtime in release-inputs.json")
    if not isinstance(assembly_entry, dict):
        raise ValueError("Publication gate requires assembly-inputs.tar.gz in release-inputs.json")

    expected_poses = release_inputs.get("expected_poses")
    if not isinstance(expected_poses, dict) or not expected_poses:
        raise ValueError("release-inputs.json must declare a non-empty expected_poses mapping")
    expected_pose_digests: dict[str, str] = {}
    for pose_file, digest in expected_poses.items():
        if not isinstance(pose_file, str) or not pose_file.endswith(".json") or Path(pose_file).name != pose_file:
            raise ValueError(f"Invalid pose entry in expected_poses: {pose_file!r}")
        pose_name = Path(pose_file).stem
        if pose_name in expected_pose_digests:
            raise ValueError(f"Duplicate pose name in expected_poses: {pose_name!r}")
        expected_pose_digests[pose_name] = _require_hex64(digest, f"expected_poses[{pose_file}]")

    deployment_models = release_inputs.get("deployment_models")
    if not isinstance(deployment_models, dict) or not deployment_models:
        raise ValueError("release-inputs.json must declare a non-empty deployment_models mapping")
    expected_model_shas: dict[str, str] = {}
    for skill_id, onnx_name in deployment_models.items():
        _require_nonempty_str(skill_id, "deployment_models key")
        _require_nonempty_str(onnx_name, f"deployment_models[{skill_id}]")
        onnx_entry = assets.get(onnx_name) if isinstance(assets, dict) else None
        if not isinstance(onnx_entry, dict):
            raise ValueError(f"Locked model asset {onnx_name!r} for skill {skill_id!r} missing from assets")
        expected_model_shas[skill_id] = _require_hex64(onnx_entry.get("sha256"), f"assets[{onnx_name}].sha256")
    expected_skills = set(expected_model_shas)

    program_sha256 = release_inputs.get("program_sha256")
    if not isinstance(program_sha256, dict):
        raise ValueError("release-inputs.json must contain a program_sha256 object")
    expected_control_sha = _require_hex64(program_sha256.get("control"), "program_sha256.control")
    expected_skill_runtime_sha = _require_hex64(program_sha256.get("skill"), "program_sha256.skill")
    expected_target = _require_nonempty_str(release_inputs.get("target"), "target")

    wasm_guests = release_inputs.get("wasm_guests")
    guests_map = wasm_guests.get("guests") if isinstance(wasm_guests, dict) else None
    if not isinstance(guests_map, dict) or set(guests_map) != expected_skills:
        raise ValueError(
            f"release-inputs.json wasm_guests.guests keys do not match deployment_models: "
            f"expected {sorted(expected_skills)}, got {sorted(guests_map) if isinstance(guests_map, dict) else None}"
        )
    expected_wasm_shas = {
        skill_id: _require_hex64(
            guests_map[skill_id].get("wasm_sha256") if isinstance(guests_map[skill_id], dict) else None,
            f"wasm_guests.guests[{skill_id}].wasm_sha256",
        )
        for skill_id in sorted(expected_skills)
    }

    motion_runtime_members = release_inputs.get("motion_runtime_members")
    if not isinstance(motion_runtime_members, dict):
        raise ValueError("release-inputs.json must contain a motion_runtime_members object")
    expected_manifest_shas = {
        skill_id: _require_hex64(
            motion_runtime_members.get(f"models/{skill_id}/manifest.json"),
            f"motion_runtime_members[models/{skill_id}/manifest.json]",
        )
        for skill_id in sorted(expected_skills)
    }
    expected_transition_ref_sha = motion_runtime_members.get("models/transitions/reference.json")
    if expected_transition_ref_sha is not None:
        _require_hex64(expected_transition_ref_sha, "motion_runtime_members[models/transitions/reference.json]")

    assembly_members = release_inputs.get("assembly_members")
    if not isinstance(assembly_members, dict):
        raise ValueError("release-inputs.json must contain an assembly_members object")
    expected_scene_sha = _require_hex64(
        assembly_members.get("export/payload/scene/scene.json"),
        "assembly_members[export/payload/scene/scene.json]",
    )

    rc_rev = revisions.get("mimicverse/onboard-robot-control")
    if not isinstance(rc_rev, dict) or not hex_digest(rc_rev.get("commit"), 40):
        raise ValueError("Missing mimicverse/onboard-robot-control commit in release-inputs.json")
    expected_rc_commit = rc_rev["commit"]
    rc_sdk_matches = [sha for name, sha in locked_sdks.items() if name.startswith("onboard-robot-control-sdk-")]
    if len(rc_sdk_matches) != 1:
        raise ValueError("Expected exactly one locked onboard-robot-control-sdk crate")
    expected_rc_sdk_sha = rc_sdk_matches[0]

    _verify_file_entry(archive_dir, runtime["name"], runtime)
    _verify_file_entry(archive_dir, "assembly-inputs.tar.gz", assembly_entry)
    try:
        runtime_members = _collect_tar_qualification_members(
            archive_dir / runtime["name"], "onboard-simulation/", collect_runtime_payloads=True
        )
    except tarfile.TarError as error:
        raise ValueError(f"Invalid runtime tarball {runtime['name']}: {error}") from error
    try:
        assembly_members_extracted = _collect_tar_qualification_members(
            archive_dir / "assembly-inputs.tar.gz", "export/"
        )
    except tarfile.TarError as error:
        raise ValueError(f"Invalid assembly-inputs.tar.gz: {error}") from error

    for bucket_name in ("profiles", "evidence", "verifications", "libraries", "scene"):
        if runtime_members[bucket_name] != assembly_members_extracted[bucket_name]:
            raise ValueError(
                f"Inner qualification {bucket_name} differ between runtime tarball and assembly-inputs.tar.gz"
            )

    scene_bytes = runtime_members["scene"].get("payload/scene/scene.json")
    if scene_bytes is None or sha256_bytes(scene_bytes) != expected_scene_sha:
        raise ValueError("Inner payload/scene/scene.json missing or mismatched against assembly_members")

    # Verify runtime tarball ships exact locked control/skill binaries, ONNX models, manifests, Wasm modules, and poses.
    rt_payloads = runtime_members["runtime_payloads"]
    for pose_file, expected_pose_sha in sorted(expected_poses.items()):
        pose_rel = f"payload/{pose_file}"
        pose_data = rt_payloads.get(pose_rel)
        if pose_data is None or sha256_bytes(pose_data) != expected_pose_sha:
            raise ValueError(f"Runtime tarball missing or mismatched pose payload {pose_rel}")
    for skill_id in sorted(expected_skills):
        model_rel = f"payload/models/{skill_id}/model.onnx"
        model_data = rt_payloads.get(model_rel)
        if model_data is None or sha256_bytes(model_data) != expected_model_shas[skill_id]:
            raise ValueError(f"Runtime tarball missing or mismatched ONNX model {model_rel}")
        man_rel = f"payload/models/{skill_id}/manifest.json"
        man_data = rt_payloads.get(man_rel)
        if man_data is None or sha256_bytes(man_data) != expected_manifest_shas[skill_id]:
            raise ValueError(f"Runtime tarball missing or mismatched model manifest {man_rel}")
        wasm_rel = f"skills/{expected_wasm_shas[skill_id]}.wasm"
        wasm_data = rt_payloads.get(wasm_rel)
        if wasm_data is None or sha256_bytes(wasm_data) != expected_wasm_shas[skill_id]:
            raise ValueError(f"Runtime tarball missing or mismatched Wasm module {wasm_rel}")

    # Verify every qualification archive member matches its locked assembly_members digest.
    for bucket_name in ("profiles", "evidence", "verifications", "libraries"):
        for rel, data in sorted(runtime_members[bucket_name].items()):
            asm_key = f"export/{rel}"
            locked_member_sha = assembly_members.get(asm_key)
            if not hex_digest(locked_member_sha, 64):
                raise ValueError(f"Qualification member {asm_key} missing from release-inputs.json assembly_members")
            actual_member_sha = sha256_bytes(data)
            if actual_member_sha != locked_member_sha:
                raise ValueError(
                    f"Qualification member {asm_key} SHA-256 mismatch: expected {locked_member_sha}, got {actual_member_sha}"
                )

    profiles_raw = runtime_members["profiles"]
    if "profile.json" not in profiles_raw:
        raise ValueError("Qualification archives are missing root profile.json")
    root_profile = json_object(profiles_raw["profile.json"])
    root_pose = _require_nonempty_str(root_profile.get("pose_name"), "profile.json pose_name")
    root_exes = root_profile.get("executables")
    if not isinstance(root_exes, dict):
        raise ValueError("Root profile.json is missing executables mapping")
    for exe_key, expected_exe_sha in (("control", expected_control_sha), ("skill", expected_skill_runtime_sha)):
        exe_rel = _require_nonempty_str(root_exes.get(exe_key), f"profile.json executables.{exe_key}")
        exe_data = rt_payloads.get(exe_rel)
        if exe_data is None or sha256_bytes(exe_data) != expected_exe_sha:
            raise ValueError(f"Runtime tarball missing or mismatched executable {exe_rel} ({exe_key})")

    merged_profiles: dict[str, dict] = {root_pose: root_profile}
    for rel, raw in sorted(profiles_raw.items()):
        if rel == "profile.json":
            continue
        pose_dir_name = Path(rel).parts[2]
        overlay = json_object(raw)
        if overlay.get("extends") == "profile.json":
            merged = merge_profile_overlay(root_profile, overlay)
        else:
            merged = overlay
        overlay_pose = merged.get("pose_name")
        if overlay_pose != pose_dir_name:
            raise ValueError(
                f"Start profile {rel} declares pose_name={overlay_pose!r}, expected {pose_dir_name!r}"
            )
        if pose_dir_name in merged_profiles:
            raise ValueError(f"Duplicate bundled pose profile for {pose_dir_name!r}")
        merged_profiles[pose_dir_name] = merged

    if set(merged_profiles) != set(expected_pose_digests):
        raise ValueError(
            f"Bundled profile poses differ from expected_poses: "
            f"expected {sorted(expected_pose_digests)}, got {sorted(merged_profiles)}"
        )

    expected_evidence_map: dict[str, tuple[str, str, dict]] = {}
    expected_verification_paths: set[str] = set()
    expected_library_paths: set[str] = set()
    libraries = runtime_members["libraries"]
    verifications = runtime_members["verifications"]
    evidence = runtime_members["evidence"]

    for pose_name, prof in sorted(merged_profiles.items()):
        skill_cfg = prof.get("skill")
        lib_cfg = skill_cfg.get("library") if isinstance(skill_cfg, dict) else None
        if not isinstance(lib_cfg, dict):
            raise ValueError(f"Profile for pose {pose_name!r} is missing skill.library")
        manifest_rel = _require_nonempty_str(lib_cfg.get("manifest"), f"{pose_name}.skill.library.manifest")
        manifest_sha = _require_hex64(lib_cfg.get("sha256"), f"{pose_name}.skill.library.sha256")
        if manifest_rel not in libraries or not libraries[manifest_rel]:
            raise ValueError(f"Missing or empty library.pb ({manifest_rel}) for pose {pose_name!r}")
        if sha256_bytes(libraries[manifest_rel]) != manifest_sha:
            raise ValueError(f"library.pb digest mismatch for pose {pose_name!r} ({manifest_rel})")
        if manifest_rel in expected_library_paths:
            raise ValueError(f"Duplicate library.pb path across poses: {manifest_rel}")
        expected_library_paths.add(manifest_rel)

        entries = lib_cfg.get("entries")
        if not isinstance(entries, list) or len(entries) != len(expected_skills):
            raise ValueError(
                f"Profile for pose {pose_name!r} must declare {len(expected_skills)} unique skills, "
                f"found {len(entries) if isinstance(entries, list) else None}"
            )
        seen_pose_skills: set[str] = set()
        for entry in entries:
            if not isinstance(entry, dict):
                raise ValueError(f"Invalid skill library entry in pose {pose_name!r}")
            skill_id = _require_nonempty_str(entry.get("id"), f"{pose_name} entry.id")
            if skill_id in seen_pose_skills:
                raise ValueError(f"Duplicate skill entry {skill_id!r} in pose {pose_name!r}")
            if skill_id not in expected_skills:
                raise ValueError(f"Unexpected skill {skill_id!r} in pose {pose_name!r}")
            seen_pose_skills.add(skill_id)

            ev_rel = _require_nonempty_str(entry.get("evidence"), f"{pose_name}/{skill_id}.evidence")
            ver_rel = _require_nonempty_str(entry.get("verification"), f"{pose_name}/{skill_id}.verification")
            art_rel = _require_nonempty_str(entry.get("artifact"), f"{pose_name}/{skill_id}.artifact")
            expected_art_rel = f"skills/{expected_wasm_shas[skill_id]}.wasm"
            if art_rel != expected_art_rel:
                raise ValueError(
                    f"Skill {pose_name}/{skill_id} artifact={art_rel!r} does not match expected {expected_art_rel!r}"
                )
            if ev_rel in expected_evidence_map:
                raise ValueError(f"Duplicate evidence path referenced across entries: {ev_rel}")
            if ver_rel in expected_verification_paths:
                raise ValueError(f"Duplicate verification path referenced across entries: {ver_rel}")
            expected_evidence_map[ev_rel] = (pose_name, skill_id, entry)
            expected_verification_paths.add(ver_rel)

        if seen_pose_skills != expected_skills:
            raise ValueError(
                f"Skill set mismatch in pose {pose_name!r}: expected {sorted(expected_skills)}, got {sorted(seen_pose_skills)}"
            )

    expected_slot_count = len(expected_pose_digests) * len(expected_skills)
    if set(evidence) != set(expected_evidence_map) or len(evidence) != expected_slot_count:
        raise ValueError(
            f"Inner *.evidence.json set mismatch: expected {expected_slot_count} slots "
            f"(missing={sorted(set(expected_evidence_map) - set(evidence))}, "
            f"extra={sorted(set(evidence) - set(expected_evidence_map))})"
        )
    if set(verifications) != expected_verification_paths or len(verifications) != expected_slot_count:
        raise ValueError(
            f"Inner *.verification.pb set mismatch: expected {expected_slot_count} files "
            f"(missing={sorted(expected_verification_paths - set(verifications))}, "
            f"extra={sorted(set(verifications) - expected_verification_paths)})"
        )
    for ver_rel, ver_bytes in sorted(verifications.items()):
        if not ver_bytes:
            raise ValueError(f"Inner verification protobuf {ver_rel} is empty")
    if set(libraries) != expected_library_paths or len(libraries) != len(expected_pose_digests):
        raise ValueError(
            f"Inner library.pb set mismatch: expected {len(expected_pose_digests)} files "
            f"(missing={sorted(expected_library_paths - set(libraries))}, "
            f"extra={sorted(set(libraries) - expected_library_paths)})"
        )

    expected_test_only = handoff_state == "candidate"
    valid_pose_shas = set(expected_pose_digests.values())
    common_sdk_handoff_sha: str | None = None
    common_sdk_lock_sha: str | None = None
    pose_approval_subjects: dict[str, str] = {}

    for ev_rel, (pose_name, skill_id, entry) in sorted(expected_evidence_map.items()):
        payload = json_object(evidence[ev_rel])
        if payload.get("schema_version") != 1:
            raise ValueError(f"Inner qualification evidence {ev_rel} has unsupported schema_version={payload.get('schema_version')!r}")
        if payload.get("sdk_handoff_state") != handoff_state:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} has sdk_handoff_state={payload.get('sdk_handoff_state')!r}, "
                f"expected {handoff_state!r}"
            )
        if payload.get("test_only") is not expected_test_only:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} has test_only={payload.get('test_only')!r}, "
                f"expected {expected_test_only!r} for handoff_state={handoff_state!r}"
            )
        approval_subject = _require_hex64(payload.get("approval_subject_sha256"), f"{ev_rel}.approval_subject_sha256")
        if pose_name in pose_approval_subjects:
            if pose_approval_subjects[pose_name] != approval_subject:
                raise ValueError(f"Inconsistent approval_subject_sha256 within pose {pose_name!r} at {ev_rel}")
        else:
            pose_approval_subjects[pose_name] = approval_subject

        sdk_handoff_sha = _require_hex64(payload.get("sdk_handoff_sha256"), f"{ev_rel}.sdk_handoff_sha256")
        if common_sdk_handoff_sha is None:
            common_sdk_handoff_sha = sdk_handoff_sha
        elif sdk_handoff_sha != common_sdk_handoff_sha:
            raise ValueError(f"Inconsistent sdk_handoff_sha256 across evidence records at {ev_rel}")

        sdk_lock_sha = _require_hex64(payload.get("sdk_lock_sha256"), f"{ev_rel}.sdk_lock_sha256")
        if common_sdk_lock_sha is None:
            common_sdk_lock_sha = sdk_lock_sha
        elif sdk_lock_sha != common_sdk_lock_sha:
            raise ValueError(f"Inconsistent sdk_lock_sha256 across evidence records at {ev_rel}")

        for digest_key in (
            "check_qualification_sha256",
            "entry_sha256",
            "package_manifest_sha256",
            "profile_template_sha256",
        ):
            _require_hex64(payload.get(digest_key), f"{ev_rel}.{digest_key}")

        for readback_key in ("check_world_readback", "check_policy_readback"):
            readback = payload.get(readback_key)
            if not isinstance(readback, dict) or readback.get("exit") != 0:
                raise ValueError(f"Inner qualification evidence {ev_rel} failed {readback_key}: {readback!r}")
            _require_hex64(readback.get("stdout_sha256"), f"{ev_rel}.{readback_key}.stdout_sha256")
            _require_hex64(readback.get("stderr_sha256"), f"{ev_rel}.{readback_key}.stderr_sha256")

        if payload.get("wasm_sha256") != expected_wasm_shas[skill_id]:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} wasm_sha256={payload.get('wasm_sha256')!r}, "
                f"expected {expected_wasm_shas[skill_id]!r}"
            )

        selection = payload.get("selection")
        if not isinstance(selection, dict):
            raise ValueError(f"Inner qualification evidence {ev_rel} is missing selection object")
        if selection.get("method_id") != skill_id:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} method_id={selection.get('method_id')!r}, expected {skill_id!r}"
            )
        bindings = entry.get("bindings")
        expected_binding_id = (
            bindings[0].get("id")
            if isinstance(bindings, list) and bindings and isinstance(bindings[0], dict)
            else None
        )
        if not expected_binding_id or selection.get("binding_id") != expected_binding_id:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} binding_id={selection.get('binding_id')!r}, "
                f"expected {expected_binding_id!r}"
            )
        if selection.get("scene_sha256") != expected_scene_sha:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} scene_sha256={selection.get('scene_sha256')!r}, "
                f"expected {expected_scene_sha!r}"
            )
        if selection.get("reset_pose_sha256") not in valid_pose_shas:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} reset_pose_sha256={selection.get('reset_pose_sha256')!r} "
                f"not in expected_poses"
            )
        if selection.get("source_model_sha256") != expected_model_shas[skill_id]:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} source_model_sha256 mismatch for {skill_id}"
            )

        ctrl_sdk = selection.get("control_sdk")
        if (
            not isinstance(ctrl_sdk, dict)
            or ctrl_sdk.get("sha256") != expected_rc_sdk_sha
            or ctrl_sdk.get("source_commit") != expected_rc_commit
        ):
            raise ValueError(
                f"Inner qualification evidence {ev_rel} control_sdk={ctrl_sdk!r} does not match locked "
                f"control SDK ({expected_rc_sdk_sha} @ {expected_rc_commit})"
            )

        sk_rt = selection.get("skill_runtime")
        if (
            not isinstance(sk_rt, dict)
            or sk_rt.get("sha256") != expected_skill_runtime_sha
            or sk_rt.get("target") != expected_target
        ):
            raise ValueError(
                f"Inner qualification evidence {ev_rel} skill_runtime={sk_rt!r} does not match locked "
                f"{expected_skill_runtime_sha} ({expected_target})"
            )

        ctrl = selection.get("control")
        ctrl_art = ctrl.get("artifact") if isinstance(ctrl, dict) else None
        if (
            not isinstance(ctrl, dict)
            or not isinstance(ctrl_art, dict)
            or ctrl_art.get("sha256") != expected_control_sha
            or ctrl_art.get("target") != expected_target
            or ctrl.get("mode") != skill_id
            or ctrl.get("model_sha256") != expected_model_shas[skill_id]
            or ctrl.get("manifest_sha256") != expected_manifest_shas[skill_id]
        ):
            raise ValueError(
                f"Inner qualification evidence {ev_rel} selection.control mismatch against locked release inputs"
            )
        _require_hex64(ctrl.get("motion_protection_sha256"), f"{ev_rel}.selection.control.motion_protection_sha256")
        if "reference_sha256" in ctrl and ctrl["reference_sha256"] != expected_transition_ref_sha:
            raise ValueError(
                f"Inner qualification evidence {ev_rel} transition reference_sha256 mismatch: "
                f"got {ctrl['reference_sha256']!r}, expected {expected_transition_ref_sha!r}"
            )

        motion_basis = selection.get("motion_basis")
        if not isinstance(motion_basis, dict):
            raise ValueError(f"Inner qualification evidence {ev_rel} missing selection.motion_basis")
        _require_hex64(motion_basis.get("calibration_sha256"), f"{ev_rel}.selection.motion_basis.calibration_sha256")
        for basis_key in ("calibration_version", "machine", "reference_frame", "reference_point"):
            _require_nonempty_str(motion_basis.get(basis_key), f"{ev_rel}.selection.motion_basis.{basis_key}")

    return {
        "evidence_count": len(evidence),
        "verification_count": len(verifications),
        "library_count": len(libraries),
        "pose_count": len(expected_pose_digests),
        "skill_count": len(expected_skills),
        "handoff_state": handoff_state,
        "test_only": expected_test_only,
    }


def verify_release_gate(
    release_inputs: dict,
    *,
    sdk_dir: Path,
    allow_candidate: bool = False,
    fetch_runs: Callable[[str, str, str], list[dict]] = fetch_github_workflow_runs,
    fetch_run_sdks: Callable[[str, int], dict[str, str]] = fetch_github_run_sdks,
) -> list[dict]:
    handoff_state, revisions = _expected_revisions(release_inputs, allow_candidate=allow_candidate)
    require_main_push = handoff_state == "protected-main"

    assets = release_inputs.get("assets")
    if not isinstance(assets, dict):
        raise ValueError("release-inputs.json must contain an 'assets' object")
    sdk_entries = {
        name: entry for name, entry in assets.items() if isinstance(name, str) and name.endswith(".crate")
    }
    for prefix in REQUIRED_SDK_PREFIXES:
        matches = [name for name in sdk_entries if name.startswith(prefix)]
        if len(matches) != 1:
            raise ValueError(
                f"Expected exactly one SDK crate matching {prefix}*.crate in release-inputs.json, found {matches}"
            )
    locked_sdks = {
        filename: _verify_file_entry(sdk_dir, filename, entry)
        for filename, entry in sorted(sdk_entries.items())
    }
    _verify_inner_qualification_archives(
        release_inputs,
        sdk_dir,
        handoff_state=handoff_state,
        revisions=revisions,
        locked_sdks=locked_sdks,
    )

    verified: list[dict] = []
    for repository, workflow_file, required_prefixes in REQUIRED_REPOS:
        entry = revisions.get(repository)
        if not isinstance(entry, dict) or not isinstance(entry.get("commit"), str):
            raise ValueError(f"Missing commit entry for {repository} in release-inputs.json")
        repo_sdks = {
            name: sha
            for name, sha in locked_sdks.items()
            if any(name.startswith(prefix) for prefix in required_prefixes)
        }
        verified.append(
            verify_repo_ci(
                repository,
                workflow_file,
                entry["commit"],
                repo_sdks,
                require_main_push=require_main_push,
                fetch_runs=fetch_runs,
                fetch_run_sdks=fetch_run_sdks,
            )
        )

    return verified


def _verify_draft_sha256sums(draft_dir: Path, expected: dict[str, str], release_inputs: dict) -> None:
    sums_path = draft_dir / "SHA256SUMS"
    if not sums_path.is_file():
        raise ValueError("Draft release is missing SHA256SUMS")
    recorded = parse_sha256sums(sums_path.read_text(encoding="utf-8"), strict=True)
    full_expected = dict(expected)
    draft_inputs_path = draft_dir / "release-inputs.json"
    if not draft_inputs_path.is_file():
        raise ValueError("Draft release is missing release-inputs.json")
    if json_object(draft_inputs_path.read_bytes()) != release_inputs:
        raise ValueError("Draft release release-inputs.json does not match local --inputs")
    full_expected["release-inputs.json"] = sha256_file(draft_inputs_path)
    if recorded != full_expected:
        missing = sorted(set(full_expected) - set(recorded))
        extra = sorted(set(recorded) - set(full_expected))
        mismatched = sorted(
            name for name in set(full_expected) & set(recorded) if recorded[name] != full_expected[name]
        )
        raise ValueError(
            "Draft release SHA256SUMS does not match release-inputs.json: "
            f"missing={missing}, extra={extra}, mismatched={mismatched}"
        )
    actual_files = {entry.name for entry in draft_dir.iterdir()}
    expected_files = set(full_expected) | {"SHA256SUMS"}
    if actual_files != expected_files:
        raise ValueError(
            "Draft release asset set differs from verified manifest: "
            f"missing={sorted(expected_files - actual_files)}, extra={sorted(actual_files - expected_files)}"
        )


def fetch_github_draft_metadata(tag: str, *, gh_bin: str = "gh") -> dict:
    raw = subprocess.check_output(
        [gh_bin, "api", f"repos/{RELEASE_REPOSITORY}/releases?per_page=100"],
        text=True,
        timeout=GH_TIMEOUT_SECONDS,
    )
    releases = json.loads(raw)
    if not isinstance(releases, list):
        raise ValueError("Unexpected GitHub API response listing releases")
    matches = [r for r in releases if isinstance(r, dict) and r.get("tag_name") == tag and r.get("draft") is True]
    if len(matches) != 1:
        raise ValueError(f"Expected exactly one draft release for tag {tag!r}, found {len(matches)}")
    return matches[0]


def download_github_draft_release(tag: str, dest: Path, *, gh_bin: str = "gh") -> None:
    subprocess.run(
        [gh_bin, "release", "download", tag, "--repo", RELEASE_REPOSITORY, "--dir", str(dest)],
        check=True,
        timeout=GH_TIMEOUT_SECONDS,
    )


def promote_github_draft_release(release_id: int, *, gh_bin: str = "gh") -> None:
    subprocess.run(
        [
            gh_bin,
            "api",
            "-X",
            "PATCH",
            f"repos/{RELEASE_REPOSITORY}/releases/{release_id}",
            "-F",
            "draft=false",
        ],
        check=True,
        timeout=GH_TIMEOUT_SECONDS,
    )


def _extract_remote_draft_snapshot(
    draft_meta: dict,
    *,
    tag: str,
    expected_onboard_commit: str,
) -> tuple[int, dict[str, tuple[int, int, str, str | None]]]:
    if draft_meta.get("draft") is not True or draft_meta.get("tag_name") != tag:
        raise ValueError(f"Remote release for {tag!r} is not a matching draft release")
    release_id = draft_meta.get("id")
    if type(release_id) is not int or release_id <= 0:
        raise ValueError(f"Remote draft release for {tag!r} is missing a valid numeric id")
    if draft_meta.get("target_commitish") != expected_onboard_commit:
        raise ValueError(
            f"Remote draft release target_commitish={draft_meta.get('target_commitish')!r} "
            f"does not match locked {RELEASE_REPOSITORY} commit {expected_onboard_commit!r}"
        )
    remote_assets = draft_meta.get("assets")
    if not isinstance(remote_assets, list):
        raise ValueError("Remote draft release metadata is missing assets list")
    snapshot: dict[str, tuple[int, int, str, str | None]] = {}
    for asset in remote_assets:
        if not isinstance(asset, dict):
            raise ValueError("Remote draft release metadata contains non-object asset entry")
        name = _require_nonempty_str(asset.get("name"), "remote draft asset.name")
        if name in snapshot:
            raise ValueError(f"Duplicate remote draft asset name: {name!r}")
        asset_id = asset.get("id")
        asset_size = asset.get("size")
        if type(asset_id) is not int or asset_id <= 0:
            raise ValueError(f"Remote draft asset {name!r} is missing a valid numeric id")
        if type(asset_size) is not int or asset_size <= 0:
            raise ValueError(f"Remote draft asset {name!r} is missing a valid positive size")
        updated_at = _require_nonempty_str(asset.get("updated_at"), f"remote draft asset[{name}].updated_at")
        digest = asset.get("digest")
        if digest is not None and not isinstance(digest, str):
            raise ValueError(f"Remote draft asset {name!r} has invalid digest field: {digest!r}")
        snapshot[name] = (asset_id, asset_size, updated_at, digest)
    return release_id, snapshot


def publish_draft_release(
    release_inputs: dict,
    *,
    tag: str,
    release_dir: Path,
    fetch_runs: Callable[[str, str, str], list[dict]] = fetch_github_workflow_runs,
    fetch_run_sdks: Callable[[str, int], dict[str, str]] = fetch_github_run_sdks,
    fetch_draft_metadata: Callable[[str], dict] = fetch_github_draft_metadata,
    download_draft: Callable[[str, Path], None] = download_github_draft_release,
    promote: Callable[[int], None] = promote_github_draft_release,
) -> list[dict]:
    """Promote a draft GitHub Release only after verifying remote release identity, assets, inner evidence, CI, and pre-promote immutability."""
    handoff_state, revisions = _expected_revisions(release_inputs, allow_candidate=False)
    expected_onboard_commit = revisions.get(RELEASE_REPOSITORY, {}).get("commit")
    if not hex_digest(expected_onboard_commit, 40):
        raise ValueError(f"Missing {RELEASE_REPOSITORY} commit in release-inputs.json")
    publication = release_inputs.get("publication")
    if not isinstance(publication, dict) or publication.get("tag") != tag:
        raise ValueError(f"release-inputs.json publication.tag does not match requested tag {tag!r}")
    runtime = publication.get("runtime")
    if not isinstance(runtime, dict) or not isinstance(runtime.get("name"), str):
        raise ValueError("release-inputs.json publication.runtime is missing")
    assets = release_inputs.get("assets")
    if not isinstance(assets, dict):
        raise ValueError("release-inputs.json must contain an 'assets' object")

    # Verify remote draft object identity, target_commitish == OB_MAIN, and snapshot remote asset inventory before downloading.
    draft_meta = fetch_draft_metadata(tag)
    release_id, initial_remote_snapshot = _extract_remote_draft_snapshot(
        draft_meta, tag=tag, expected_onboard_commit=expected_onboard_commit
    )

    # Verify the local staging directory first, then download and verify the actual draft release.
    expected_digests: dict[str, str] = {
        runtime["name"]: _verify_file_entry(release_dir, runtime["name"], runtime)
    }
    for filename, entry in sorted(assets.items()):
        expected_digests[filename] = _verify_file_entry(release_dir, filename, entry)

    with TemporaryDirectory(prefix="onboard-draft-verify-") as tmp:
        draft_dir = Path(tmp)
        download_draft(tag, draft_dir)
        _verify_file_entry(draft_dir, runtime["name"], runtime)
        for filename, entry in sorted(assets.items()):
            _verify_file_entry(draft_dir, filename, entry)
        _verify_draft_sha256sums(draft_dir, expected_digests, release_inputs)

        downloaded_digests = {entry.name: sha256_file(entry) for entry in draft_dir.iterdir() if entry.is_file()}
        expected_sizes = {entry.name: entry.stat().st_size for entry in draft_dir.iterdir() if entry.is_file()}
        remote_sizes = {name: meta[1] for name, meta in initial_remote_snapshot.items()}
        if remote_sizes != expected_sizes:
            raise ValueError(
                f"Remote draft release asset sizes differ from verified download: "
                f"remote={sorted(remote_sizes.items())}, local={sorted(expected_sizes.items())}"
            )
        for name, (_, _, _, remote_digest) in sorted(initial_remote_snapshot.items()):
            if remote_digest is not None:
                expected_remote_digest = f"sha256:{downloaded_digests[name]}"
                if remote_digest != expected_remote_digest:
                    raise ValueError(
                        f"Remote draft asset {name!r} digest={remote_digest!r} differs from verified "
                        f"download {expected_remote_digest!r}"
                    )

        verified = verify_release_gate(
            release_inputs,
            sdk_dir=draft_dir,
            allow_candidate=False,
            fetch_runs=fetch_runs,
            fetch_run_sdks=fetch_run_sdks,
        )

    # Re-fetch remote draft metadata immediately before promotion to close TOCTOU mutation windows.
    refetched_meta = fetch_draft_metadata(tag)
    refetched_id, refetched_snapshot = _extract_remote_draft_snapshot(
        refetched_meta, tag=tag, expected_onboard_commit=expected_onboard_commit
    )
    if refetched_id != release_id:
        raise ValueError(
            f"Remote draft release id changed before promotion: expected {release_id}, got {refetched_id}"
        )
    if refetched_snapshot != initial_remote_snapshot:
        raise ValueError(
            "Remote draft release assets changed between verification and promotion; aborting publish"
        )
    promote(release_id)
    return verified


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", required=True, type=Path, help="Path to release-inputs.json")
    parser.add_argument("--sdk-dir", required=True, type=Path, help="Directory containing the locked release archives")
    parser.add_argument("--allow-candidate", action="store_true", help="Permit candidate handoff_state for pre-merge checks")
    parser.add_argument(
        "--publish-draft",
        metavar="TAG",
        help="Promote an existing draft GitHub Release only after strict protected-main verification passes",
    )
    parser.add_argument("--gh-bin", default="gh", help="GitHub CLI executable")
    args = parser.parse_args(argv)

    if args.publish_draft and args.allow_candidate:
        print("Release CI verification failed: --publish-draft cannot be combined with --allow-candidate", file=sys.stderr)
        return 1

    try:
        release_inputs = json_object(args.inputs.read_bytes())
        fetch_runs = partial(fetch_github_workflow_runs, gh_bin=args.gh_bin)
        fetch_sdks = partial(fetch_github_run_sdks, gh_bin=args.gh_bin)
        if args.publish_draft:
            results = publish_draft_release(
                release_inputs,
                tag=args.publish_draft,
                release_dir=args.sdk_dir,
                fetch_runs=fetch_runs,
                fetch_run_sdks=fetch_sdks,
                fetch_draft_metadata=partial(fetch_github_draft_metadata, gh_bin=args.gh_bin),
                download_draft=partial(download_github_draft_release, gh_bin=args.gh_bin),
                promote=partial(promote_github_draft_release, gh_bin=args.gh_bin),
            )
        else:
            results = verify_release_gate(
                release_inputs,
                sdk_dir=args.sdk_dir,
                allow_candidate=args.allow_candidate,
                fetch_runs=fetch_runs,
                fetch_run_sdks=fetch_sdks,
            )
    except (ValueError, OSError, subprocess.SubprocessError, zipfile.BadZipFile) as error:
        print(f"Release CI verification failed: {error}", file=sys.stderr)
        return 1
    print(json.dumps({"verified": results}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
