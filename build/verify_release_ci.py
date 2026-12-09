#!/usr/bin/env python3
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
from tempfile import TemporaryDirectory
import zipfile

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build.integrity import hex_digest, parse_sha256sums, sha256_file
from build.locked_json import json_object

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
    if draft_inputs_path.is_file():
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


def download_github_draft_release(tag: str, dest: Path, *, gh_bin: str = "gh") -> None:
    subprocess.run(
        [gh_bin, "release", "download", tag, "--repo", RELEASE_REPOSITORY, "--dir", str(dest)],
        check=True,
        timeout=GH_TIMEOUT_SECONDS,
    )


def promote_github_draft_release(tag: str, *, gh_bin: str = "gh") -> None:
    subprocess.run(
        [gh_bin, "release", "edit", tag, "--repo", RELEASE_REPOSITORY, "--draft=false"],
        check=True,
        timeout=GH_TIMEOUT_SECONDS,
    )


def publish_draft_release(
    release_inputs: dict,
    *,
    tag: str,
    release_dir: Path,
    fetch_runs: Callable[[str, str, str], list[dict]] = fetch_github_workflow_runs,
    fetch_run_sdks: Callable[[str, int], dict[str, str]] = fetch_github_run_sdks,
    download_draft: Callable[[str, Path], None] = download_github_draft_release,
    promote: Callable[[str], None] = promote_github_draft_release,
) -> list[dict]:
    """Promote a draft GitHub Release only after downloading and verifying its uploaded assets and CI."""
    publication = release_inputs.get("publication")
    if not isinstance(publication, dict) or publication.get("tag") != tag:
        raise ValueError(f"release-inputs.json publication.tag does not match requested tag {tag!r}")
    runtime = publication.get("runtime")
    if not isinstance(runtime, dict) or not isinstance(runtime.get("name"), str):
        raise ValueError("release-inputs.json publication.runtime is missing")
    assets = release_inputs.get("assets")
    if not isinstance(assets, dict):
        raise ValueError("release-inputs.json must contain an 'assets' object")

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

        verified = verify_release_gate(
            release_inputs,
            sdk_dir=draft_dir,
            allow_candidate=False,
            fetch_runs=fetch_runs,
            fetch_run_sdks=fetch_run_sdks,
        )
    promote(tag)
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
