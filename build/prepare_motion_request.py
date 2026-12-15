# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Emit the motion qualification signing request JSON for a candidate Simulation Profile."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

CHECKOUT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(CHECKOUT))

from build.integrity import sha256_bytes
from simulation.identities import cpu_placement, simulation_identities
from simulation.launch import (
    LaunchContext,
    control_environment,
    load_profile,
    prepare_device_projection,
)
from simulation.profiles import milliseconds, resolve_pose_profile
from simulation.qualification import collect_motion_selections


def prepare_motion_request(profile: dict, *, capture_readbacks: Path | None = None) -> dict:
    if profile["schema_version"] != 1 or "skill" not in profile:
        raise ValueError("A motion qualification request requires a version 1 Skill Profile")
    identities = simulation_identities(profile, None, launch_browser=False)
    control_uid = identities.get("control", {}).get("user", os.getuid())
    skill_uid = identities.get("skill", {}).get("user", control_uid)
    console_uid = identities.get("console", {}).get("user")
    placement = cpu_placement(profile, os.sched_getaffinity(0))
    observer_cpus = sorted(placement[2]) if placement is not None else None
    with TemporaryDirectory(prefix="ob-request-") as directory:
        run = Path(directory)
        with control_environment(profile, run) as (env, _):
            projected = prepare_device_projection(
                LaunchContext(
                    profile=profile,
                    run=run,
                    state=run / "state",
                    control_uid=control_uid,
                    console_uid=console_uid,
                    observer_cpus=observer_cpus,
                    enable_skill=True,
                    skill_uid=skill_uid,
                )
            )
            skill, actions = projected.skill, projected.actions
            _, motions = collect_motion_selections(
                profile,
                projected.control,
                skill,
                actions,
                run,
                milliseconds(profile["startup_timeout_ms"]),
                env,
                payload_digests=projected.payload_digests,
                capture_readbacks=capture_readbacks,
            )
            entries = {entry["id"]: entry for entry in skill["library"]["entries"]}
            for action, item in zip(actions, motions, strict=True):
                entry = entries[action["entry_id"]]
                artifact = Path(entry["artifact"]).read_bytes()
                item.update(entry_id=entry["id"], wasm_sha256=sha256_bytes(artifact))
    return {"schema_version": 1, "motions": motions, "task_methods": skill["task_methods"]}


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--profile",
        type=Path,
        required=True,
        help="Candidate Simulation Profile JSON",
    )
    parser.add_argument(
        "--pose",
        metavar="NAME",
        help="Bundled start pose name under payload/start-profiles/<NAME>/profile.json",
    )
    parser.add_argument(
        "--capture-readbacks",
        type=Path,
        metavar="DIR",
        default=None,
        help="Save raw check-world and check-policy readbacks into DIR",
    )
    args = parser.parse_args(argv)
    if args.pose is not None:
        if args.profile.parts[-4:-2] == ("payload", "start-profiles"):
            raise ValueError("Pass either --pose NAME or an explicit start-profile path in --profile")
        profile_path = resolve_pose_profile(args.profile, args.pose)
    else:
        profile_path = args.profile
    request = prepare_motion_request(
        load_profile(profile_path, prepare_request=True),
        capture_readbacks=args.capture_readbacks,
    )
    print(json.dumps(request, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (KeyError, OSError, ValueError, RuntimeError) as error:
        sys.exit(f"Onboard motion request: {error}")
