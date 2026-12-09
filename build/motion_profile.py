# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Resolve deployed motion selections against the approved Task methods."""

from typing import NamedTuple


VELOCITY_FIELDS = {"forward_mm_per_s", "lateral_mm_per_s", "yaw_mrad_per_s"}


class MotionMethod(NamedTuple):
    work: dict
    action_id: str
    method: dict
    step: dict
    control_mode: str
    command: dict


def motion_command(method, step):
    identifier = task_method_id(method)
    authority = method.get("manual_authorization_ms")
    if authority is not None and (type(authority) is not int or authority <= 0):
        raise ValueError(f"Motion action has invalid manual authority: {identifier}")
    targets = step.get("allowed_targets")
    if not isinstance(targets, list) or not targets:
        raise ValueError(f"Motion action requires approved targets: {identifier}")
    if len(targets) == 1 and targets[0] is True:
        return {"kind": "transition" if authority is None else "manual_transition"}
    if not all(isinstance(target, dict) and target.keys() == VELOCITY_FIELDS
               and all(type(value) is int and -(2**31) <= value < 2**31 for value in target.values())
               for target in targets):
        raise ValueError(f"Motion action requires velocity targets or a single true target: {identifier}")
    if authority is None:
        return {"kind": "walk", "targets": targets}
    if len(targets) != 1:
        raise ValueError(f"Manual Walk requires one approved initial target: {identifier}")
    return {"kind": "manual_walk", "target": targets[0]}


def task_method_id(method):
    identifier = method.get("method_id")
    if not isinstance(identifier, str) or not identifier.strip():
        raise ValueError("Invalid Task method identity")
    return identifier


def resolve_motion_methods(actions, methods):
    indexed = {}
    for method in methods:
        key = task_method_id(method), method["version"]
        if key in indexed:
            raise ValueError(f"Duplicate Task method: {key}")
        indexed[key] = method

    resolved = []
    selections, selected_methods = set(), set()
    for work in actions:
        keys = work.keys() - {"goal", "initial_pose"}
        if keys != {"id", "method_id", "version", "control_mode"}:
            raise ValueError("Invalid motion selection fields")
        action_id, method_id, control_mode = work["id"], work["method_id"], work["control_mode"]
        version = work["version"]
        if not all(isinstance(value, str) and value.strip() for value in (action_id, method_id, version, control_mode)):
            raise ValueError("Motion selection identities must be nonempty strings")
        key = method_id, version
        method = indexed.get(key)
        if action_id in selections or key in selected_methods or method is None:
            raise ValueError(f"Missing or duplicate selected motion method: {key}")
        steps = method["steps"]
        if (len(steps) != 1 or method.get("locomotion_session") or method.get("decision") is not None
                or steps[0].get("previous_result") is not None):
            raise ValueError(f"Motion action must use one direct Task method: {key}")
        step = steps[0]
        selections.add(action_id)
        selected_methods.add(key)
        resolved.append(MotionMethod(work, action_id, method, step, control_mode, motion_command(method, step)))

    if not resolved:
        raise ValueError("The release requires selected motion actions")
    return resolved


def direct_motion_actions(profile):
    return {item.action_id: (item.method["version"], item.command)
            for item in resolve_motion_methods(profile["motion_actions"], profile["skill"]["task_methods"])}
