# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Regression tests for the current simulation payload boundary."""

from contextlib import nullcontext, redirect_stdout
import hashlib
import importlib.util
import io
import json
import os
from pathlib import Path
import socket
import sys
import tempfile
import types
import unittest
from unittest.mock import patch


LAUNCH = Path(__file__).parents[1] / "simulation" / "launch.py"
SPEC = importlib.util.spec_from_file_location("simulation_launch", LAUNCH)
launch = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(launch)


class ProfilePathTests(unittest.TestCase):
    def test_pose_profiles_reject_voice_settings_and_relay_paths(self):
        profile = {"operator_joint": {}, "executables": {}, "payload": {"directory": "payload"},
                   "runtime_directory": "run", "state_directory": "state"}
        for fields in ({"realtime": {}}, {"executables": {"realtime_relay": "bin/relay"}}):
            with self.subTest(fields=fields), self.assertRaisesRegex(ValueError, "--voice-config"):
                launch.resolve_profile_paths(profile | fields, Path("/opt/onboard"), single_joint_only=True)
        for path in (None, "../control"):
            with self.subTest(path=path), self.assertRaises((TypeError, ValueError)):
                launch.resolve_profile_paths(
                    profile | {"executables": {"control": path}}, Path("/opt/onboard"), single_joint_only=True
                )

    def test_only_checksum_listed_bundled_profiles_use_the_installation_root(self):
        profile = {
            "executables": {"control": "bin/control", "console": "bin/console", "skill": "bin/skill"},
            "payload": {"directory": "payload"},
            "runtime_directory": "runtime",
            "state_directory": "state",
            "skill": {"library": {"manifest": "skills/library.pb", "entries": [{
                "artifact": "skills/walk.wasm", "verification": "payload/report.json",
            }]}},
        }
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "installation"
            bundled = root / "payload/start-profiles/quadrupedal-home/profile.json"
            unsigned = root / "payload/start-profiles/custom/profile.json"
            external = Path(directory) / "deployment/profile.json"
            alias = Path(directory) / "current"
            data = json.dumps(profile).encode()
            for path in (root / "profile.json", bundled, unsigned, external):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
            alias.symlink_to(root, target_is_directory=True)
            (root / "SHA256SUMS").write_text(
                f"{hashlib.sha256(data).hexdigest()}  {bundled.relative_to(root).as_posix()}\n",
                encoding="utf-8",
            )
            with (
                patch.object(launch, "CHECKOUT", root),
                patch.object(launch, "PACKAGED", True),
            ):
                for path, base in ((root / "profile.json", root), (bundled, root),
                                   (alias / bundled.relative_to(root), root),
                                   (external, external.parent)):
                    with self.subTest(path=path):
                        resolved = launch.load_profile(path)
                        for name, member in profile["executables"].items():
                            self.assertEqual(resolved["executables"][name], str(base / member))
                        self.assertEqual(resolved["payload"]["directory"], str(base / "payload"))
                        self.assertEqual(resolved["runtime_directory"], str(base / "runtime"))
                        self.assertEqual(resolved["state_directory"], str(base / "state"))
                        self.assertEqual(resolved["skill"]["library"]["manifest"], str(base / "skills/library.pb"))
                        self.assertEqual(resolved["skill"]["library"]["entries"][0]["artifact"],
                                         str(base / "skills/walk.wasm"))
                # Sealed mode rejects unsigned bundled profiles missing from SHA256SUMS.
                with self.assertRaisesRegex(ValueError, "missing from SHA256SUMS"):
                    launch.load_profile(unsigned, require_checksum=True)
                bundled.write_bytes(data + b"\n")
                with self.assertRaisesRegex(ValueError, "Bundled Simulation Profile SHA-256 differs"):
                    launch.load_profile(bundled, require_checksum=True)
            with patch.object(launch, "CHECKOUT", root):
                resolved = launch.load_profile(external)
                self.assertEqual(resolved["executables"]["control"], str(external.parent / "bin/control"))

    def test_bundled_profile_cannot_redirect_to_another_profile(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "installation"
            bundled = root / "payload/start-profiles/quadrupedal-home/profile.json"
            other = root / "payload/start-profiles/bipedal-transition/profile.json"
            external = Path(directory) / "external.json"
            alias = Path(directory) / "current"
            for path in (bundled, other, external):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b"{}")
            alias.symlink_to(root, target_is_directory=True)
            digest = hashlib.sha256(b"{}").hexdigest()
            (root / "SHA256SUMS").write_text(
                "".join(f"{digest}  {path.relative_to(root).as_posix()}\n" for path in (bundled, other)),
                encoding="utf-8",
            )
            with (
                patch.object(launch, "CHECKOUT", root),
                patch.object(launch, "PACKAGED", True),
            ):
                for target in (other, external):
                    with self.subTest(target=target):
                        bundled.unlink()
                        bundled.symlink_to(target)
                        with self.assertRaisesRegex(ValueError, "cannot use a symbolic link"):
                            launch.load_profile(bundled)
                        with self.assertRaisesRegex(ValueError, "cannot use a symbolic link"):
                            launch.load_profile(alias / bundled.relative_to(root))
                bundled.unlink()
                bundled.parent.rmdir()
                bundled.parent.symlink_to(other.parent, target_is_directory=True)
                with self.assertRaisesRegex(ValueError, "cannot use a symbolic link"):
                    launch.load_profile(bundled)


class ServiceIdentityTests(unittest.TestCase):
    def test_existing_browser_does_not_require_a_browser_uid(self):
        settings = {"control_uid": 22001, "console_uid": 22003, "service_gid": 22000}
        for services in (settings, settings | {"browser_uid": 1000}):
            for realtime in (None, {"relay_uid": 22005}):
                with self.subTest(services=services, realtime=realtime):
                    profile = {"services": services, "operator_joint": {}}
                    identities = launch.simulation_identities(profile, realtime, launch_browser=False)
                    self.assertEqual(identities["console"]["user"], 22003)
                    expected = {"control", "console"}
                    if realtime is not None:
                        expected.add("relay")
                    self.assertEqual(set(identities), expected)

    def test_joint_control_requires_service_identities_even_without_voice(self):
        with self.assertRaisesRegex(ValueError, "requires configured service identities"):
            launch.simulation_identities({"operator_joint": {}}, None, launch_browser=False)

    def test_managed_browser_requires_a_distinct_non_root_uid(self):
        settings = {"control_uid": 22001, "console_uid": 22003, "service_gid": 22000}
        realtime = {"relay_uid": 22005}
        with self.assertRaisesRegex(ValueError, "requires configured service identities"):
            launch.simulation_identities({"services": settings}, realtime, launch_browser=True)
        for uid in (0, settings["console_uid"]):
            with self.subTest(uid=uid), self.assertRaisesRegex(ValueError, "distinct non-root service UIDs"):
                launch.simulation_identities(
                    {"services": settings | {"browser_uid": uid}}, realtime, launch_browser=True,
                )
        identities = launch.simulation_identities(
            {"services": settings | {"browser_uid": 1000}}, realtime, launch_browser=True,
        )
        self.assertEqual(identities["browser"]["user"], 1000)


class ConsoleMediaTests(unittest.TestCase):
    def test_validates_structured_external_media_settings(self):
        media = {
            "camera": {
                "socket": "/run/sensors/view",
                "stream": "view",
                "sensor": "head",
                "max_frame_bytes": 1048576,
            },
            "tactile_previews": {
                "left": {"socket": "/run/sensors/left", "stream": "left", "max_frame_bytes": 65536},
                "right": {"socket": "/run/sensors/right", "stream": "right", "max_frame_bytes": 65536},
            },
            "tactile_states": [
                {"kind": "pressure", "socket": "/run/sensors/load", "stream": "load", "i2c_bus": 4, "i2c_address": 32},
                {
                    "kind": "touch",
                    "socket": "/run/sensors/touch",
                    "stream": "touch",
                    "i2c_bus": 8,
                    "i2c_address": 90,
                    "electrodes": {"3": "Palm"},
                },
            ],
        }
        self.assertEqual(launch.console_media_config(media), media)
        self.assertEqual(launch.console_media_config(None), {})
        self.assertEqual(launch.console_media_config({}), {})

    def test_media_cannot_append_control_or_redirect_the_model(self):
        for bad in (
            {"control": {"scopes": []}},
            {"robot_preview": "/tmp/other-model"},
            {"robot_pose_socket": "/tmp/other.sock"},
            ["--camera-preview", "/run/sensors/view", "view", "head", "1024"],
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                launch.console_media_config(bad)


class MotionActionTests(unittest.TestCase):
    def test_assistant_description_comes_from_the_matching_qualified_contract(self):
        action = {"id": "walk-option", "entry_id": "walk-implementation", "contract_id": "walk",
                  "method_id": "walk-method", "method_version": "2", "binding_id": "body"}
        description = {
            "role": "body",
            "applicable_scenario": "Move the body forward",
            "predispatch_information": "Requires the configured walk entry pose",
            "exit_condition": "Withdraw the original run and confirm release",
        }
        contract = {"id": "walk", "version": "1", **description}
        report = {"library": {"sha256": "installed"}, "entries": [
            {"entry_id": "walk-implementation", "contract": contract},
        ]}
        skill = {"library": {"sha256": "installed"}}
        expected = [{"id": "walk-option", "method_version": "2", "description": description}]
        self.assertEqual(launch.assistant_descriptions([action], skill, report), expected)
        self.assertNotIn("assistant", action)
        with self.assertRaisesRegex(ValueError, "differs from the installed Skill Library"):
            launch.assistant_descriptions([action], skill, report | {"library": {"sha256": "other"}})
        contract["id"] = "other"
        with self.assertRaisesRegex(ValueError, "Missing verified Assistant description"):
            launch.assistant_descriptions([action], skill, report)

    def test_uses_the_installed_method_to_choose_manual_actions(self):
        ids = ("walk", "transition")
        velocity = {"forward_mm_per_s": 100, "lateral_mm_per_s": 0, "yaw_mrad_per_s": 0}
        profile = {
            "motion_actions": [
                {"id": name, "method_id": name, "version": "1", "control_mode": name, "goal": name}
                for name in ids
            ],
            "control": {"hardware": {"joints": [{"name": "joint"}]}},
        }
        skill = {"task_methods": [
            {"method_id": name, "version": "1", "steps": [
                {"entry_id": name, "binding_id": name, "allowed_targets": targets},
            ]}
            for name, targets in zip(ids, ([velocity], [True]), strict=True)
        ], "library": {"entries": [
            {"id": name, "bindings": [{"id": name, "object": "robot", "evidence_source": name}]}
            for name in ids
        ]}}
        modes = {
            "walk": {"tracking": {"policy": {}}},
            "transition": {"tracking": {"policy": {"transition": {"direction": "transition"}}}},
        }
        for manual in (False, True):
            for method in skill["task_methods"]:
                method["manual_authorization_ms"] = 2000 if manual else None
            actions, _, bindings, _ = launch.project_motion_actions(profile, skill, modes, "installation")
            expected_walk = {"kind": "manual_walk", "target": velocity} if manual else {"kind": "walk", "targets": [velocity]}
            self.assertEqual(actions[0]["command"], expected_walk)
            self.assertEqual(actions[1]["command"], {"kind": "manual_transition" if manual else "transition"})
            self.assertEqual([bindings[name]["kind"] for name in ids], list(ids))

        payload_digests = {"walk.json": "a" * 64, "transition.json": "b" * 64}
        for action in profile["motion_actions"]:
            action["initial_pose"] = f"payload/{action['control_mode']}.json"
        actions, _, _, poses = launch.project_motion_actions(profile, skill, modes, "installation", payload_digests)
        for action in actions:
            name = action["control_mode"]
            self.assertEqual(poses[name], {"path": f"payload/{name}.json", "sha256": action["reset_pose_sha256"]})
            self.assertEqual(action["reset_pose_sha256"], payload_digests[f"{name}.json"])
        for invalid in ("payload/../walk.json", "/walk.json", "payload/other.json"):
            with self.subTest(path=invalid), self.assertRaises(ValueError):
                profile["motion_actions"][0]["initial_pose"] = invalid
                launch.project_motion_actions(profile, skill, modes, "installation", payload_digests)
        del profile["motion_actions"][0]["initial_pose"]
        actions, _, _, poses = launch.project_motion_actions(profile, skill, modes, "installation", payload_digests)
        self.assertNotIn("reset_pose_sha256", actions[0])
        self.assertEqual(set(poses), {"transition"})


def _minimal_sim_profile(head_axes: str | None = None) -> dict:
    profile = {
        "scene": "payload/scene/scene.json",
        "initial_pose": "payload/pose.json",
        "operator_joint": {
            "mode": "single_joint",
            "source": {"identity": "console", "generation": 1},
            "observation": {"capacity": 4, "check_period": {"secs": 0, "nanos": 20_000_000}},
        },
        "control": {
            "startup_budget": {"secs": 3, "nanos": 0},
            "local_io_budget": {"secs": 2, "nanos": 0},
            "shutdown_check_period": {"secs": 0, "nanos": 10_000_000},
            "max_connections_per_endpoint": 4,
            "hardware": {"scenario": {}, "joints": [{"id": 1, "name": "body_joint"}]},
            "control": {
                "identity": "simulation",
                "device": {"policy_setup": {"runtime": "payload/ort.so"}},
                "modes": [
                    {"name": "walk", "scope": "body", "tracking": {"policy": {}}},
                    {"name": "single_joint", "scope": "joint"},
                ],
            },
        },
    }
    if head_axes is not None:
        profile["head_axes"] = head_axes
    return profile


class SimulationStartupTests(unittest.TestCase):
    def test_rejects_a_locomotion_session_before_staging(self):
        profile = {"schema_version": 1, "skill": {"task_methods": [{"locomotion_session": True}]}}
        with self.assertRaisesRegex(ValueError, "independent motion actions"):
            launch.launch(profile)

    def test_rejects_profile_supplied_motion_authorization(self):
        for key in ("bounded_simulation", "bounded_motion_window"):
            with self.subTest(key=key), self.assertRaisesRegex(
                ValueError, "cannot supply a bounded motion authorization"
            ):
                launch.launch({"schema_version": 1, "skill": {key: True}})
            with self.subTest(key=key), self.assertRaisesRegex(
                ValueError, "cannot supply a bounded motion authorization"
            ):
                profile = {
                    "executables": {"skill": "bin/skill"},
                    "payload": {"directory": "payload"},
                    "runtime_directory": "run",
                    "state_directory": "state",
                    "skill": {key: True},
                }
                launch.resolve_profile_paths(profile, Path("/tmp"))

    def test_joint_only_projection_keeps_the_world_and_excludes_skill_authority(self):
        head = "gimbal/head.json"
        payload_digests = {"scene/scene.json": "a", "pose.json": "b", head: "c"}
        profile = _minimal_sim_profile(f"payload/{head}") | {
            "payload": {"directory": "payload"},
            "console": {"io_timeout_ms": 100},
            "motion": {
                "machine": "machine", "reference_frame": "world", "reference_point": "body",
                "calibration_version": "1", "max_age_ms": 50,
            },
        }
        run = Path("/run/simulation")
        control, skill, actions = launch.project(
            profile, run, run, 2001, payload_digests=payload_digests, enable_skill=False
        )
        scope = launch.project_operator_joint(profile["operator_joint"], control, 2003)
        binding = control["control"]
        self.assertIsNone(skill)
        self.assertEqual(actions, [])
        self.assertEqual(binding["sources"], [
            {"identity": "console", "generation": 1, "uid": 2003, "role": "independent",
             "modes": ["single_joint"]},
        ])
        self.assertEqual(scope["name"], "joint")
        self.assertEqual(scope["mode"], "single_joint")
        self.assertEqual(binding["modes"], [{"name": "single_joint", "scope": "joint"}])
        self.assertNotIn("policy_setup", binding["device"])
        self.assertFalse(binding["device"]["locomotion_session"])
        self.assertNotIn("motion", control["hardware"])
        self.assertEqual(control["hardware"]["head_axes"]["sha256"], "c")
        self.assertEqual(profile["control"]["control"]["modes"][0]["scope"], "body")

        profile["motion_actions"] = [
            {"id": "walk", "method_id": "walk", "version": "1", "control_mode": "walk", "goal": "walk"}
        ]
        profile["control_source"] = {"identity": "skill", "generation": 1}
        profile["skill"] = {
            "library": {"entries": [{"id": "walk", "bindings": [{
                "id": "walk", "evidence_source": "world", "object": "robot",
            }]}]},
            "limits": {"io_timeout_ms": 100},
            "robot_control": {"readback": {}},
            "task_methods": [{"method_id": "walk", "version": "1", "steps": [{
                "entry_id": "walk", "binding_id": "walk", "allowed_targets": [{
                    "forward_mm_per_s": 0, "lateral_mm_per_s": 0, "yaw_mrad_per_s": 0,
                }],
            }]}],
        }
        with_operator, skill, _ = launch.project(profile, run, run, 2001, payload_digests=payload_digests)
        profile.pop("operator_joint")
        without_operator, skill_only, _ = launch.project(profile, run, run, 2001, payload_digests=payload_digests)
        self.assertEqual(without_operator["control"]["modes"], with_operator["control"]["modes"])
        # Body keeps pure body axes and scope="body"; head gimbal is projected separately.
        self.assertEqual(without_operator["control"]["modes"][0]["scope"], "body")
        self.assertEqual(without_operator["hardware"]["joints"], [{"id": 1, "name": "body_joint"}])
        self.assertEqual(without_operator["hardware"]["head_axes"], with_operator["hardware"]["head_axes"])
        self.assertEqual(skill_only["observation_sources"], skill["observation_sources"])

    def test_running_skill_exit_leaves_the_shared_control_service_in_charge(self):
        runtime = launch.Runtime(Path("/run/simulation"), Path("/state"), 1, 1,
                                 independent_operator=True)
        control = types.SimpleNamespace(poll=lambda: None)
        runtime.services = [("control", control, 1), ("skill", types.SimpleNamespace(poll=lambda: -9), 1)]
        with patch.object(runtime, "report_optional_exit") as report:
            runtime.check()
            report.assert_called_once_with("skill", -9)
        self.assertFalse(runtime.stopping)
        control.poll = lambda: 1
        with self.assertRaisesRegex(RuntimeError, "control exited with status 1"):
            runtime.check()

    def test_desktop_browser_receives_the_loopback_origin(self):
        self.check_console_startup(desktop=True)

    def test_headless_launch_shows_the_origin_after_startup_and_drains_on_stop(self):
        self.check_console_startup(desktop=False)

    def test_headless_launch_cannot_enable_unqualified_bounded_simulation(self):
        self.check_console_startup(desktop=False, bounded_motion=False)

    def test_launch_requires_the_configured_console_origin(self):
        for report in (b"", b"http://127.0.0.1:17855/\n", b"http://127.0.0.1:17856/#fragment\n"):
            with self.subTest(report=report):
                self.check_console_startup(desktop=True, report=report)

    def test_manual_walk_uses_task_control_without_a_joint_scope(self):
        self.check_console_startup(desktop=False, manual_walk=True)

    def test_unsealed_dev_launch_uses_contract_check_and_auto_enables_bounded_simulation(self):
        from simulation import qualification

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            library_sha = "a" * 64
            manifest_bytes = json.dumps({"contract": "onboard-walk-78x23-v1"}).encode()
            manifest_sha = hashlib.sha256(manifest_bytes).hexdigest()
            model_sha = hashlib.sha256(b"new-onnx").hexdigest()
            report_path = root / "walk.verification.pb"
            # VerificationReport: field 4 (passed=true), field 5 (motion_purpose=2 BoundedSimulationExecution)
            report_path.write_bytes(b"\x20\x01\x28\x02")
            skill = {
                "limits": {"task_window_ms": 120_000},
                "socket_path": "/tmp/skill.sock",
                "library": {
                    "sha256": library_sha,
                    "entries": [
                        {
                            "id": "walk-entry",
                            "verification": str(report_path),
                            "evidence": "payload/evidence/walk.json",
                        }
                    ],
                },
                "principals": {str(os.getuid()): {"bindings": ["body"]}},
                "task_methods": [{"method_id": "walk", "version": "1", "steps": [{"entry_id": "walk-entry"}]}],
            }
            control = {
                "sockets": {
                    "control": "/tmp/control-direct.sock",
                    "skill": "/tmp/control.sock",
                    "observations": [],
                },
                "control": {"modes": [{"name": "walking", "tracking": {"policy": {
                    "model": "payload/models/walk.onnx",
                    "manifest": "payload/models/walk.json",
                }}}]},
                "hardware": {},
            }
            actions = [{"id": "forward", "entry_id": "walk-entry", "method_id": "walk",
                        "method_version": "1", "object": "robot", "goal": "Walk",
                        "binding_id": "body", "control_mode": "walking",
                        "command": {"kind": "manual_walk"}}]
            profile = {
                "schema_version": 1, "skill": skill,
                "payload": {"directory": str(root / "payload")},
                "executables": dict.fromkeys(("control", "skill", "console"), "/bin/true"),
                "console": {"port": 17856, "io_timeout_ms": 100, "workers": 3, "control_idle_ms": 1_000},
                "startup_timeout_ms": 100, "shutdown_timeout_ms": 100,
                "state_directory": str(root / "state"), "runtime_directory": str(root),
            }
            seen_bounded: list[bool] = []

            def stage_test_payload(_profile, run_dir, **_kwargs):
                models_dir = run_dir / "payload/models"
                models_dir.mkdir(parents=True, exist_ok=True)
                (models_dir / "walk.onnx").write_bytes(b"new-onnx")
                (models_dir / "walk.json").write_bytes(manifest_bytes)
                return None, {"models/walk.onnx": model_sha, "models/walk.json": manifest_sha}

            def check_skill(run, timeout, command, path, component):
                configured = json.loads(path.read_bytes())
                bounded = bool(configured.get("bounded_simulation", False))
                seen_bounded.append(bounded)
                # Mirror real Skill Runtime: manual_authorization_ms rejects BoundedSimulationExecution unless bounded=True
                if not bounded:
                    raise ValueError("Skill Runtime configuration rejected: invalid approved manual motion authority")
                contract = {"id": "walk-contract", "sha256": "c" * 64}
                binding = {"binding_id": "body", "object": "robot", "dispatch": {"mode": "walking"}}
                step = {"entry_id": "walk-entry", "entry_sha256": "e" * 64, "binding_id": "body", "contract": contract}
                return {"skill_catalog": {
                    "schema_version": 1, "library_format_version": 2, "library": {"sha256": library_sha},
                    "entries": [{
                        "entry_id": "walk-entry", "entry_sha256": step["entry_sha256"], "contract": contract,
                        "bindings": [binding], "execution_allowed": bounded,
                        "verification": {"motion_purpose": "bounded_simulation_execution"},
                        "metadata": {"display_name": "Walk", "maturity": "stable", "required_warnings": [], "materials": []},
                    }],
                    "task_methods": [{
                        "method_id": "walk", "version": "1", "steps": [step],
                        "operations": ["start", "cancel", "update_target", "stop"], "execution_allowed": bounded,
                    }],
                }}

            context = launch.LaunchContext(
                profile=profile, run=root, state=root / "state",
                control_uid=os.getuid(), console_uid=os.getuid(),
                observer_cpus=None, enable_skill=True, skill_uid=os.getuid(), sealed=False,
            )
            with (
                patch.object(launch, "stage_payload", side_effect=stage_test_payload),
                patch.object(launch, "project", return_value=(control, skill, actions)),
                patch.object(qualification, "collect_motion_selections", return_value=(root / "control.json", [])) as q_collect,
                patch.object(launch, "qualify_motion_evidence") as q_evidence,
                patch.object(launch, "qualify_managed_configuration", side_effect=check_skill),
            ):
                prepared = launch.prepare_launch(context, timeout=5.0, env={})
            q_collect.assert_called_once()
            q_evidence.assert_not_called()
            self.assertEqual(seen_bounded, [True])
            self.assertEqual(len(prepared.actions), 1)

            # Non-bounded reports (QualifiedEffect=3) and malformed/symlink reports must fail closed.
            self.assertFalse(qualification.uses_bounded_simulation_reports(skill, []))
            for bad_payload in (
                b"\x20\x01\x28\x03",  # QualifiedEffect (3), not BoundedSimulationExecution (2)
                b"\x00\x00",  # illegal field number 0
                b"\x28\x80",  # truncated varint
                b"\x28" + b"\x80" * 9 + b"\x02",  # overflowing 10th-byte varint
                b"\x0a\x05abc",  # truncated length-delimited field
                b"\x28\x02\x2a\x01\x00",  # field 5 wrong wire type (len-delimited)
                b"\x28\x02\x28\x02",  # duplicate field 5
                b"\x33\x00",  # unsupported group wire type (3)
            ):
                report_path.write_bytes(bad_payload)
                self.assertFalse(qualification.uses_bounded_simulation_reports(skill, actions), bad_payload)
            report_path.write_bytes(b"\x20\x01\x28\x02")
            self.assertTrue(qualification.uses_bounded_simulation_reports(skill, actions))

            # Symlink verification report must be rejected (O_NOFOLLOW).
            link_report = root / "walk.link.pb"
            link_report.symlink_to(report_path)
            symlink_skill = json.loads(json.dumps(skill))
            symlink_skill["library"]["entries"][0]["verification"] = str(link_report)
            self.assertFalse(qualification.uses_bounded_simulation_reports(symlink_skill, actions))

            # Mixed bounded + non-bounded actions must NOT enable bounded_simulation.
            other_report = root / "other.verification.pb"
            other_report.write_bytes(b"\x20\x01\x28\x03")
            mixed_skill = json.loads(json.dumps(skill))
            mixed_skill["library"]["entries"].append({"id": "other-entry", "verification": str(other_report)})
            mixed_actions = [*actions, {**actions[0], "id": "other", "entry_id": "other-entry"}]
            self.assertFalse(qualification.uses_bounded_simulation_reports(mixed_skill, mixed_actions))

            # Wrong manifest contract fails closed even in unsealed dev mode.
            manifest_bytes = json.dumps({"contract": "onboard-transition-78x23-v1"}).encode()
            with (
                patch.object(launch, "stage_payload", side_effect=stage_test_payload),
                patch.object(launch, "project", return_value=(control, skill, actions)),
                patch.object(qualification, "collect_motion_selections", return_value=(root / "control.json", [])),
                patch.object(launch, "qualify_managed_configuration", side_effect=check_skill),
                self.assertRaisesRegex(ValueError, "Control policy contract"),
            ):
                launch.prepare_launch(context, timeout=5.0, env={})

    def check_console_startup(self, *, desktop, bounded_motion=True, report=None, manual_walk=False):
        origin = "http://127.0.0.1:17856/"
        ready = (origin + "\n").encode()
        console_report = ready if report is None else report
        launches = console_report == ready
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            output = io.StringIO()
            skill = {
                "limits": {"task_window_ms": 120_000},
                "socket_path": "/tmp/skill.sock",
                "task_methods": [{
                    "method_id": "walk", "version": "1",
                    "steps": [{"entry_id": "walk"}],
                }],
            }
            model_bytes = b"onnx"
            manifest_bytes = json.dumps({"contract": "onboard-walk-78x23-v1"}).encode()
            model_sha = hashlib.sha256(model_bytes).hexdigest()
            manifest_sha = hashlib.sha256(manifest_bytes).hexdigest()
            profile = {
                "schema_version": 1, "skill": skill,
                "payload": {"directory": str(root / "payload")},
                "executables": dict.fromkeys(
                    ("control", "skill", "console"), "/bin/true",
                ),
                "console": {"port": 17856, "io_timeout_ms": 100, "workers": 3},
                "startup_timeout_ms": 100, "shutdown_timeout_ms": 100,
                "state_directory": str(root / "state"), "runtime_directory": str(root),
            }
            if manual_walk:
                profile["console"]["control_idle_ms"] = 1_000
            if desktop:
                profile["browser"] = ["/bin/true"]
            control = {
                "sockets": {
                    "control": "/tmp/control-direct.sock",
                    "skill": "/tmp/control.sock",
                    "observations": [],
                },
                "control": {"modes": []},
                "hardware": {},
            }
            library_sha = "a" * 64
            skill["library"] = {"sha256": library_sha}
            skill["principals"] = {str(os.getuid()): {"bindings": ["body"]}}
            control["control"]["modes"] = [{"name": "walking", "tracking": {"policy": {
                "model": "payload/models/walk.onnx",
                "manifest": "payload/models/walk.json",
            }}}]
            actions = [{"id": "forward", "entry_id": "walk-entry", "method_id": "walk",
                        "method_version": "1", "object": "robot", "goal": "Walk",
                        "binding_id": "body", "control_mode": "walking",
                        "command": {"kind": "manual_walk" if manual_walk else "walk"}}]
            visible_actions = [actions[0] | {
                "contract_id": "walk-contract",
                "library_sha256": library_sha,
                "display_name": "Walk",
                "maturity": "stable",
            }]
            names = []
            skill_notify = None

            def send_stopping():
                with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
                    channel.sendto(b"STOPPING=1", skill_notify)

            def start(runtime, name, argv, **options):
                nonlocal skill_notify
                names.append(name)
                if name == "skill":
                    skill_notify = options["env"]["NOTIFY_SOCKET"]
                    installed = json.loads(Path(argv[-1]).read_bytes())
                    self.assertEqual(installed["limits"]["task_window_ms"], 120_000)
                    self.assertNotIn("bounded_motion_window", installed)
                    if bounded_motion:
                        self.assertIs(installed["bounded_simulation"], True)
                    else:
                        self.assertNotIn("bounded_simulation", installed)
                if name == "console":
                    self.assertTrue(options["pipe"])
                    self.assertEqual(argv[1:3], ["serve", "--config"])
                    console_cfg = json.loads(Path(argv[3]).read_bytes())
                    self.assertEqual(console_cfg["version"], 1)
                    self.assertEqual(console_cfg["task"]["socket"], skill["socket_path"])
                    self.assertEqual("idle_timeout_ms" in console_cfg.get("control", {}), manual_walk)
                    self.assertNotIn("scopes", console_cfg.get("control", {}))
                    self.assertEqual(console_cfg["observations"]["body"]["local_max_age_ms"], 2500)
                    if manual_walk:
                        self.assertEqual(console_cfg["control"]["idle_timeout_ms"], 1000)
                    self.assertEqual((runtime.run / "browser").exists(), desktop)
                    motion_path = Path(console_cfg["task"]["motion_actions"])
                    self.assertEqual(json.loads(motion_path.read_bytes()), visible_actions)
                if name == "browser":
                    self.assertEqual(argv, ["/bin/true", origin])
                return types.SimpleNamespace(stdout=io.BytesIO(console_report))

            def qualify(profile, control, installed, actions, run, timeout, env, **_kwargs):
                if bounded_motion:
                    installed["bounded_simulation"] = True
                return root / "control.json", bounded_motion

            def cold_check(run, timeout, command, path, component, **_kwargs):
                configured = json.loads(path.read_bytes())
                if component == "Console":
                    self.assertEqual(configured["version"], 1)
                    self.assertEqual(configured["target_kind"], "simulation")
                    return {"config_sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
                self.assertEqual(configured.get("bounded_simulation", False), bounded_motion)
                self.assertEqual(configured["limits"]["task_window_ms"], 120_000)
                contract = {"id": "walk-contract", "sha256": "c" * 64}
                binding = {"binding_id": "body", "object": "robot", "dispatch": {"mode": "walking"}}
                step = {"entry_id": "walk-entry", "entry_sha256": "e" * 64, "binding_id": "body", "contract": contract}
                ops = ["start", "cancel"] + (["update_target", "stop"] if manual_walk else [])
                return {"skill_catalog": {
                    "schema_version": 1, "library_format_version": 2, "library": {"sha256": library_sha},
                    "entries": [{"entry_id": "walk-entry", "entry_sha256": step["entry_sha256"], "contract": contract,
                                 "bindings": [binding], "execution_allowed": True,
                                 "metadata": {
                                     "display_name": "Walk", "maturity": "stable",
                                     "required_warnings": [],
                                     "materials": [],
                                 }}],
                    "task_methods": [{"method_id": "walk", "version": "1", "steps": [step],
                                      "operations": ops, "execution_allowed": True}],
                }}

            def stage_test_payload(_profile, run_dir, **_kwargs):
                models_dir = run_dir / "payload/models"
                models_dir.mkdir(parents=True, exist_ok=True)
                (models_dir / "walk.onnx").write_bytes(model_bytes)
                (models_dir / "walk.json").write_bytes(manifest_bytes)
                return None, {
                    "models/walk.onnx": model_sha,
                    "models/walk.json": manifest_sha,
                }

            if not launches:
                result = self.assertRaisesRegex(RuntimeError, "configured loopback origin")
            else:
                result = nullcontext()
            with (
                redirect_stdout(output),
                patch.object(launch, "stage_installed_control_runtime"),
                patch.object(launch, "stage_payload", side_effect=stage_test_payload),
                patch.object(launch, "project", return_value=(control, skill, actions)),
                patch.object(launch, "qualify_motion_evidence", side_effect=qualify),
                patch.object(launch, "qualify_managed_configuration", side_effect=cold_check) as check_managed,
                patch.object(launch, "snapshot_environment", return_value={}),
                patch.object(launch, "service_ready"),
                patch.object(launch.signal, "signal"),
                patch.object(launch.Runtime, "start", start),
                patch.object(launch.Runtime, "wait"),
                patch.object(launch.Runtime, "stop", side_effect=send_stopping) as stop,
                patch.object(launch.Runtime, "check", launch.Runtime.signal_stop),
                result,
            ):
                launch.launch(profile, sealed=True, checksums={"profile.json": "0" * 64})
            stop.assert_called_once()
            self.assertEqual(check_managed.call_count, 2)
            self.assertEqual(names.count("browser"), int(desktop and launches))
            lines = output.getvalue().splitlines()
            self.assertEqual("Onboard simulation ready" in lines, launches)
            self.assertEqual(f"Open Web Console at {origin}" in lines, launches)
            self.assertFalse(list(root.glob("ob-*")))


class PayloadBoundaryTests(unittest.TestCase):
    def setUp(self):
        self.workspace = tempfile.TemporaryDirectory(prefix="simulation-payload-")
        root = Path(self.workspace.name)
        self.source = root / "source"
        self.source.mkdir()
        self.scene = self.source / "scene/scene.json"
        self.scene.parent.mkdir()
        self.scene.write_bytes(b"scene")
        self.scene_digest = hashlib.sha256(self.scene.read_bytes()).hexdigest()
        self.profile = {
            "scene": "payload/scene/scene.json",
            "payload": {"directory": str(self.source)},
            "control": {"control": {"modes": [
                {"name": "quadrupedal_walk", "tracking": {"policy": {
                    "model": "payload/models/quadrupedal_walk/model.onnx",
                    "manifest": "payload/models/quadrupedal_walk/manifest.json",
                }}},
            ]}},
        }
        fake = types.ModuleType("simulation.mujoco.scene_assets")

        def stage_scene(source, expected, target):
            target.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            target.write_bytes(source.read_bytes())

        fake.stage_scene = stage_scene
        self.modules = {
            name: sys.modules.get(name)
            for name in ("simulation", "simulation.mujoco", "simulation.mujoco.scene_assets")
        }
        sys.modules.setdefault("simulation", types.ModuleType("simulation"))
        sys.modules.setdefault("simulation.mujoco", types.ModuleType("simulation.mujoco"))
        sys.modules["simulation.mujoco.scene_assets"] = fake

    def tearDown(self):
        for name, module in self.modules.items():
            if module is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = module
        self.workspace.cleanup()

    def test_stages_locked_scene(self):
        run = Path(self.workspace.name) / "run"
        _, digests = launch.stage_payload(self.profile, run)
        self.assertEqual((run / "payload/scene/scene.json").read_bytes(), b"scene")
        self.assertEqual(digests["scene/scene.json"], self.scene_digest)

    def test_rejects_payload_root_symlink(self):
        outside = Path(self.workspace.name) / "outside"
        outside.mkdir()
        payload = Path(self.workspace.name) / "payload"
        payload.symlink_to(outside, target_is_directory=True)
        self.profile["payload"]["directory"] = str(payload)
        with self.assertRaisesRegex(ValueError, "real directory"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run")

    def test_rejects_scene_parent_symlink(self):
        outside = Path(self.workspace.name) / "outside"
        outside.mkdir()
        (outside / "scene.json").write_bytes(b"scene")
        self.scene.unlink()
        self.scene.parent.rmdir()
        self.source.joinpath("scene").symlink_to(outside, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "opened safely"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run")

    def test_rejects_payload_member_symlink(self):
        member = self.source / "model.bin"
        member.symlink_to(self.scene)
        with self.assertRaisesRegex(ValueError, "opened safely"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run")

    def test_sealed_mode_rejects_missing_or_tampered_payload_member(self):
        checksums = {
            "payload/scene/scene.json": self.scene_digest,
            "payload/model.bin": hashlib.sha256(b"expected").hexdigest(),
        }
        with self.assertRaisesRegex(ValueError, "unavailable"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run-missing", checksums=checksums)
        (self.source / "model.bin").write_bytes(b"tampered")
        with self.assertRaisesRegex(ValueError, "digest mismatch"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run-tampered", checksums=checksums)
        (self.source / "model.bin").write_bytes(b"expected")
        _, digests = launch.stage_payload(self.profile, Path(self.workspace.name) / "run-ok", checksums=checksums)
        self.assertEqual(digests["model.bin"], checksums["payload/model.bin"])

    def test_models_dir_overrides_flat_and_nested_layouts_and_fails_closed(self):
        orig_dir = self.source / "models/quadrupedal_walk"
        orig_dir.mkdir(parents=True)
        (orig_dir / "model.onnx").write_bytes(b"old-onnx")
        (orig_dir / "manifest.json").write_bytes(b'{"contract":"onboard-walk-78x23-v1"}')

        flat_dir = Path(self.workspace.name) / "flat-models"
        flat_dir.mkdir()
        (flat_dir / "quadrupedal_walk.onnx").write_bytes(b"new-flat-onnx")
        (flat_dir / "quadrupedal_walk.manifest.json").write_bytes(b'{"contract":"onboard-walk-78x23-v1","v":2}')
        run_flat = Path(self.workspace.name) / "run-flat"
        _, digests = launch.stage_payload(self.profile, run_flat, models_dir=flat_dir)
        self.assertEqual((run_flat / "payload/models/quadrupedal_walk/model.onnx").read_bytes(), b"new-flat-onnx")
        self.assertEqual(
            digests["models/quadrupedal_walk/model.onnx"],
            hashlib.sha256(b"new-flat-onnx").hexdigest(),
        )

        nested_dir = Path(self.workspace.name) / "nested-models"
        (nested_dir / "quadrupedal_walk").mkdir(parents=True)
        (nested_dir / "quadrupedal_walk/model.onnx").write_bytes(b"new-nested-onnx")
        (nested_dir / "quadrupedal_walk/manifest.json").write_bytes(b'{"contract":"onboard-walk-78x23-v1","v":3}')
        run_nested = Path(self.workspace.name) / "run-nested"
        _, digests = launch.stage_payload(self.profile, run_nested, models_dir=nested_dir)
        self.assertEqual((run_nested / "payload/models/quadrupedal_walk/model.onnx").read_bytes(), b"new-nested-onnx")
        self.assertEqual(
            digests["models/quadrupedal_walk/model.onnx"],
            hashlib.sha256(b"new-nested-onnx").hexdigest(),
        )

        # Missing companion manifest fails closed; empty dir fails closed; sealed + models_dir fails closed.
        (flat_dir / "quadrupedal_walk.manifest.json").unlink()
        with self.assertRaisesRegex(ValueError, "unavailable"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run-bad", models_dir=flat_dir)
        empty_dir = Path(self.workspace.name) / "empty-models"
        empty_dir.mkdir()
        with self.assertRaisesRegex(ValueError, "No matching policy overrides"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run-empty", models_dir=empty_dir)
        with self.assertRaisesRegex(ValueError, "--sealed cannot be combined with --models-dir"):
            launch.stage_payload(
                self.profile,
                Path(self.workspace.name) / "run-conflict",
                checksums={"payload/scene/scene.json": self.scene_digest},
                models_dir=nested_dir,
            )


class DesktopExperienceTests(unittest.TestCase):
    def test_bundled_overlay_profile_merges_base_and_verifies_both_checksums(self):
        base = {
            "executables": {"control": "bin/control", "console": "bin/console", "skill": "bin/skill"},
            "payload": {"directory": "payload"},
            "runtime_directory": "runtime",
            "state_directory": "state",
            "initial_pose": "payload/base.json",
            "control": {"hardware": {"scenario": {"mode_actuation": {"walk": {"kp_gain": 1.0}}}}},
            "skill": {"library": {"manifest": "skills/library.pb", "entries": [{
                "artifact": "skills/walk.wasm", "verification": "skills/walk.verification.pb",
            }]}},
        }
        overlay = {
            "extends": "profile.json",
            "initial_pose": "payload/quadrupedal.json",
            "control": {"hardware": {"scenario": {"mode_actuation": {"walk": {"entry_targets_rad": {"hip": 0.1}}}}}},
            "skill": {"library": {"manifest": "payload/start-profiles/quadrupedal-home/library.pb", "entries": [{
                "artifact": "skills/walk.wasm", "verification": "payload/start-profiles/quadrupedal-home/walk.verification.pb",
            }]}},
        }
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "installation"
            base_path = root / "profile.json"
            overlay_path = root / "payload/start-profiles/quadrupedal-home/profile.json"
            overlay_path.parent.mkdir(parents=True)
            base_bytes = json.dumps(base).encode()
            overlay_bytes = json.dumps(overlay).encode()
            base_path.write_bytes(base_bytes)
            overlay_path.write_bytes(overlay_bytes)
            sums = (
                f"{hashlib.sha256(base_bytes).hexdigest()}  profile.json\n"
                f"{hashlib.sha256(overlay_bytes).hexdigest()}  payload/start-profiles/quadrupedal-home/profile.json\n"
            )
            (root / "SHA256SUMS").write_text(sums, encoding="utf-8")
            with patch.object(launch, "CHECKOUT", root), patch.object(launch, "PACKAGED", True):
                resolved = launch.load_profile(overlay_path, require_checksum=True)
                self.assertEqual(resolved["initial_pose"], "payload/quadrupedal.json")
                self.assertEqual(resolved["payload"], {"directory": str(root / "payload")})
                self.assertEqual(resolved["control"]["hardware"]["scenario"]["mode_actuation"]["walk"],
                                 {"kp_gain": 1.0, "entry_targets_rad": {"hip": 0.1}})
                self.assertEqual(resolved["skill"]["library"]["manifest"],
                                 str(root / "payload/start-profiles/quadrupedal-home/library.pb"))
                self.assertNotIn("extends", resolved)

                # Tampering with the base profile fails SHA-256 verification.
                base_path.write_bytes(base_bytes + b"\n")
                with self.assertRaisesRegex(ValueError, "SHA-256 differs"):
                    launch.load_profile(overlay_path, require_checksum=True)

                # Chained inheritance is rejected.
                chained = base | {"extends": "other.json"}
                chained_bytes = json.dumps(chained).encode()
                base_path.write_bytes(chained_bytes)
                (root / "other.json").write_bytes(base_bytes)
                (root / "SHA256SUMS").write_text(
                    f"{hashlib.sha256(chained_bytes).hexdigest()}  profile.json\n"
                    f"{hashlib.sha256(overlay_bytes).hexdigest()}  payload/start-profiles/quadrupedal-home/profile.json\n"
                    f"{hashlib.sha256(base_bytes).hexdigest()}  other.json\n",
                    encoding="utf-8",
                )
                with self.assertRaisesRegex(ValueError, "cannot chain"):
                    launch.load_profile(overlay_path)

                # Missing bundled profile checksum is rejected even at top level.
                (root / "SHA256SUMS").write_text(
                    f"{hashlib.sha256(base_bytes).hexdigest()}  profile.json\n",
                    encoding="utf-8",
                )
                base_path.write_bytes(base_bytes)
                with self.assertRaisesRegex(ValueError, "missing from SHA256SUMS"):
                    launch.load_profile(overlay_path, require_checksum=True)

                # Direct self-inheritance cycle is rejected immediately.
                cyclic = base | {"extends": "profile.json"}
                cyclic_bytes = json.dumps(cyclic).encode()
                base_path.write_bytes(cyclic_bytes)
                (root / "SHA256SUMS").write_text(
                    f"{hashlib.sha256(cyclic_bytes).hexdigest()}  profile.json\n",
                    encoding="utf-8",
                )
                with self.assertRaisesRegex(ValueError, "inheritance cycle"):
                    launch.load_profile(base_path)

    def test_pose_selector_lists_and_resolves_bundled_start_poses(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "profile.json").write_text('{"pose_name": "bipedal-home"}')
            for name in ("quadrupedal-home", "bipedal-transition"):
                path = root / "payload/start-profiles" / name / "profile.json"
                path.parent.mkdir(parents=True)
                path.write_text("{}")
            self.assertEqual(launch.available_poses(root), ["bipedal-home", "bipedal-transition", "quadrupedal-home"])
            self.assertEqual(
                launch.resolve_pose_profile(root / "profile.json", "bipedal-home"),
                root / "profile.json",
            )
            self.assertEqual(
                launch.resolve_pose_profile(root / "profile.json", "quadrupedal-home"),
                root / "payload/start-profiles/quadrupedal-home/profile.json",
            )
            with self.assertRaisesRegex(ValueError, "Invalid start pose"):
                launch.resolve_pose_profile(root / "profile.json", "../escape")
            with self.assertRaisesRegex(ValueError, "bipedal-home, bipedal-transition, quadrupedal-home"):
                launch.resolve_pose_profile(root / "profile.json", "missing-pose")
            (root / "profile.json").write_text("{}")
            self.assertEqual(launch.available_poses(root), ["bipedal-transition", "default", "quadrupedal-home"])
            self.assertEqual(
                launch.resolve_pose_profile(root / "profile.json", "default"),
                root / "profile.json",
            )

    def test_long_runtime_directory_uses_short_ephemeral_socket_root(self):
        with tempfile.TemporaryDirectory() as directory:
            nested = Path(directory) / ("very-long-desktop-extraction-directory-" * 3) / "onboard-simulation"
            runtime_dir = nested / "runtime"
            runtime_dir.mkdir(parents=True)
            with launch.ExitStack() as resources:
                socket_root = launch.select_socket_root(runtime_dir, resources)
                self.assertNotEqual(socket_root, runtime_dir)
                longest = socket_root / "control" / "console-observation.sock"
                self.assertLessEqual(len(os.fsencode(longest)), launch.UNIX_SOCKET_PATH_LIMIT)
                self.assertTrue(socket_root.is_dir())
            self.assertFalse(socket_root.exists())

    def test_single_user_desktop_mode_projects_shared_role_uid_and_remaps_console_principal(self):
        uid = os.getuid()
        profile = {
            "schema_version": 1,
            "scene": "payload/scene/scene.json",
            "initial_pose": "payload/pose.json",
            "payload": {"directory": "payload"},
            "services": {"control_uid": 22001, "console_uid": 22003, "service_gid": 22000},
            "console": {"io_timeout_ms": 100, "port": 17857, "workers": 3, "control_idle_ms": 1000},
            "motion": {
                "machine": "machine", "reference_frame": "world", "reference_point": "body",
                "calibration_version": "1", "max_age_ms": 50,
            },
            "control_source": {"identity": "sim-skill", "generation": 1},
            "motion_actions": [
                {"id": "walk", "method_id": "walk", "version": "1", "control_mode": "walk", "goal": "walk"}
            ],
            "operator_joint": {
                "mode": "single_joint", "source": {"identity": "sim-console", "generation": 1},
                "observation": {"capacity": 4, "check_period": {"secs": 0, "nanos": 20_000_000}},
            },
            "control": {
                "hardware": {"scenario": {}, "joints": [{"id": 1, "name": "body_joint"}]},
                "control": {
                    "identity": "simulation",
                    "device": {"policy_setup": {"runtime": "payload/ort.so"}},
                    "modes": [
                        {"name": "walk", "scope": "body", "tracking": {"policy": {}}},
                        {"name": "single_joint", "scope": "joint"},
                    ],
                },
            },
            "skill": {
                "principals": {"22003": {"principal": "console", "bindings": ["walk"]}},
                "library": {"entries": [{"id": "walk", "bindings": [{
                    "id": "walk", "evidence_source": "world", "object": "robot",
                }]}]},
                "limits": {"io_timeout_ms": 100},
                "robot_control": {"readback": {}},
                "task_methods": [{"method_id": "walk", "version": "1", "steps": [{
                    "entry_id": "walk", "binding_id": "walk", "allowed_targets": [{
                        "forward_mm_per_s": 0, "lateral_mm_per_s": 0, "yaw_mrad_per_s": 0,
                    }],
                }]}],
            },
        }
        run = Path("/tmp/ob-run")
        sock = Path("/tmp/ob-sock")
        control, skill, _ = launch.project(
            profile, run, run, uid,
            payload_digests={"scene/scene.json": "a" * 64, "pose.json": "b" * 64},
            skill_uid=uid, socket_root=sock,
            remap_console_principal=(22003, uid),
        )
        self.assertEqual(control["sockets"]["control"], str(sock / "control" / "control.sock"))
        self.assertEqual(skill["socket_path"], str(sock / "skill" / "task.sock"))
        self.assertIn(str(uid), skill["principals"])
        self.assertNotIn("22003", skill["principals"])

        # Strict multi-UID mode rejects shared UID with skill_runtime.
        with self.assertRaisesRegex(ValueError, "independent Console source"):
            launch.project_operator_joint(profile["operator_joint"], control, uid, allow_shared_role_uid=False)

        # Single-user desktop mode permits independent + skill_runtime on the same UID with distinct identities.
        scope = launch.project_operator_joint(profile["operator_joint"], control, uid, allow_shared_role_uid=True)
        self.assertEqual(scope["socket"], str(sock / "control" / "control.sock"))
        self.assertEqual(len(control["control"]["sources"]), 2)
        self.assertEqual({s["role"] for s in control["control"]["sources"]}, {"skill_runtime", "independent"})

        # S2 host still requires root supervision.
        with patch.object(os, "geteuid", return_value=1000):
            s2_profile = profile | {
                "executables": {"control": "/bin/true", "console": "/bin/true", "skill": "/bin/true"},
                "startup_timeout_ms": 100, "shutdown_timeout_ms": 100,
                "runtime_directory": "/tmp", "state_directory": "/tmp",
                "s2_host": {"entry": "payload/s2.js", "settings": {}},
            }
            with self.assertRaisesRegex(ValueError, "S2 host requires root supervision"):
                launch.launch(s2_profile)

    def test_qualify_motion_evidence_invokes_skill_runtime_for_linux_x86_64(self):
        profile = {
            "executables": {"control": "/opt/bin/control", "skill": "/opt/bin/skill"},
            "payload": {"directory": "payload"},
        }
        payload_digests = {"evidence/walk.json": "e" * 64}
        skill = {
            "library": {
                "manifest": "/opt/skills/library.pb",
                "sha256": "a" * 64,
                "entries": [{
                    "id": "walk", "verification": "/opt/skills/walk.verification.pb",
                    "evidence": "payload/evidence/walk.json",
                }],
            },
            "task_methods": [{"method_id": "walk", "version": "1", "steps": []}],
        }
        actions = [{"entry_id": "walk"}]
        motions = [{"selection": {"method_id": "walk"}, "grid": {}, "receipt_capacity": 3}]
        from simulation import qualification

        with (
            patch.object(qualification, "collect_motion_selections", return_value=(Path("/tmp/control.json"), motions)),
            patch.object(qualification, "check_configuration", return_value=b'{"bounded_motion": true}') as check,
        ):
            _, bounded = qualification.qualify_motion_evidence(
                profile, {}, skill, actions, Path("/tmp/run"), 5.0, {}, payload_digests=payload_digests
            )
        self.assertTrue(bounded)
        self.assertTrue(skill["bounded_simulation"])
        self.assertEqual(check.call_args.args[0], ["/opt/bin/skill", "check-motion-evidence", "--target", "linux-x86_64"])

    def test_default_cpu_placement_prefers_performance_cores_and_avoids_smt_siblings(self):
        from simulation import identities

        def homogeneous_topology(allowed):
            return [{cpu} for cpu in sorted(allowed)], {cpu: (0, 0) for cpu in allowed}

        def hybrid_topology(allowed):
            # Mirror hybrid P-core / E-core host: cpus 0-3 fast P-cores (cap 1024/1004, 4.7 GHz),
            # cpus 4-15 slower E/LPE-cores.
            groups = [{cpu} for cpu in sorted(allowed)]
            perf = {
                cpu: (1024 if cpu == 3 else 1004, 4_700_000) if cpu < 4 else (637, 3_300_000)
                for cpu in allowed
            }
            return groups, perf

        def smt_topology(allowed):
            # 2 physical cores with SMT siblings: {0, 2} and {1, 3}.
            groups = [g for g in ({0, 2} & allowed, {1, 3} & allowed) if g]
            perf = {cpu: (1024, 4_500_000) for cpu in allowed}
            return groups, perf

        with (
            patch.object(identities, "_find_taskset", return_value="/usr/bin/taskset"),
            patch.object(Path, "resolve", return_value=Path("/usr/bin/taskset")),
            patch.object(identities, "_probe_default_affinity", return_value=True) as probe,
        ):
            with patch.object(identities, "_read_cpu_topology", side_effect=homogeneous_topology):
                self.assertIsNone(identities.cpu_placement({}, set(range(16)), allow_default=False))
                self.assertIsNone(identities.cpu_placement({}, {0}, allow_default=True))
                self.assertIsNone(
                    identities.cpu_placement({"cpu_affinity": None}, set(range(16)), allow_default=True)
                )
                self.assertEqual(
                    identities.cpu_placement({}, {0, 1}, allow_default=True),
                    ("/usr/bin/taskset", {0}, {1}),
                )
                self.assertEqual(
                    identities.cpu_placement(
                        {"cpu_affinity": {"control": [2], "services": [0, 1]}},
                        set(range(4)),
                        allow_default=True,
                    ),
                    ("/usr/bin/taskset", {2}, {0, 1}),
                )
            with patch.object(identities, "_read_cpu_topology", side_effect=hybrid_topology):
                # Must select highest-capacity/frequency P-cores {3, 0}, never low-power E-cores {14, 15}.
                self.assertEqual(
                    identities.cpu_placement({}, set(range(16)), allow_default=True),
                    ("/usr/bin/taskset", {0, 3}, set(range(16)) - {0, 3}),
                )
            with patch.object(identities, "_read_cpu_topology", side_effect=smt_topology):
                # Control and services must never share SMT siblings on the same physical core.
                self.assertEqual(
                    identities.cpu_placement({}, {0, 1, 2, 3}, allow_default=True),
                    ("/usr/bin/taskset", {0, 2}, {1, 3}),
                )
                # Single physical core with two SMT threads must fall back to unpinned.
                self.assertIsNone(identities.cpu_placement({}, {0, 2}, allow_default=True))
            probe.return_value = False
            with patch.object(identities, "_read_cpu_topology", side_effect=homogeneous_topology):
                self.assertIsNone(identities.cpu_placement({}, set(range(4)), allow_default=True))

    def test_probe_default_affinity_restores_original_saved_mask(self):
        from types import SimpleNamespace
        from simulation import identities

        saved_mask = {0, 1, 2}
        calls: list[set[int]] = []

        def fake_setaffinity(_pid, mask):
            calls.append(set(mask))

        with (
            patch.object(identities.os, "sched_getaffinity", return_value=saved_mask),
            patch.object(identities.os, "sched_setaffinity", side_effect=fake_setaffinity),
            patch.object(identities.subprocess, "run", return_value=SimpleNamespace(returncode=0)),
        ):
            self.assertTrue(identities._probe_default_affinity("/usr/bin/taskset", {3}, {0, 1}))
        self.assertEqual(calls, [{0, 1}, saved_mask])

    def test_cli_port_and_no_cpu_isolation_overrides(self):
        loaded = {"console": {"port": 54875}, "skill": {}}
        with (
            patch.object(launch, "load_profile", return_value=loaded),
            patch.object(launch, "launch") as run_launch,
        ):
            launch.main(["--port", "54899", "--no-cpu-isolation"])
        self.assertEqual(run_launch.call_args.args[0]["console"]["port"], 54899)
        self.assertIsNone(run_launch.call_args.args[0]["cpu_affinity"])
        with self.assertRaisesRegex(ValueError, "between 1 and 65535"):
            launch.main(["--port", "0"])
        with self.assertRaisesRegex(ValueError, "cannot be combined"):
            launch.main(["--list-poses", "--port", "54899"])
        with self.assertRaisesRegex(ValueError, "cannot be combined"):
            launch.main(["--list-poses", "--single-joint-only"])
        with self.assertRaisesRegex(ValueError, "cannot be combined"):
            launch.main(["--models-dir", "/tmp/models", "--single-joint-only"])
        with self.assertRaisesRegex(ValueError, "cannot be combined"):
            launch.main(["--list-poses", "--sealed"])
        with self.assertRaises(SystemExit):
            launch.main(["--prepare-motion-request"])

    def test_full_skill_profile_never_silently_downgrades_to_single_joint(self):
        broken_skill_profile = {
            "executables": {"control": "bin/control", "console": "bin/console"},
            "payload": {"directory": "payload"},
            "runtime_directory": "runtime",
            "state_directory": "state",
            "operator_joint": {"mode": "single_joint"},
            "skill": {"library": {"manifest": "skills/library.pb", "entries": []}},
        }
        # Missing executables.skill must fail hard instead of silently stripping skill.
        with self.assertRaises(KeyError):
            launch.resolve_profile_paths(dict(broken_skill_profile), Path("/opt/onboard"))

        # Explicit opt-in single_joint_only removes skill intentionally.
        explicit = launch.resolve_profile_paths(
            dict(broken_skill_profile), Path("/opt/onboard"), single_joint_only=True
        )
        self.assertNotIn("skill", explicit)
        self.assertIn("operator_joint", explicit)

        # --single-joint-only on a profile without operator_joint fails closed.
        no_joint = {k: v for k, v in broken_skill_profile.items() if k != "operator_joint"}
        with self.assertRaisesRegex(ValueError, "--single-joint-only requires"):
            launch.resolve_profile_paths(no_joint, Path("/opt/onboard"), single_joint_only=True)

        # Default full-skill launch MUST fail closed if skill is absent or None,
        # even when operator_joint is present (no silent downgrade to single-joint-only).
        for missing_skill in (
            {k: v for k, v in broken_skill_profile.items() if k != "skill"},
            dict(broken_skill_profile) | {"skill": None},
        ):
            with self.assertRaisesRegex(ValueError, "--single-joint-only"):
                launch.resolve_profile_paths(dict(missing_skill), Path("/opt/onboard"))
            resolved_explicit = launch.resolve_profile_paths(
                dict(missing_skill), Path("/opt/onboard"), single_joint_only=True
            )
            self.assertNotIn("skill", resolved_explicit)
            self.assertIn("operator_joint", resolved_explicit)

    def test_models_dir_and_sealed_hardening(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            (source / "scene").mkdir(parents=True)
            (source / "models").mkdir(parents=True)
            (source / "scene/scene.json").write_bytes(b"scene")
            models_dir = root / "models"
            models_dir.mkdir()
            (models_dir / "walk.onnx").write_bytes(b"onnx")
            (models_dir / "walk.manifest.json").write_bytes(b"{}")

            # 1. Path traversal or scene injection in override targets fails closed.
            for bad_target in ("payload/../../evil.onnx", "payload/scene/injected.onnx", "payload/scene/scene.json"):
                profile = {
                    "scene": "payload/scene/scene.json",
                    "payload": {"directory": str(source)},
                    "control": {"control": {"modes": [{
                        "name": "walk",
                        "tracking": {"policy": {"model": bad_target, "manifest": "payload/models/m.json"}},
                    }]}},
                }
                with self.assertRaises(ValueError):
                    launch.stage_payload(profile, root / "run-bad", stage_scene=lambda *_: None, models_dir=models_dir)

            # 2. Dangling symlink in --models-dir fails closed instead of silently skipping.
            dangling_dir = root / "dangling"
            dangling_dir.mkdir()
            (dangling_dir / "walk.onnx").symlink_to(root / "does-not-exist.onnx")
            good_profile = {
                "scene": "payload/scene/scene.json",
                "payload": {"directory": str(source)},
                "control": {"control": {"modes": [{
                    "name": "walk",
                    "tracking": {"policy": {"model": "payload/models/walk.onnx", "manifest": "payload/models/walk.json"}},
                }]}},
            }
            with self.assertRaises(ValueError):
                launch.stage_payload(good_profile, root / "run-dangle", stage_scene=lambda *_: None, models_dir=dangling_dir)

            # 3. Conflicting shared transition reference overrides fail closed.
            shared_dir = root / "shared"
            shared_dir.mkdir()
            for mode in ("b2q", "q2b"):
                (shared_dir / f"{mode}.onnx").write_bytes(b"onnx")
                (shared_dir / f"{mode}.manifest.json").write_bytes(b"{}")
                (shared_dir / f"{mode}.reference.json").write_bytes(mode.encode())
            shared_profile = {
                "scene": "payload/scene/scene.json",
                "payload": {"directory": str(source)},
                "control": {"control": {"modes": [
                    {
                        "name": "b2q",
                        "tracking": {"policy": {
                            "model": "payload/models/b2q.onnx",
                            "manifest": "payload/models/b2q.json",
                            "transition": {"reference": "payload/models/reference.json"},
                        }},
                    },
                    {
                        "name": "q2b",
                        "tracking": {"policy": {
                            "model": "payload/models/q2b.onnx",
                            "manifest": "payload/models/q2b.json",
                            "transition": {"reference": "payload/models/reference.json"},
                        }},
                    },
                ]}},
            }
            with self.assertRaisesRegex(ValueError, "Conflicting --models-dir overrides"):
                launch.stage_payload(shared_profile, root / "run-shared", stage_scene=lambda *_: None, models_dir=shared_dir)

            # 4. sealed=True without checksums fails closed at launch() and prepare_device_projection().
            with self.assertRaisesRegex(ValueError, "verified SHA256SUMS"):
                launch.launch({"schema_version": 1}, sealed=True)

            # 5. --sealed on explicit start-profile path reads SHA256SUMS from release root strictly.
            rel = root / "release"
            sp = rel / "payload/start-profiles/bipedal-home/profile.json"
            sp.parent.mkdir(parents=True)
            sp.write_text('{"console":{"port":54875},"skill":{}}', encoding="utf-8")
            (rel / "SHA256SUMS").write_text("not-a-valid-sha256-line\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                launch.main(["--sealed", "--profile", str(sp)])
            digest = hashlib.sha256(sp.read_bytes()).hexdigest()
            (rel / "SHA256SUMS").write_text(
                f"{digest}  payload/start-profiles/bipedal-home/profile.json\n", encoding="utf-8"
            )
            with (
                patch.object(launch, "load_profile", return_value={"console": {"port": 54875}, "skill": {}}),
                patch.object(launch, "launch") as run_launch,
            ):
                launch.main(["--sealed", "--profile", str(sp)])
            self.assertTrue(run_launch.call_args.kwargs["sealed"])
            self.assertEqual(
                run_launch.call_args.kwargs["checksums"],
                {"payload/start-profiles/bipedal-home/profile.json": digest},
            )

            # 6. --models-dir supports self-contained zero-command transitions with entry_poses.json.
            sc_dir = root / "sc-models"
            (sc_dir / "recovery").mkdir(parents=True)
            (sc_dir / "recovery/model.onnx").write_bytes(b"sc-onnx")
            (sc_dir / "recovery/manifest.json").write_bytes(b'{"contract":"onboard-transition-78x23-v1"}')
            (sc_dir / "recovery/entry_poses.json").write_bytes(b'{"schema_version":1,"poses":[]}')
            sc_profile = {
                "scene": "payload/scene/scene.json",
                "payload": {"directory": str(source)},
                "control": {"control": {"modes": [{
                    "name": "recovery",
                    "tracking": {"policy": {
                        "model": "payload/models/recovery/model.onnx",
                        "manifest": "payload/models/recovery/manifest.json",
                        "entry": {"poses_file": "payload/models/recovery/entry_poses.json"},
                        "transition": {"tracking_angular_speed_rad_per_s": 8.0},
                    }},
                }]}},
            }
            sc_run = root / "run-sc"
            _, sc_digests = launch.stage_payload(
                sc_profile, sc_run, stage_scene=lambda *_: None, models_dir=sc_dir
            )
            self.assertEqual((sc_run / "payload/models/recovery/model.onnx").read_bytes(), b"sc-onnx")
            self.assertEqual(
                (sc_run / "payload/models/recovery/entry_poses.json").read_bytes(),
                b'{"schema_version":1,"poses":[]}',
            )
            self.assertIn("models/recovery/entry_poses.json", sc_digests)

    def test_simulation_projection_unifies_standby_pose_readers_and_console_config(self):
        payload_digests = {"scene/scene.json": "a" * 64, "pose.json": "b" * 64}
        profile = _minimal_sim_profile() | {
            "console": {"io_timeout_ms": 3000, "workers": 4, "control_idle_ms": 5000},
            "executables": {"console": "/opt/bin/onboard-console"},
        }
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            manifest_calls = []

            def fake_manifest(*args, **kwargs):
                manifest_calls.append((args, kwargs))
                return {"schema_version": 1, **({"gimbal_joints": list(kwargs["gimbal_joints"])} if kwargs.get("gimbal_joints") else {})}

            scene = types.SimpleNamespace(
                simulation={"gimbal_joints": ["head_pitch_joint", "head_yaw_joint", "head_roll_joint"]},
                preview_manifest=fake_manifest,
            )
            control, _, _ = launch.project(
                profile,
                run,
                run,
                2001,
                payload_digests=payload_digests,
                robot_preview=(scene, 2003),
                extra_pose_readers=[2004, 2003],
                enable_skill=False,
            )
            self.assertEqual(control["hardware"]["robot_pose"]["extra_reader_uids"], [2004])
            op_scope = launch.project_operator_joint(profile["operator_joint"], control, 2003)
            body_obs = launch.project_observations(control, 2003, profile["operator_joint"]["observation"])
            self.assertEqual(body_obs["local_max_age_ms"], 2500)
            obs_permit = control["sockets"]["observations"][-1]
            self.assertIn("standby_feedback", obs_permit)
            self.assertNotIn("body_feedback", obs_permit)

            prepared = launch.PreparedLaunch(
                control=control,
                control_scopes=[op_scope],
                actions=[],
                control_path=run / "control.json",
                skill_path=None,
                skill=None,
                host=None,
                skill_report={},
                observations={"body": body_obs},
            )
            console_cfg = launch._build_console_config(
                profile,
                prepared,
                "127.0.0.1:8080",
                run / "robot-preview.json",
                run / "control/snapshots.sock",
                {},
                None,
            )
            self.assertEqual(console_cfg["version"], 1)
            self.assertEqual(console_cfg["target_kind"], "simulation")
            self.assertEqual(console_cfg["control"]["idle_timeout_ms"], 5000)
            self.assertEqual(console_cfg["control"]["scopes"], [op_scope])
            self.assertEqual(console_cfg["observations"]["body"], body_obs)
            for removed in (
                "motion_idle_policy",
                "simulation_reset",
                "backend_label",
                "camera_label",
                "local_camera_preview",
                "disable_robot_target",
            ):
                self.assertNotIn(removed, console_cfg)

    def test_milestone2_gimbal_projection_and_decoupled_observations(self):
        import math

        head_bytes = json.dumps({
            "schema_version": 1,
            "pitch": {"home_rad": 0.0, "range_rad": [-0.5, 0.5]},
            "yaw": {"home_rad": 0.1, "range_rad": [-0.6, 0.6]},
            "roll": {"home_rad": -0.05, "range_rad": [-0.3, 0.35]},
        }).encode()
        head_sha = hashlib.sha256(head_bytes).hexdigest()
        payload_digests = {
            "scene/scene.json": "a" * 64,
            "pose.json": "b" * 64,
            "head/head.json": head_sha,
        }
        profile = _minimal_sim_profile("payload/head/head.json")
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / "run"
            state = Path(tmp) / "state"
            (run / "payload/head").mkdir(parents=True)
            (run / "payload/head/head.json").write_bytes(head_bytes)
            manifest_kwargs = {}

            def capture_manifest(prefix, binding, joints, *, gimbal_joints=()):
                manifest_kwargs["joints"] = list(joints)
                manifest_kwargs["gimbal_joints"] = list(gimbal_joints)
                return {"joints": {j: {} for j in joints}, "gimbal_joints": list(gimbal_joints)}

            scene = types.SimpleNamespace(
                simulation={"gimbal_joints": ["head_pitch_joint", "head_yaw_joint", "head_roll_joint"]},
                preview_manifest=capture_manifest,
            )
            control, _, _ = launch.project(
                profile,
                run,
                state,
                2001,
                payload_digests=payload_digests,
                robot_preview=(scene, 2003),
                enable_skill=False,
            )
            # Preview manifest receives both full joints and explicit gimbal_joints.
            self.assertEqual(
                manifest_kwargs["joints"],
                ["body_joint", "head_pitch_joint", "head_yaw_joint", "head_roll_joint"],
            )
            self.assertEqual(
                manifest_kwargs["gimbal_joints"],
                ["head_pitch_joint", "head_yaw_joint", "head_roll_joint"],
            )
            # Body observations project independently without requiring operator_joint.
            body_obs = launch.project_observations(control, 2003)
            self.assertTrue(body_obs["socket"].endswith("console-observation.sock"))
            self.assertEqual(body_obs["local_max_age_ms"], 2500)
            self.assertEqual(control["control"]["observation_readers"], 1)

            # Gimbal projects as an independent 3-axis control-v2 device sharing MuJoCo.
            gimbal, gimbal_path, gimbal_scope, gimbal_obs = launch.project_gimbal(
                control, run, state, 2003
            )
            self.assertEqual(control["hardware"]["joints"], [{"id": 1, "name": "body_joint"}])
            self.assertEqual(control["hardware"]["gimbal_config"], str(gimbal_path))
            self.assertTrue(gimbal_path.is_file())
            self.assertEqual(gimbal["control"]["device"], {"resource": "simulation-head"})
            self.assertEqual(gimbal["hardware"]["receipt_capacity"], 65536)
            self.assertAlmostEqual(gimbal["hardware"]["pitch_deg"][0], math.degrees(-0.5))
            self.assertAlmostEqual(gimbal["hardware"]["yaw_deg"][1], math.degrees(0.6))
            self.assertAlmostEqual(gimbal["hardware"]["roll_deg"][1], math.degrees(0.35))
            self.assertAlmostEqual(gimbal["hardware"]["home_deg"][1], math.degrees(0.1))
            self.assertEqual(gimbal_scope["name"], "gimbal")
            self.assertEqual(gimbal_scope["mode"], "discrete")
            self.assertEqual(gimbal_scope["binding"], gimbal_obs["binding"])
            self.assertTrue(gimbal_obs["socket"].endswith("observations.sock"))

    def test_check_configuration_passes_stdin_input_without_devnull_conflict(self):
        from simulation import qualification

        with tempfile.TemporaryDirectory() as tmp:
            payload = b'{"sealed_motion": true}'
            output = qualification.check_configuration(
                [sys.executable, "-c", "import sys; sys.stdout.write(sys.stdin.read())"],
                Path(tmp),
                5.0,
                "Real subprocess input",
                input=payload,
            )
            self.assertEqual(output, payload)
            # Without input, check_configuration still defaults stdin to DEVNULL (reads EOF immediately).
            eof_output = qualification.check_configuration(
                [sys.executable, "-c", "import sys; sys.stdout.write(str(len(sys.stdin.read())))"],
                Path(tmp),
                5.0,
                "Real subprocess devnull",
            )
            self.assertEqual(eof_output, b"0")

    def test_launch_plan_is_deeply_immutable(self):
        from simulation.launch import LaunchPlan, VoicePlan

        voice = VoicePlan(
            relay=Path("/bin/relay"),
            relay_path=Path("/tmp/relay.json"),
            relay_socket=Path("/tmp/relay.sock"),
            credentials=Path("/tmp/creds"),
            realtime_config={"relay_socket": "/tmp/relay.sock", "nested": {"k": [1, 2]}},
        )
        plan = LaunchPlan(
            profile={"console": {"port": 54875}},
            prepared=None,  # type: ignore[arg-type]
            ids=None,  # type: ignore[arg-type]
            run=Path("/tmp/run"),
            state=Path("/tmp/state"),
            socket_root=Path("/tmp/sock"),
            env={"FOO": "bar"},
            group=None,
            control_argv=["/bin/ctrl", "serve"],
            console_config={"version": 1, "control": {"scopes": [{"name": "joint"}]}},
            console_origin="http://127.0.0.1:54875",
            voice_plan=voice,
            camera_plan=("/bin/cam", Path("/tmp/cam.json"), Path("/tmp/cam.sock"), {"stream": "head"}),
            browser=["/usr/bin/chrome", "--app"],
            independent_operator=False,
        )
        with self.assertRaises(TypeError):
            plan.env["FOO"] = "mutated"  # type: ignore[index]
        with self.assertRaises(TypeError):
            plan.console_config["control"]["scopes"][0]["name"] = "gimbal"  # type: ignore[index]
        with self.assertRaises(AttributeError):
            plan.control_argv.append("extra")  # type: ignore[attr-defined]
        with self.assertRaises(TypeError):
            plan.voice_plan.realtime_config["nested"]["k"] = []  # type: ignore[index]


if __name__ == "__main__":
    unittest.main()
