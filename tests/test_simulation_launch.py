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
                                   (unsigned, unsigned.parent), (external, external.parent)):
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
                bundled.write_bytes(data + b"\n")
                with self.assertRaisesRegex(ValueError, "Bundled Simulation Profile SHA-256 differs"):
                    launch.load_profile(bundled)
            with patch.object(launch, "CHECKOUT", root):
                resolved = launch.load_profile(bundled)
                self.assertEqual(resolved["executables"]["control"], str(bundled.parent / "bin/control"))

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
    def test_forwards_configured_observation_sources_in_order(self):
        groups = [
            ["--camera-preview", "/run/sensors/view", "view", "head", "1048576"],
            ["--tactile-preview", "left", "/run/sensors/left", "left", "65536"],
            ["--tactile-preview", "right", "/run/sensors/right", "right", "65536"],
            ["--tactile-state", "pressure", "/run/sensors/load", "load", "4", "32"],
            ["--tactile-state", "touch", "/run/sensors/touch", "touch", "8", "90"],
            ["--tactile-electrode", "touch", "3", "Palm"],
        ]
        self.assertEqual(launch.console_media_arguments(groups), [arg for group in groups for arg in group])
        self.assertEqual(launch.console_media_arguments([]), [])

    def test_media_cannot_append_control_or_redirect_the_model(self):
        for group in (["--control-scope", "joint", "/tmp/control", "binding", "mode"],
                      ["--robot-preview", "/tmp/other-model"],
                      ["--camera-preview", "/run/sensors/view", "view", "head", "1024",
                       "--robot-preview", "/tmp/other-model"]):
            with self.subTest(group=group), self.assertRaises(ValueError):
                launch.console_media_arguments([group])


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

        profile["payload"] = {"sha256": {"walk.json": "a" * 64, "transition.json": "b" * 64}}
        for action in profile["motion_actions"]:
            action["initial_pose"] = f"payload/{action['control_mode']}.json"
        actions, _, _, poses = launch.project_motion_actions(profile, skill, modes, "installation")
        for action in actions:
            name = action["control_mode"]
            self.assertEqual(poses[name], {"path": f"payload/{name}.json", "sha256": action["reset_pose_sha256"]})
            self.assertEqual(action["reset_pose_sha256"], profile["payload"]["sha256"][f"{name}.json"])
        for invalid in ("payload/../walk.json", "/walk.json", "payload/other.json"):
            with self.subTest(path=invalid), self.assertRaises(ValueError):
                profile["motion_actions"][0]["initial_pose"] = invalid
                launch.project_motion_actions(profile, skill, modes, "installation")
        del profile["motion_actions"][0]["initial_pose"]
        actions, _, _, poses = launch.project_motion_actions(profile, skill, modes, "installation")
        self.assertNotIn("reset_pose_sha256", actions[0])
        self.assertEqual(set(poses), {"transition"})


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
        profile = {
            "head_axes": f"payload/{head}",
            "scene": "payload/scene/scene.json",
            "initial_pose": "payload/pose.json",
            "payload": {"sha256": {"scene/scene.json": "a", "pose.json": "b", head: "c"}},
            "console": {"io_timeout_ms": 100},
            "motion": {
                "machine": "machine", "reference_frame": "world", "reference_point": "body",
                "calibration_version": "1", "max_age_ms": 50,
            },
            "operator_joint": {
                "mode": "single_joint", "source": {"identity": "console", "generation": 1},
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
        }
        run = Path("/run/simulation")
        control, skill, actions = launch.project(profile, run, run, 2001, enable_skill=False)
        argv = launch.project_operator_joint(profile["operator_joint"], control, 2003)
        binding = control["control"]
        self.assertIsNone(skill)
        self.assertEqual(actions, [])
        self.assertEqual(binding["sources"], [
            {"identity": "console", "generation": 1, "uid": 2003, "role": "independent",
             "modes": ["single_joint"]},
        ])
        self.assertNotIn("--head-axes", argv)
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
        with_operator, skill, _ = launch.project(profile, run, run, 2001)
        profile.pop("operator_joint")
        without_operator, skill_only, _ = launch.project(profile, run, run, 2001)
        self.assertEqual(without_operator["control"]["modes"], with_operator["control"]["modes"])
        self.assertEqual(without_operator["control"]["modes"][0]["scope"],
                         {"joints": {"resources": ["body_joint"]}})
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
            manifest_bytes = b"{}"
            model_sha = hashlib.sha256(model_bytes).hexdigest()
            manifest_sha = hashlib.sha256(manifest_bytes).hexdigest()
            profile = {
                "schema_version": 1, "skill": skill,
                "payload": {"sha256": {
                    "models/walk.onnx": model_sha,
                    "models/walk.json": manifest_sha,
                }},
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
                "sockets": {"skill": "/tmp/control.sock"},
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
                    self.assertEqual(argv[2], skill["socket_path"])
                    self.assertEqual("--control-idle-ms" in argv, manual_walk)
                    self.assertNotIn("--control-scope", argv)
                    if manual_walk:
                        self.assertEqual(argv[argv.index("--control-idle-ms") + 1], "1000")
                    self.assertEqual((runtime.run / "browser").exists(), desktop)
                    motion_path = Path(argv[argv.index("--motion-actions") + 1])
                    self.assertEqual(json.loads(motion_path.read_bytes()), visible_actions)
                if name == "browser":
                    self.assertEqual(argv, ["/bin/true", origin])
                return types.SimpleNamespace(stdout=io.BytesIO(console_report))

            def qualify(profile, control, installed, actions, run, timeout, env):
                if bounded_motion:
                    installed["bounded_simulation"] = True
                return root / "control.json", bounded_motion

            def cold_check(run, timeout, command, path, component):
                configured = json.loads(path.read_bytes())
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
                                     "materials": [
                                         {"role": "control_model", "sha256": model_sha,
                                          "media_type": "application/octet-stream", "size_bytes": len(model_bytes)},
                                         {"role": "control_manifest", "sha256": manifest_sha,
                                          "media_type": "application/json", "size_bytes": len(manifest_bytes)},
                                     ],
                                 }}],
                    "task_methods": [{"method_id": "walk", "version": "1", "steps": [step],
                                      "operations": ops, "execution_allowed": True}],
                }}

            def stage_test_payload(_profile, run_dir):
                models_dir = run_dir / "payload/models"
                models_dir.mkdir(parents=True, exist_ok=True)
                (models_dir / "walk.onnx").write_bytes(model_bytes)
                (models_dir / "walk.json").write_bytes(manifest_bytes)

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
                patch.object(launch, "qualify_managed_configuration", side_effect=cold_check) as check_skill,
                patch.object(launch, "snapshot_environment", return_value={}),
                patch.object(launch, "check_configuration", return_value=b"{}") as check_console,
                patch.object(launch, "service_ready"),
                patch.object(launch.signal, "signal"),
                patch.object(launch.Runtime, "start", start),
                patch.object(launch.Runtime, "wait"),
                patch.object(launch.Runtime, "stop", side_effect=send_stopping) as stop,
                patch.object(launch.Runtime, "check", launch.Runtime.signal_stop),
                result,
            ):
                launch.launch(profile)
            stop.assert_called_once()
            self.assertEqual(check_skill.call_count, 1)
            self.assertEqual(check_console.call_count, int(manual_walk))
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
        digest = hashlib.sha256(self.scene.read_bytes()).hexdigest()
        self.profile = {
            "scene": "payload/scene/scene.json",
            "payload": {"directory": str(self.source), "sha256": {"scene/scene.json": digest}},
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
        launch.stage_payload(self.profile, run)
        self.assertEqual((run / "payload/scene/scene.json").read_bytes(), b"scene")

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
        with self.assertRaisesRegex(ValueError, "outside its source"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run")

    def test_rejects_payload_member_symlink(self):
        member = self.source / "model.bin"
        member.write_bytes(b"model")
        self.profile["payload"]["sha256"]["model.bin"] = hashlib.sha256(b"model").hexdigest()
        member.unlink()
        member.symlink_to(self.scene)
        with self.assertRaisesRegex(ValueError, "opened safely"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run")

    def test_rejects_missing_payload_member(self):
        self.profile["payload"]["sha256"]["model.bin"] = "0" * 64
        with self.assertRaisesRegex(ValueError, "unavailable"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run")

    def test_rejects_payload_digest_change(self):
        member = self.source / "model.bin"
        member.write_bytes(b"model")
        self.profile["payload"]["sha256"]["model.bin"] = hashlib.sha256(b"expected").hexdigest()
        with self.assertRaisesRegex(ValueError, "digest mismatch"):
            launch.stage_payload(self.profile, Path(self.workspace.name) / "run")


class DesktopExperienceTests(unittest.TestCase):
    def test_bundled_overlay_profile_merges_base_and_verifies_both_checksums(self):
        base = {
            "executables": {"control": "bin/control", "console": "bin/console", "skill": "bin/skill"},
            "payload": {"directory": "payload", "sha256": {"scene/scene.json": "a" * 64, "base.json": "b" * 64}},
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
            "payload": {"sha256": {"quadrupedal.json": "c" * 64}},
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
                resolved = launch.load_profile(overlay_path)
                self.assertEqual(resolved["initial_pose"], "payload/quadrupedal.json")
                self.assertEqual(resolved["payload"]["sha256"]["scene/scene.json"], "a" * 64)
                self.assertEqual(resolved["payload"]["sha256"]["quadrupedal.json"], "c" * 64)
                self.assertEqual(resolved["control"]["hardware"]["scenario"]["mode_actuation"]["walk"],
                                 {"kp_gain": 1.0, "entry_targets_rad": {"hip": 0.1}})
                self.assertEqual(resolved["skill"]["library"]["manifest"],
                                 str(root / "payload/start-profiles/quadrupedal-home/library.pb"))
                self.assertNotIn("extends", resolved)

                # Tampering with the base profile fails SHA-256 verification.
                base_path.write_bytes(base_bytes + b"\n")
                with self.assertRaisesRegex(ValueError, "SHA-256 differs"):
                    launch.load_profile(overlay_path)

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
            "payload": {"sha256": {"scene/scene.json": "a" * 64, "pose.json": "b" * 64}},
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
            profile, run, run, uid, skill_uid=uid, socket_root=sock,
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
        argv = launch.project_operator_joint(profile["operator_joint"], control, uid, allow_shared_role_uid=True)
        self.assertEqual(argv[2], str(sock / "control" / "control.sock"))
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
            "payload": {"sha256": {"evidence/walk.json": "e" * 64}},
        }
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
            _, bounded = qualification.qualify_motion_evidence(profile, {}, skill, actions, Path("/tmp/run"), 5.0, {})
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
            launch.main(["--prepare-motion-request", "--no-cpu-isolation"])
        with self.assertRaisesRegex(ValueError, "cannot be combined"):
            launch.main(["--list-poses", "--single-joint-only"])

    def test_full_skill_profile_never_silently_downgrades_to_single_joint(self):
        broken_skill_profile = {
            "executables": {"control": "bin/control", "console": "bin/console"},
            "payload": {"directory": "payload", "sha256": {}},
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


if __name__ == "__main__":
    unittest.main()
