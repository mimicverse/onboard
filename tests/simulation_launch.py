# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Regression tests for the current simulation payload boundary."""

from contextlib import nullcontext, redirect_stdout
import hashlib
import importlib.util
import io
import json
from pathlib import Path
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
            other = root / "payload/start-profiles/standing-measured/profile.json"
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
        action = {"contract_id": "walk", "method_version": "1"}
        description = {
            "role": "chassis",
            "applicable_scenario": "Move the body forward",
            "predispatch_information": "Requires the configured walk entry pose",
            "exit_condition": "Withdraw the original run and confirm release",
        }
        contract = {"id": "walk", "version": "1", **description}
        report = {"library_sha256": "installed", "task_methods": [
            {"contract_id": "walk", "version": "1", "steps": [
                {"entry_id": "walk", "contract": contract},
            ]},
        ]}
        skill = {"library": {"sha256": "installed"}}
        launch.apply_assistant_descriptions([action], skill, report)
        self.assertEqual(action["assistant"], description)
        with self.assertRaisesRegex(ValueError, "differs from the installed Skill Library"):
            launch.apply_assistant_descriptions([action], skill, report | {"library_sha256": "other"})
        contract["version"] = "2"
        with self.assertRaisesRegex(ValueError, "Missing verified Assistant description"):
            launch.apply_assistant_descriptions([action], skill, report)

    def test_uses_the_installed_method_to_choose_manual_actions(self):
        ids = ("walk", "transition")
        velocity = {"forward_mm_per_s": 100, "lateral_mm_per_s": 0, "yaw_mrad_per_s": 0}
        profile = {
            "motion_actions": [{"contract_id": name, "version": "1", "goal": name} for name in ids],
            "control": {"hardware": {"joints": [{"name": "joint"}]}},
        }
        skill = {"task_methods": [
            {"contract_id": name, "version": "1", "steps": [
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
            actions, _, bindings = launch.project_motion_actions(profile, skill, modes, "installation")
            expected_walk = {"kind": "manual_walk", "target": velocity} if manual else {"kind": "walk", "targets": [velocity]}
            self.assertEqual(actions[0]["command"], expected_walk)
            self.assertEqual(actions[1]["command"], {"kind": "manual_transition" if manual else "transition"})
            self.assertEqual([bindings[name]["kind"] for name in ids], list(ids))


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
                launch.resolve_profile_paths({"skill": {key: True}}, Path("/tmp"))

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
                    "contract_id": "walk", "version": "1",
                    "steps": [{"entry_id": "walk"}],
                }],
            }
            profile = {
                "schema_version": 1, "skill": skill,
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
            }
            actions = [{"contract_id": "walk", "method_version": "1", "object": "robot",
                        "command": {"kind": "manual_walk" if manual_walk else "walk"}}]
            names = []

            def start(runtime, name, argv, **options):
                names.append(name)
                if name == "skill":
                    installed = json.loads(Path(argv[-1]).read_bytes())
                    self.assertEqual(installed["limits"]["task_window_ms"], 120_000)
                    self.assertNotIn("bounded_motion_window", installed)
                    if bounded_motion:
                        self.assertIs(installed["bounded_simulation"], True)
                    else:
                        self.assertNotIn("bounded_simulation", installed)
                if name == "console":
                    self.assertTrue(options["pipe"])
                    self.assertEqual("--control-idle-ms" in argv, manual_walk)
                    self.assertNotIn("--control-scope", argv)
                    if manual_walk:
                        self.assertEqual(argv[argv.index("--control-idle-ms") + 1], "1000")
                    self.assertEqual((runtime.run / "browser").exists(), desktop)
                    motion_path = Path(argv[argv.index("--motion-actions") + 1])
                    self.assertEqual(json.loads(motion_path.read_bytes()), actions)
                if name == "browser":
                    self.assertEqual(argv, ["/bin/true", origin])
                return types.SimpleNamespace(stdout=io.BytesIO(console_report))

            def qualify(profile, control, installed, actions, run, timeout, env):
                if bounded_motion:
                    installed["bounded_simulation"] = True
                return root / "control.json", bounded_motion

            def cold_check(run, timeout, command, path, component):
                configured = json.loads(path.read_bytes())
                self.assertIs(configured["bounded_simulation"], True)
                self.assertEqual(configured["limits"]["task_window_ms"], 120_000)
                return {"motion_qualification": {"task_methods": [
                    {"contract_id": "walk", "version": "1", "manual_authorization_ms": 2_200},
                ]}}

            if not launches:
                result = self.assertRaisesRegex(RuntimeError, "configured loopback origin")
            else:
                result = nullcontext()
            with (
                redirect_stdout(output),
                patch.object(launch, "stage_installed_control_runtime"),
                patch.object(launch, "stage_payload"),
                patch.object(launch, "project", return_value=(control, skill, actions)),
                patch.object(launch, "qualify_motion_evidence", side_effect=qualify),
                patch.object(launch, "qualify_managed_configuration", side_effect=cold_check) as check_skill,
                patch.object(launch, "snapshot_environment", return_value={}),
                patch.object(launch, "check_configuration", return_value=b"{}") as check_console,
                patch.object(launch, "service_ready"),
                patch.object(launch.signal, "signal"),
                patch.object(launch.Runtime, "start", start),
                patch.object(launch.Runtime, "wait"),
                patch.object(launch.Runtime, "stop") as stop,
                patch.object(launch.Runtime, "check", launch.Runtime.signal_stop),
                result,
            ):
                launch.launch(profile)
            stop.assert_called_once()
            self.assertEqual(check_skill.call_count, int(bounded_motion))
            self.assertEqual(check_console.call_count, int(manual_walk))
            self.assertEqual(names.count("browser"), int(desktop and launches))
            lines = output.getvalue().splitlines()
            self.assertEqual("Onboard simulation ready" in lines, launches)
            self.assertEqual(f"Console origin: {origin}" in lines, launches)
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


if __name__ == "__main__":
    unittest.main()
