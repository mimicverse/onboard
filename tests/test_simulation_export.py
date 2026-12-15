# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Regression tests for the desktop simulation export Profile."""

from functools import partial
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from build.release_assets import read_description_projection
from simulation.camera_identity import stage_camera_executable
from simulation.camera_supply import CAMERA_BUILD_RECORD, CAMERA_EXECUTABLE, CAMERA_TARGET, camera_build_inputs
from simulation.control_supply import (
    BYTECODE_HEADER, CONTROL_EXECUTABLE, CONTROL_REPOSITORY, CONTROL_TARGET, PYTHON_MAGIC, RUNTIME_FILES,
    stage_installed_control_runtime,
)
from simulation.export_release import (
    BINARIES, stage_binaries, stage_scene_files, validate_desktop_browser, validate_onnx_runtime_payload,
    tree_inventory, validate_start_profile_payloads,
)
from simulation.profiles import packaged_realtime_relay, require_deployment_voice, stage_payload
from simulation.python_runtime import verify_sourceless_tree


class SupplierRuntimeTests(unittest.TestCase):
    def test_bundled_start_profile_requires_staged_policy_files_and_rejects_payload_sha256(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            profile = root / "payload/start-profiles/quadrupedal-home/profile.json"
            profile.parent.mkdir(parents=True)
            model = root / "payload/policy.onnx"
            model.write_bytes(b"current model")
            manifest = root / "payload/manifest.json"
            manifest.write_bytes(b"{}")
            scene = root / "payload/scene/scene.json"
            scene.parent.mkdir()
            scene.write_bytes(b"locked scene")
            doc = {
                "scene": "payload/scene/scene.json",
                "payload": {"directory": "payload"},
                "control": {"control": {"modes": [
                    {"name": "walk", "tracking": {"policy": {
                        "model": "payload/policy.onnx",
                        "manifest": "payload/manifest.json",
                    }}},
                ]}},
            }
            profile.write_text(json.dumps(doc))
            validate_start_profile_payloads(root, tree_inventory(root))
            model.unlink()
            with self.assertRaisesRegex(ValueError, "quadrupedal-home payload is missing: payload/policy.onnx"):
                validate_start_profile_payloads(root, tree_inventory(root))
            model.write_bytes(b"current model")
            profile.write_text(json.dumps(doc | {"payload": {"directory": "payload", "sha256": {}}}))
            with self.assertRaisesRegex(ValueError, "must not duplicate payload.sha256"):
                validate_start_profile_payloads(root, tree_inventory(root))

    def test_bundled_start_profile_overlay_extends_root_profile_for_validation(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            scene = root / "payload/scene/scene.json"
            scene.parent.mkdir(parents=True)
            scene.write_bytes(b"locked scene")
            pose = root / "payload/quadrupedal-home.json"
            pose.write_bytes(b"pose")
            base = {
                "scene": "payload/scene/scene.json",
                "payload": {"directory": "payload"},
            }
            (root / "profile.json").write_text(json.dumps(base))
            overlay = root / "payload/start-profiles/quadrupedal-home/profile.json"
            overlay.parent.mkdir(parents=True)
            overlay.write_text(json.dumps({
                "extends": "profile.json",
                "initial_pose": "payload/quadrupedal-home.json",
            }))
            validate_start_profile_payloads(root, tree_inventory(root))
            pose.unlink()
            with self.assertRaisesRegex(ValueError, "quadrupedal-home payload is missing: payload/quadrupedal-home.json"):
                validate_start_profile_payloads(root, tree_inventory(root))

    def test_rejects_deployment_voice_in_a_bundled_start_profile(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = root / "payload/start-profiles/alternative/profile.json"
            path.parent.mkdir(parents=True)
            for invalid in ({"realtime": None}, {"executables": {"realtime_relay": "bin/other"}}):
                path.write_text(json.dumps(invalid))
                with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "--voice-config"):
                    validate_start_profile_payloads(root, {})
                with self.assertRaisesRegex(ValueError, "--voice-config"):
                    require_deployment_voice(invalid)

    def test_bundled_start_profile_shares_startup_scene_contract(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "payload").mkdir(parents=True)
            path = root / "payload/start-profiles/other/profile.json"
            path.parent.mkdir(parents=True)
            cases = (
                ("payload/scene/scene.json", "locked scene"),
                ("payload/model.onnx", "locked scene"),
            )
            for location, message in cases:
                with self.subTest(location=location):
                    profile = {"scene": location, "payload": {"directory": str(root / "payload")}}
                    path.write_text(json.dumps({"scene": location, "payload": {"directory": "payload"}}))
                    with self.assertRaisesRegex(ValueError, message):
                        validate_start_profile_payloads(root, tree_inventory(root))
                    with self.assertRaisesRegex(ValueError, message):
                        stage_payload(profile, root / "run", stage_scene=stage_scene_files)

    def test_stages_the_approved_receipt_and_runtime_bytes(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            supplier = root / "supplier"
            (supplier / "bin").mkdir(parents=True)
            header = b"\x7fELF\x02\x01\x01" + bytes(11) + (62).to_bytes(2, "little") + bytes(44)
            roles = {}
            executables = {}
            for role in ("control", "console", "skill"):
                binary = supplier / "bin" / BINARIES[role]
                binary.write_bytes(header + role.encode())
                executables[role] = str(binary)
                roles[role] = {"repository": "mimicverse/onboard", "source_commit": "a" * 40,
                               "source_tree": "b" * 40, "sha256": sha256(binary.read_bytes()).hexdigest()}
            control = roles["control"]
            control["repository"] = CONTROL_REPOSITORY
            runtime = {}
            for name in RUNTIME_FILES:
                file = supplier / name
                file.parent.mkdir(parents=True, exist_ok=True)
                file.write_bytes((BYTECODE_HEADER if name.endswith(".pyc") else b"") + name.encode())
                runtime[name] = sha256(file.read_bytes()).hexdigest()
            build = {key: control[key] for key in ("repository", "source_commit", "source_tree")}
            build.update(target=CONTROL_TARGET, role=CONTROL_EXECUTABLE, version="0.1.0",
                         artifact_sha256=control["sha256"],
                         python={"version": "3.12.14", "bytecode_magic": PYTHON_MAGIC},
                         archives={"onboard-robot-control-sdk": {"source_commit": "c" * 40, "sha256": "d" * 64}},
                         runtime_files=runtime)
            receipt = json.dumps(build, indent=1).encode() + b"\n\n"
            (supplier / "bin/build.json").write_bytes(receipt)
            control["source_build_record_sha256"] = sha256(receipt).hexdigest()

            relay = supplier / "bin" / BINARIES["realtime_relay"]
            relay.write_bytes(header + b"relay")
            roles["realtime_relay"] = roles["console"] | {"sha256": sha256(relay.read_bytes()).hexdigest()}
            relay_override = [("realtime_relay", relay)]
            package = root / "verified"
            stage_binaries(package, {"executables": executables.copy()}, roles, executable_paths=relay_override)
            self.assertEqual((package / "bin/build.json").read_bytes(), receipt)
            for name in runtime:
                self.assertEqual((package / name).read_bytes(), (supplier / name).read_bytes())
            (supplier / "control-material.json").write_text(json.dumps(control))
            launched = root / "launch"
            executable = Path(executables["control"])
            stage_installed_control_runtime(executable, launched)
            for name in runtime:
                self.assertEqual((launched / name).read_bytes(), (package / name).read_bytes())
            self.assertFalse((package / f"bin/{CAMERA_EXECUTABLE}").exists())
            self.assertFalse((package / f"bin/{CAMERA_BUILD_RECORD}").exists())

            with self.assertRaisesRegex(ValueError, "exactly the configured Linux executables"):
                stage_binaries(root / "missing-relay", {"executables": executables.copy()},
                               {key: value for key, value in roles.items() if key != "realtime_relay"})

            standard_profile = {"executables": executables.copy()}
            standard_root = root / "standard"
            artifacts = stage_binaries(standard_root, standard_profile, roles, executable_paths=relay_override)
            self.assertNotIn("realtime_relay", standard_profile["executables"])
            (standard_root / "release.json").write_text(json.dumps({"executables": artifacts}))
            installed_relay = packaged_realtime_relay(standard_root)
            self.assertEqual(installed_relay.read_bytes(), relay.read_bytes())
            installed_relay.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "relay differs"):
                packaged_realtime_relay(standard_root)

            task_bin = supplier / "bin" / BINARIES["task"]
            task_bytes = relay.read_bytes() + b"task"
            task_bin.write_bytes(task_bytes)
            task_record = {
                "repository": "mimicverse/onboard",
                "source_commit": "2" * 40,
                "source_tree": "3" * 40,
                "sha256": sha256(task_bytes).hexdigest(),
            }
            with_task_root = root / "with-task"
            with_task_artifacts = stage_binaries(
                with_task_root,
                {"executables": executables.copy()},
                roles | {"task": task_record},
                executable_paths=[*relay_override, ("task", str(task_bin))],
            )
            self.assertIn("task", with_task_artifacts)
            self.assertEqual((with_task_root / "bin" / BINARIES["task"]).read_bytes(), task_bytes)

            portable = {"executables": {role: f"bin/{BINARIES[role]}" for role in executables}}
            rebuilt = root / "rebuilt"
            stage_binaries(rebuilt, portable, roles, executable_paths=[*executables.items(), *relay_override])
            for path in package.rglob("*"):
                if path.is_file():
                    self.assertEqual((rebuilt / path.relative_to(package)).read_bytes(), path.read_bytes())
            self.assertEqual(portable["executables"], {role: f"bin/{BINARIES[role]}" for role in executables})

            with self.assertRaisesRegex(ValueError, "unconfigured.*camera_provider"):
                stage_binaries(root / "unconfigured", portable, roles,
                               executable_paths=[("camera_provider", executable)])
            with self.assertRaisesRegex(ValueError, "Duplicate.*control"):
                stage_binaries(root / "duplicate-executable", portable, roles,
                               executable_paths=[("control", executable)] * 2)
            with self.assertRaisesRegex(ValueError, "digest differs"):
                stage_binaries(root / "wrong-executable", portable, roles,
                               executable_paths=[("control", executables["console"])])

            identity = control["source_commit"], control["source_tree"]
            camera = supplier / "bin" / CAMERA_EXECUTABLE
            camera.write_bytes(header + b"camera")
            camera_record = {
                "repository": "mimicverse/onboard", "source_commit": identity[0], "source_tree": identity[1],
                "sha256": sha256(camera.read_bytes()).hexdigest(),
            }
            camera_build = {key: camera_record[key] for key in ("repository", "source_commit", "source_tree")}
            camera_build |= camera_build_inputs() | {
                "role": CAMERA_EXECUTABLE, "target": CAMERA_TARGET,
                "artifact_sha256": camera_record["sha256"], "python": {"version": "3.12.14"},
            }
            camera_supply = supplier / "bin" / CAMERA_BUILD_RECORD
            camera_profile = {
                "executables": executables | {"camera_provider": str(camera)},
                "camera_provider": {"config": "payload/camera.json", "uid": 2003},
                "payload": {"directory": "payload"},
            }

            def stage_camera(name):
                encoded = json.dumps(camera_build, indent=1).encode() + b"\n"
                camera_supply.write_bytes(encoded)
                camera_record["source_build_record_sha256"] = sha256(encoded).hexdigest()
                return stage_binaries(root / name, camera_profile | {"executables": camera_profile["executables"].copy()},
                                      roles | {"camera_provider": camera_record}, identity=identity, executable_paths=relay_override)

            assembled = stage_camera("with-camera")
            self.assertEqual(assembled["camera_provider"]["path"], f"bin/{CAMERA_EXECUTABLE}")
            self.assertEqual((root / "with-camera/bin" / CAMERA_BUILD_RECORD).read_bytes(), camera_supply.read_bytes())
            self.assertEqual((root / "with-camera/bin" / CAMERA_EXECUTABLE).read_bytes(), camera.read_bytes())
            archive_root = root / "with-camera"
            (archive_root / "release.json").write_text(json.dumps({
                "onboard": dict(zip(("source_commit", "source_tree"), identity, strict=True)),
                "executables": assembled,
            }))
            (supplier / "camera-material.json").write_text(json.dumps(camera_record))
            for label, camera_binary in (
                ("supplier", camera), ("archive", archive_root / "bin" / CAMERA_EXECUTABLE),
            ):
                original = camera_binary.read_bytes()
                staged = root / f"launch-camera-{label}"
                stage_camera_executable(camera_binary, staged)
                camera_binary.write_bytes(original + b"modified")
                with self.assertRaisesRegex(ValueError, "camera executable differs"):
                    stage_camera_executable(camera_binary, root / f"reject-camera-{label}")
                self.assertEqual(staged.read_bytes(), original)
                camera_binary.write_bytes(original)
            camera_build["archives"]["onboard-hardware-sdk"]["sha256"] = "0" * 64
            with self.assertRaisesRegex(ValueError, "does not match the selected Onboard build identity"):
                stage_camera("wrong-camera-sdk")

            duplicate = receipt.replace(b'"archives": {', b'"archives": {},\n "archives": {', 1)
            (supplier / "bin/build.json").write_bytes(duplicate)
            duplicate_control = control | {"source_build_record_sha256": sha256(duplicate).hexdigest()}
            with self.assertRaisesRegex(ValueError, "Duplicate JSON key: archives"):
                stage_binaries(root / "ambiguous", {"executables": executables.copy()},
                               roles | {"control": duplicate_control}, executable_paths=relay_override)

            (supplier / "bin/build.json").write_bytes(receipt)
            (supplier / "simulation/mujoco/world.pyc").write_bytes(b"changed supplier file")
            with self.assertRaisesRegex(ValueError, "Simulation release digest differs"):
                stage_binaries(root / "rejected", {"executables": executables.copy()}, roles, executable_paths=relay_override)
            with self.assertRaisesRegex(ValueError, "Simulation release digest differs"):
                stage_installed_control_runtime(executable, root / "rejected-launch")


class SourcelessPayloadTests(unittest.TestCase):
    def test_checks_nested_dependencies_without_discarding_runtime_data(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            package = root / "python/example_pkg"
            package.mkdir(parents=True)
            (package / "__init__.pyc").write_bytes(BYTECODE_HEADER)
            (package / "parameters.json").write_text("{}")
            verify_sourceless_tree(root)
            for name in ("helper.py", "binding.h", "dependency.whl"):
                with self.subTest(name=name):
                    member = package / name
                    member.touch()
                    with self.assertRaisesRegex(ValueError, "contains source or an archive"):
                        verify_sourceless_tree(root)
                    member.unlink()
            (package / "__init__.pyc").write_bytes(b"invalid bytecode")
            with self.assertRaisesRegex(ValueError, "Invalid simulation bytecode header"):
                verify_sourceless_tree(root)


class OnnxRuntimeNoticeTests(unittest.TestCase):
    def test_requires_both_pinned_notices_next_to_the_runtime(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "source"
            package = root / "package"
            files = {
                "scene/scene.json": b"scene",
                "runtime/ort.so": b"runtime",
                "runtime/ort-license": b"license",
                "runtime/ort-notices": b"third-party notices",
            }
            for member, content in files.items():
                path = source / member
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(content)
            profile = {
                "control": {"control": {"device": {"policy_setup": {"runtime": "payload/runtime/ort.so"}}}},
                "payload": {"directory": str(source)},
                "scene": "payload/scene/scene.json",
            }

            _, staged_digests = stage_payload(profile, package, stage_scene=lambda *_: None)
            validate_onnx_runtime_payload(package, profile, staged_digests)
            for member in ("runtime/ort-license", "runtime/ort-notices"):
                self.assertEqual((package / "payload" / member).read_bytes(), files[member])
                with self.subTest(member=member):
                    pin = staged_digests.pop(member)
                    with self.assertRaisesRegex(ValueError, f"staged ONNX Runtime notice: {member}"):
                        validate_onnx_runtime_payload(package, profile, staged_digests)
                    staged_digests[member] = pin
                    (package / "payload" / member).write_bytes(b" \n")
                    with self.assertRaisesRegex(ValueError, f"staged ONNX Runtime notice: {member}"):
                        validate_onnx_runtime_payload(package, profile, staged_digests)
                    (package / "payload" / member).write_bytes(files[member])


class SceneProjectionTests(unittest.TestCase):
    def test_stages_approved_geometry_without_a_checkout_or_local_copies(self):
        with TemporaryDirectory() as temporary:
            root = Path(temporary)
            geometry = root / "runtime-geometry"
            source = root / "input"
            files = {
                "urdf/robot.urdf": b'<robot name="robot"><mesh filename="../meshes/visual/robot.stl"/></robot>',
                "mjcf/robot.xml": b'<mujoco model="robot"><asset><mesh file="../meshes/visual/robot.stl"/></asset></mujoco>',
                "meshes/visual/robot.stl": b"mesh",
            }
            pins = {}
            for name, data in files.items():
                path = geometry / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
                pins[name] = sha256(data).hexdigest()
            origin = {"packages": {"urdf": "a" * 64, "mjcf": "b" * 64}}
            projection = json.dumps({
                "schema": "onboard.description-runtime/v1", "purpose": "runtime_geometry", "source": origin,
                "files": [{"path": name, "bytes": len(data), "sha256": pins[name]} for name, data in files.items()],
            }).encode()
            projection_pin = sha256(projection).hexdigest()
            (geometry / "manifest.json").write_bytes(projection)
            actuator = source / "scene/actuator/parameters.json"
            actuator.parent.mkdir(parents=True)
            actuator.write_bytes(b"{}")
            assets = {
                key: {"path": name, "sha256": pins[name]}
                for key, name in (("urdf", "urdf/robot.urdf"), ("mjcf", "mjcf/robot.xml"))
            }
            assets["actuator_parameters"] = {"path": "actuator/parameters.json", "sha256": sha256(b"{}").hexdigest()}
            mesh = {"path": "meshes/visual/robot.stl", "sha256": pins["meshes/visual/robot.stl"]}
            assets["visual_meshes"] = [mesh]
            scene = source / "scene/scene.json"
            profile = {
                "scene": "payload/scene/scene.json",
                "payload": {"directory": str(source)},
            }
            package = root / "package"

            def stage(output):
                scene.write_text(json.dumps({"schema_version": 1, "assets": assets, "source": {
                    "description": origin | {"manifest_sha256": projection_pin},
                }}))
                verified = read_description_projection(geometry, projection_pin)
                stage_payload(profile, output, stage_scene=partial(stage_scene_files, projection=(geometry, *verified)),
                              description_manifest=verified[0])

            stage(package)
            self.assertEqual((package / "payload/description/manifest.json").read_bytes(), projection)
            for name, data in files.items():
                self.assertEqual((package / "payload/scene" / name).read_bytes(), data)

            approved = origin
            origin = {"packages": approved["packages"] | {"mjcf": "0" * 64}}
            with self.assertRaisesRegex(ValueError, "differs from the selected Description projection"):
                stage(root / "wrong-model-package")
            origin = {"commit": "a" * 40, "tree": "b" * 40}
            with self.assertRaisesRegex(ValueError, "differs from the selected Description projection"):
                stage(root / "legacy-git-origin")
            origin = approved

            assets["visual_meshes"].append(mesh)
            with self.assertRaisesRegex(ValueError, "Invalid or duplicate simulation scene mesh"):
                stage(root / "duplicate")
            assets["visual_meshes"] = [mesh | {"sha256": "0" * 64}]
            with self.assertRaisesRegex(ValueError, "differs from the selected Description projection"):
                stage(root / "wrong-scene")
            (geometry / mesh["path"]).write_bytes(b"wrong")
            with self.assertRaisesRegex(ValueError, "Description projection file differs"):
                stage(root / "changed-geometry")


class DesktopBrowserTests(unittest.TestCase):
    command = ["/usr/bin/chromium", "--user-data-dir={profile}"]

    def test_existing_browser_omits_the_browser_command(self):
        validate_desktop_browser({})
        for invalid in (None, [], "chromium", ["chromium"], ["/usr/bin/chromium", 5]):
            with self.subTest(browser=invalid), self.assertRaises(ValueError):
                validate_desktop_browser({"browser": invalid})

    def test_accepts_a_visible_browser_with_a_private_profile(self):
        validate_desktop_browser({"browser": [*self.command, "--ozone-platform=x11"]})

    def test_rejects_options_that_suppress_the_desktop_window(self):
        for flag in ("--headless", "--headless=new", "-headless", "--ozone-platform=headless",
                     "--ozone-platform-hint=headless", "--no-startup-window", "--silent-launch",
                     "--start-minimized"):
            with self.subTest(flag=flag), self.assertRaisesRegex(ValueError, "visible window"):
                validate_desktop_browser({"browser": [*self.command, flag]})

    def test_rejects_missing_or_overridden_private_profile(self):
        executable, private = self.command
        for flags in ([], ["--user-data-dir=/tmp/chrome"], [private, private],
                      [private, "-user-data-dir=/tmp/chrome"]):
            with self.subTest(flags=flags), self.assertRaisesRegex(ValueError, "private launcher profile"):
                validate_desktop_browser({"browser": [executable, *flags]})

    def test_rejects_the_end_of_options_before_the_private_profile(self):
        executable, private = self.command
        with self.assertRaisesRegex(ValueError, "options must precede"):
            validate_desktop_browser({"browser": [executable, "--", private]})
