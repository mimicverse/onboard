# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

import contextlib
import gzip
import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zipfile

from build import motion_profile, release_assets as release, verify_release_ci
from simulation.control_supply import BYTECODE_HEADER, CONTROL_REPOSITORY


def tar_data(*members):
    data = io.BytesIO()
    with tarfile.open(fileobj=data, mode='w') as archive:
        for name, content in members:
            entry = tarfile.TarInfo(name)
            entry.size = len(content)
            archive.addfile(entry, io.BytesIO(content))
    data.seek(0)
    return data


def fake_elf64_x86_64(tag: bytes) -> bytes:
    header = bytearray(64)
    header[:7] = b'\x7fELF\x02\x01\x01'
    header[18:20] = (62).to_bytes(2, 'little')
    return bytes(header) + tag


class ReleaseAssetsTest(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)

    def test_release_exposes_only_independent_motion_methods(self):
        velocity = {"forward_mm_per_s": 100, "lateral_mm_per_s": 0, "yaw_mrad_per_s": 0}
        steps = [{"entry_id": "walk", "binding_id": "walk-binding", "allowed_targets": [velocity]},
                 {"entry_id": "transition", "binding_id": "transition-binding", "allowed_targets": [True]}]
        methods = [{"method_id": step["entry_id"], "version": "1", "steps": [step]} for step in steps]
        actions = [{"id": m["method_id"], "method_id": m["method_id"], "version": "1",
                    "control_mode": m["method_id"]} for m in methods]
        profile = {"motion_actions": actions, "skill": {"task_methods": methods}}
        commands = {"walk": ("1", {"kind": "walk", "targets": [velocity]}),
                    "transition": ("1", {"kind": "transition"})}
        self.assertEqual(motion_profile.direct_motion_actions(profile), commands)
        manual = profile | {"skill": {"task_methods": [methods[0] | {"manual_authorization_ms": 2000}, methods[1]]}}
        self.assertEqual(motion_profile.direct_motion_actions(manual),
                         commands | {"walk": ("1", {"kind": "manual_walk", "target": velocity})})
        sequence = {"method_id": "group", "version": "1", "steps": steps}
        self.assertEqual(motion_profile.direct_motion_actions(profile | {"skill": {"task_methods": methods + [sequence]}}),
                         commands)
        # Legacy contract_id alias is rejected.
        legacy_action = [{"contract_id": "walk", "version": "1"}]
        with self.assertRaises(ValueError):
            motion_profile.direct_motion_actions({"motion_actions": legacy_action, "skill": {"task_methods": methods}})
        for changed in (
            [methods[0] | {"steps": steps}, methods[1]],
            [methods[0] | {"locomotion_session": True}, methods[1]],
            [methods[0] | {"steps": [steps[0] | {"previous_result": {}}]}, methods[1]],
            methods[1:],
        ):
            with self.subTest(methods=changed), self.assertRaises(ValueError):
                motion_profile.direct_motion_actions(profile | {"skill": {"task_methods": changed}})

    def test_linux_release_names(self):
        self.assertEqual(release.linux_release_names('0.4.0'), {
            'release_version': '0.4.0',
            'tag': 'v0.4.0',
            'title': 'Onboard v0.4.0',
            'platform': 'linux-x86_64',
            'archive': 'onboard-v0.4.0-linux-x86_64.tar.gz',
        })
        with self.assertRaises(ValueError):
            release.linux_release_names('v0.4.0')

    def test_project_standalone_model_archives(self):
        args = SimpleNamespace(urdf=self.root / 'urdf.tgz', mjcf=self.root / 'mjcf.tgz', output=self.root / 'geometry')
        revision = b'1' * 40
        visual = 'meshes/visual/body.stl'
        collision = 'meshes/collision/foot.obj'
        urdf = b'<robot name="model"><mesh filename="meshes/visual/body.stl"/></robot>'
        mjcf = (b'<mujoco model="model"><asset><mesh file="meshes/visual/body.stl"/>'
                b'<mesh file="meshes/collision/foot.obj"/></asset></mujoco>')

        def pack(kind, entry, xml, meshes, rev=revision):
            rows = {entry: xml, 'NOTICE.txt': b'Revision: ' + rev + b'\n', **meshes}
            raw = tar_data(*[(f'model/{path}', data) for path, data in rows.items()])
            data = gzip.compress(raw.getvalue(), mtime=0)
            getattr(args, kind).write_bytes(data)
            return release.digest(data)

        args.urdf_sha256 = pack('urdf', 'robot.urdf', urdf, {visual: b'visual'})
        args.mjcf_sha256 = pack('mjcf', 'robot.xml', mjcf, {visual: b'visual', collision: b'collision'})
        pin = release.project_model_packages(args)
        manifest, inventory = release.read_description_projection(args.output, pin)
        self.assertEqual(release.json_object(manifest)['source']['packages'],
                         {'urdf': args.urdf_sha256, 'mjcf': args.mjcf_sha256})
        self.assertEqual(set(inventory), {*release.XML_ROOTS, visual, 'mjcf/collision/foot.obj'})
        self.assertIn(b'filename="../meshes/visual/body.stl"', (args.output / 'urdf/robot.urdf').read_bytes())
        self.assertIn(b'file="collision/foot.obj"', (args.output / 'mjcf/robot.xml').read_bytes())

        args.output = self.root / 'rejected'
        args.urdf_sha256 = '0' * 64
        with self.assertRaisesRegex(ValueError, 'URDF archive SHA-256 differs'):
            release.project_model_packages(args)

    def _build_valid_seal_fixture(self, *, extra_members=(), skill_state='candidate'):
        onboard_commit, onboard_tree = 'a' * 40, 'b' * 40
        ctrl_commit, ctrl_tree = 'c' * 40, 'd' * 40
        skill_commit, skill_tree = 'e' * 40, 'f' * 40
        sdk_sha = '1' * 64

        # Build valid description projection via project_model_packages
        proj_dir = self.root / 'desc'
        visual = 'meshes/visual/body.stl'
        urdf = b'<robot name="model"><mesh filename="meshes/visual/body.stl"/></robot>'
        mjcf = b'<mujoco model="model"><asset><mesh file="meshes/visual/body.stl"/></asset></mujoco>'
        rev = b'2' * 40
        for kind, entry, xml in (('urdf', 'robot.urdf', urdf), ('mjcf', 'robot.xml', mjcf)):
            raw = tar_data((f'm/{entry}', xml), ('m/NOTICE.txt', b'Revision: ' + rev + b'\n'), (f'm/{visual}', b'mesh'))
            (self.root / f'{kind}.tgz').write_bytes(gzip.compress(raw.getvalue(), mtime=0))
        urdf_sha = release.sha256_file(self.root / 'urdf.tgz')
        mjcf_sha = release.sha256_file(self.root / 'mjcf.tgz')
        proj_sha = release.project_model_packages(SimpleNamespace(
            urdf=self.root / 'urdf.tgz', urdf_sha256=urdf_sha,
            mjcf=self.root / 'mjcf.tgz', mjcf_sha256=mjcf_sha,
            output=proj_dir,
        ))
        proj_bytes = (proj_dir / 'manifest.json').read_bytes()

        # Synthetic executables & runtime bytecode
        control_bin = fake_elf64_x86_64(b'control')
        skill_bin = fake_elf64_x86_64(b'skill')
        console_bin = fake_elf64_x86_64(b'console')
        relay_bin = fake_elf64_x86_64(b'relay')
        pyc_bytes = BYTECODE_HEADER + b'body'
        req_bytes = b'mujoco-core==4.0.1\n'

        runtime_files = {
            'simulation/mujoco/actuator.pyc': release.digest(pyc_bytes),
            'simulation/mujoco/gimbal.pyc': release.digest(pyc_bytes),
            'simulation/mujoco/plant.pyc': release.digest(pyc_bytes),
            'simulation/mujoco/scene_assets.pyc': release.digest(pyc_bytes),
            'simulation/mujoco/world.pyc': release.digest(pyc_bytes),
            'simulation/mujoco/requirements-linux-x86_64-cp312.txt': release.digest(req_bytes),
        }
        build_json = release.encoded({
            'schema_version': 1,
            'role': 'onboard-simulation-control',
            'target': 'x86_64-unknown-linux-gnu',
            'version': '0.1.0',
            'repository': CONTROL_REPOSITORY,
            'source_commit': ctrl_commit,
            'source_tree': ctrl_tree,
            'artifact_sha256': release.digest(control_bin),
            'python': {'version': '3.12.11', 'bytecode_magic': 'cb0d0d0a'},
            'archives': {'onboard-robot-control-sdk': {
                'repository': CONTROL_REPOSITORY, 'source_commit': ctrl_commit, 'sha256': sdk_sha, 'version': '0.1.0',
            }},
            'runtime_files': runtime_files,
        })
        scene_bytes = release.encoded({
            'schema_version': 1,
            'source': {'description': {
                'manifest_sha256': proj_sha,
                'packages': {'urdf': urdf_sha, 'mjcf': mjcf_sha},
            }},
        })
        model_bytes = b'onnx'
        manifest_bytes = b'{"contract":"walk"}'
        wasm_bytes = b'\x00asm\x01\x00\x00\x00'
        verif_bytes = b'report'
        ev_bytes = release.encoded({'ok': True})
        lib_bytes = b'library'

        velocity = {'forward_mm_per_s': 100, 'lateral_mm_per_s': 0, 'yaw_mrad_per_s': 0}
        profile_obj = {
            'schema_version': 1,
            'control': {'control': {'modes': [{'name': 'walk', 'tracking': {'policy': {
                'model': 'payload/models/walk.onnx', 'manifest': 'payload/models/walk.json',
            }}}]}},
            'motion_actions': [{'id': 'walk', 'method_id': 'walk', 'version': '1', 'control_mode': 'walk'}],
            'skill': {
                'library': {
                    'manifest': 'skills/library.pb',
                    'sha256': release.digest(lib_bytes),
                    'entries': [{'id': 'walk', 'artifact': 'skills/walk.wasm',
                                 'verification': 'skills/walk.pb', 'evidence': 'payload/evidence/walk.json'}],
                },
                'task_methods': [{'method_id': 'walk', 'version': '1', 'manual_authorization_ms': 2000,
                                  'steps': [{'entry_id': 'walk', 'binding_id': 'b1', 'allowed_targets': [velocity]}]}],
            },
            'payload': {'sha256': {
                'models/walk.onnx': release.digest(model_bytes),
                'models/walk.json': release.digest(manifest_bytes),
                'evidence/walk.json': release.digest(ev_bytes),
            }},
        }
        profile_bytes = release.encoded(profile_obj)

        exec_meta = {
            'control': {'repository': CONTROL_REPOSITORY, 'source_commit': ctrl_commit, 'source_tree': ctrl_tree,
                        'sha256': release.digest(control_bin), 'source_build_record_sha256': release.digest(build_json)},
            'skill': {'repository': release.SKILL_REPOSITORY, 'source_commit': skill_commit, 'source_tree': skill_tree,
                      'sha256': release.digest(skill_bin)},
            'console': {'repository': 'mimicverse/onboard', 'source_commit': onboard_commit, 'source_tree': onboard_tree,
                        'sha256': release.digest(console_bin)},
            'realtime_relay': {'repository': 'mimicverse/onboard', 'source_commit': onboard_commit, 'source_tree': onboard_tree,
                               'sha256': release.digest(relay_bin)},
        }
        materials_bytes = release.encoded({
            'schema_version': 1, 'profile_sha256': release.digest(profile_bytes), 'executables': exec_meta,
        })
        release_json = release.encoded({
            'schema_version': 1,
            'target': 'linux-x86_64',
            'release_names': release.linux_release_names('0.4.0'),
            'onboard': {'source_commit': onboard_commit, 'source_tree': onboard_tree},
            'materials_sha256': release.digest(materials_bytes),
            'profile_sha256': release.digest(profile_bytes),
            'source_profile_sha256': release.digest(profile_bytes),
            'scene': {'path': 'payload/scene/scene.json', 'sha256': release.digest(scene_bytes)},
            'skill_library': {'path': 'skills/library.pb', 'sha256': release.digest(lib_bytes)},
            'executables': {
                'control': exec_meta['control'] | {'path': 'bin/onboard-simulation-control'},
                'skill': exec_meta['skill'] | {'path': 'bin/onboard-skill-execution-runtime'},
                'console': exec_meta['console'] | {'path': 'bin/onboard-console'},
                'realtime_relay': exec_meta['realtime_relay'] | {'path': 'bin/onboard-realtime-relay'},
            },
        })

        files = {
            'release.json': release_json,
            'profile.json': profile_bytes,
            'bin/onboard-simulation-control': control_bin,
            'bin/build.json': build_json,
            'bin/onboard-skill-execution-runtime': skill_bin,
            'bin/onboard-console': console_bin,
            'bin/onboard-realtime-relay': relay_bin,
            'payload/description/manifest.json': proj_bytes,
            'payload/scene/scene.json': scene_bytes,
            'payload/scene/urdf/robot.urdf': (proj_dir / 'urdf/robot.urdf').read_bytes(),
            'payload/scene/mjcf/robot.xml': (proj_dir / 'mjcf/robot.xml').read_bytes(),
            f'payload/scene/{visual}': (proj_dir / visual).read_bytes(),
            'payload/models/walk.onnx': model_bytes,
            'payload/models/walk.json': manifest_bytes,
            'payload/evidence/walk.json': ev_bytes,
            'skills/library.pb': lib_bytes,
            'skills/walk.wasm': wasm_bytes,
            'skills/walk.pb': verif_bytes,
            **{path: (req_bytes if path.endswith('.txt') else pyc_bytes) for path in runtime_files},
            **dict(extra_members),
        }
        sums = ''.join(f'{release.digest(data)}  {rel}\n' for rel, data in sorted(files.items())).encode()
        files['SHA256SUMS'] = sums

        sim_tar = self.root / 'onboard-v0.4.0-linux-x86_64.tar.gz'
        raw = tar_data(*[(f'onboard-simulation/{k}', v) for k, v in sorted(files.items())])
        sim_tar.write_bytes(gzip.compress(raw.getvalue(), mtime=0))

        materials_path = self.root / 'materials.json'
        materials_path.write_bytes(materials_bytes)
        handoff_bytes = release.encoded({
            'state': skill_state,
            'source_commit': skill_commit,
            'source_tree': skill_tree,
            'robot_control': {'sdk': {'source_commit': ctrl_commit, 'sha256': sdk_sha}},
            'runtime': {'linux-x86_64': {'path': 'x86_64/onboard-skill-execution-runtime', 'sha256': release.digest(skill_bin)}},
        })
        handoff_path = self.root / 'skill-handoff.json'
        handoff_path.write_bytes(handoff_bytes)

        args = SimpleNamespace(
            description=proj_dir, description_sha256=proj_sha,
            simulation=sim_tar, output=self.root / 'sealed',
            skill_handoff=handoff_path, skill_handoff_sha256=release.digest(handoff_bytes),
            simulation_materials=materials_path, simulation_materials_sha256=release.digest(materials_bytes),
            release_version='0.4.0',
        )
        return args, (onboard_commit, onboard_tree)

    def test_seal_succeeds_with_canonical_skill_handoff_schema(self):
        args, identity = self._build_valid_seal_fixture(skill_state='candidate')
        with patch.object(release, 'checkout_identity', return_value=identity):
            manifest_sha = release.seal(args)
        self.assertEqual(manifest_sha, release.sha256_file(args.output / 'release-manifest.json'))
        index = release.json_object((args.output / 'release-manifest.json').read_bytes())
        self.assertEqual(index['scope'], 'desktop-simulation')
        self.assertEqual(index['handoff_state'], 'candidate')
        self.assertEqual(index['targets']['linux-x86_64']['archive']['path'], 'onboard-v0.4.0-linux-x86_64.tar.gz')

    def test_seal_rejects_training_files_and_mismatched_skill_handoff(self):
        args, identity = self._build_valid_seal_fixture(extra_members=(('payload/models/model.pt', b'pt'),))
        with patch.object(release, 'checkout_identity', return_value=identity):
            with self.assertRaisesRegex(ValueError, 'Training inputs are not runtime assets'):
                release.seal(args)

    def test_seal_rejects_members_outside_simulation_root_prefix(self):
        args, identity = self._build_valid_seal_fixture(skill_state='candidate')
        members = []
        with tarfile.open(args.simulation, 'r:gz') as archive:
            for item in archive.getmembers():
                extracted = archive.extractfile(item)
                if extracted is not None:
                    members.append((item.name, extracted.read()))
        members.append(('stray-outside/payload.bin', b'unverified'))
        raw = tar_data(*members)
        args.simulation.write_bytes(gzip.compress(raw.getvalue(), mtime=0))
        with patch.object(release, 'checkout_identity', return_value=identity):
            with self.assertRaisesRegex(ValueError, 'members outside onboard-simulation/'):
                release.seal(args)

    def test_seal_rejects_non_directory_simulation_root_member(self):
        args, identity = self._build_valid_seal_fixture(skill_state='candidate')
        members = [('onboard-simulation', b'not-a-directory')]
        with tarfile.open(args.simulation, 'r:gz') as archive:
            for item in archive.getmembers():
                extracted = archive.extractfile(item)
                if extracted is not None:
                    members.append((item.name, extracted.read()))
        raw = tar_data(*members)
        args.simulation.write_bytes(gzip.compress(raw.getvalue(), mtime=0))
        with patch.object(release, 'checkout_identity', return_value=identity):
            with self.assertRaisesRegex(ValueError, 'root member must be a directory'):
                release.seal(args)

    def test_verify_release_ci_gate_enforces_latest_green_runs_and_consumed_sdks(self):
        commits = {
            'mimicverse/onboard-robot-control': '1' * 40,
            'mimicverse/onboard-skill-execution': '2' * 40,
            'mimicverse/onboard': '3' * 40,
        }
        sdk_names = (
            'onboard-hardware-sdk-0.13.0.crate',
            'onboard-robot-control-sdk-0.3.0.crate',
            'onboard-skill-execution-sdk-0.1.3.crate',
            'onboard-task-api-0.1.3.crate',
        )
        poses = (
            'bipedal-home',
            'bipedal-transition',
            'quadrupedal-home',
            'quadrupedal-transition',
        )
        skills = (
            'bipedal_walk',
            'quadrupedal_walk',
            'bipedal_to_quadrupedal',
            'quadrupedal_to_bipedal',
        )

        def make_tar_gz(members: dict[str, bytes]) -> bytes:
            buf = io.BytesIO()
            with tarfile.open(fileobj=buf, mode='w:gz') as tf:
                for member_name, data in sorted(members.items()):
                    info = tarfile.TarInfo(member_name)
                    info.size = len(data)
                    tf.addfile(info, io.BytesIO(data))
            return buf.getvalue()

        def build_release_bundle(
            dest_dir: Path,
            *,
            handoff_state: str,
            ev_override=None,
            mutate_runtime=None,
            mutate_assembly=None,
            mutate_inputs=None,
        ):
            dest_dir.mkdir(parents=True, exist_ok=True)
            assets: dict[str, dict] = {}
            digests: dict[str, str] = {}
            for name in sdk_names:
                payload = f'crate:{name}'.encode()
                (dest_dir / name).write_bytes(payload)
                digests[name] = release.digest(payload)
                assets[name] = {'bytes': len(payload), 'sha256': digests[name]}

            ctrl_bytes = b'elf:control-v050'
            skill_rt_bytes = b'elf:skill-runtime-v050'
            scene_bytes = b'{"scene":"m3.2"}'
            ref_bytes = b'{"reference":"201pts"}'
            ctrl_sha = release.digest(ctrl_bytes)
            skill_rt_sha = release.digest(skill_rt_bytes)
            scene_sha = release.digest(scene_bytes)
            ref_sha = release.digest(ref_bytes)

            pose_bytes = {f'{p}.json': f'{{"pose":"{p}"}}'.encode() for p in poses}
            expected_poses = {k: release.digest(v) for k, v in pose_bytes.items()}

            model_bytes = {s: f'onnx:{s}'.encode() for s in skills}
            manifest_bytes = {s: f'{{"manifest":"{s}"}}'.encode() for s in skills}
            wasm_bytes = {s: f'wasm:{s}'.encode() for s in skills}
            deployment_models = {}
            motion_runtime_members = {'models/transitions/reference.json': ref_sha}
            wasm_guests_map = {}
            for s in skills:
                onnx_name = f'{s}.onnx'
                deployment_models[s] = onnx_name
                (dest_dir / onnx_name).write_bytes(model_bytes[s])
                assets[onnx_name] = {'bytes': len(model_bytes[s]), 'sha256': release.digest(model_bytes[s])}
                motion_runtime_members[f'models/{s}/manifest.json'] = release.digest(manifest_bytes[s])
                wasm_guests_map[s] = {'wasm_sha256': release.digest(wasm_bytes[s])}

            runtime_files: dict[str, bytes] = {
                'bin/onboard-simulation-control': ctrl_bytes,
                'bin/onboard-skill-execution-runtime': skill_rt_bytes,
                'payload/scene/scene.json': scene_bytes,
            }
            for pf, pb in pose_bytes.items():
                runtime_files[f'payload/{pf}'] = pb
            for s in skills:
                runtime_files[f'payload/models/{s}/model.onnx'] = model_bytes[s]
                runtime_files[f'payload/models/{s}/manifest.json'] = manifest_bytes[s]
                runtime_files[f'skills/{wasm_guests_map[s]["wasm_sha256"]}.wasm'] = wasm_bytes[s]

            assembly_files: dict[str, bytes] = {
                'payload/scene/scene.json': scene_bytes,
            }

            handoff_sha = release.digest(b'handoff-manifest')
            lock_sha = release.digest(b'sdk-lock')
            test_only = handoff_state == 'candidate'

            for pose in poses:
                is_root = pose == 'bipedal-home'
                lib_rel = 'skills/library.pb' if is_root else f'payload/start-profiles/{pose}/library.pb'
                lib_data = f'library:{pose}'.encode()
                lib_sha = release.digest(lib_data)
                approval_sha = release.digest(f'approval:{pose}'.encode())
                entries = []
                for s in skills:
                    ev_rel = (
                        f'payload/evidence/{s}.evidence.json'
                        if is_root
                        else f'payload/start-profiles/{pose}/{s}.evidence.json'
                    )
                    ver_rel = (
                        f'skills/{s}.verification.pb'
                        if is_root
                        else f'payload/start-profiles/{pose}/{s}.verification.pb'
                    )
                    binding_id = f'mujoco-{s.replace("_", "-")}'
                    wsha = wasm_guests_map[s]['wasm_sha256']
                    entries.append({
                        'id': s,
                        'artifact': f'skills/{wsha}.wasm',
                        'evidence': ev_rel,
                        'verification': ver_rel,
                        'bindings': [{'id': binding_id, 'object': 'simulated-robot'}],
                    })
                    ctrl_obj = {
                        'artifact': {'sha256': ctrl_sha, 'target': 'linux-x86_64'},
                        'manifest_sha256': motion_runtime_members[f'models/{s}/manifest.json'],
                        'mode': s,
                        'model_sha256': assets[f'{s}.onnx']['sha256'],
                        'motion_protection_sha256': release.digest(f'prot:{s}'.encode()),
                    }
                    if 'to' in s:
                        ctrl_obj['reference_sha256'] = ref_sha
                    ev_doc = {
                        'schema_version': 1,
                        'sdk_handoff_state': handoff_state,
                        'test_only': test_only,
                        'approval_subject_sha256': approval_sha,
                        'check_qualification_sha256': release.digest(f'qual:{pose}:{s}'.encode()),
                        'entry_sha256': release.digest(f'entry:{pose}:{s}'.encode()),
                        'package_manifest_sha256': release.digest(f'pkg:{pose}:{s}'.encode()),
                        'profile_template_sha256': release.digest(f'tpl:{pose}'.encode()),
                        'sdk_handoff_sha256': handoff_sha,
                        'sdk_lock_sha256': lock_sha,
                        'check_world_readback': {
                            'exit': 0,
                            'stdout_sha256': release.digest(b''),
                            'stderr_sha256': release.digest(b''),
                        },
                        'check_policy_readback': {
                            'exit': 0,
                            'stdout_sha256': release.digest(f'policy-ok:{s}'.encode()),
                            'stderr_sha256': release.digest(b''),
                        },
                        'wasm_sha256': wsha,
                        'selection': {
                            'binding_id': binding_id,
                            'method_id': s,
                            'scene_sha256': scene_sha,
                            'reset_pose_sha256': expected_poses[f'{pose}.json'],
                            'source_model_sha256': assets[f'{s}.onnx']['sha256'],
                            'control_sdk': {
                                'sha256': digests['onboard-robot-control-sdk-0.3.0.crate'],
                                'source_commit': commits['mimicverse/onboard-robot-control'],
                            },
                            'skill_runtime': {'sha256': skill_rt_sha, 'target': 'linux-x86_64'},
                            'control': ctrl_obj,
                            'motion_basis': {
                                'calibration_sha256': release.digest(f'cal:{pose}'.encode()),
                                'calibration_version': 'policy-home-simulation-1',
                                'machine': 'linux-simulation',
                                'reference_frame': 'initial-heading',
                                'reference_point': 'body-origin',
                            },
                        },
                    }
                    if ev_override is not None:
                        ev_doc = ev_override(pose, s, ev_doc)
                    ev_bytes = json.dumps(ev_doc, sort_keys=True).encode('utf-8')
                    ver_bytes = f'verification:{pose}:{s}'.encode()
                    runtime_files[ev_rel] = ev_bytes
                    assembly_files[ev_rel] = ev_bytes
                    runtime_files[ver_rel] = ver_bytes
                    assembly_files[ver_rel] = ver_bytes

                runtime_files[lib_rel] = lib_data
                assembly_files[lib_rel] = lib_data
                if is_root:
                    prof_doc = {
                        'pose_name': pose,
                        'executables': {
                            'control': 'bin/onboard-simulation-control',
                            'skill': 'bin/onboard-skill-execution-runtime',
                        },
                        'skill': {'library': {'manifest': lib_rel, 'sha256': lib_sha, 'entries': entries}},
                    }
                    prof_rel = 'profile.json'
                else:
                    prof_doc = {
                        'extends': 'profile.json',
                        'pose_name': pose,
                        'skill': {'library': {'manifest': lib_rel, 'sha256': lib_sha, 'entries': entries}},
                    }
                    prof_rel = f'payload/start-profiles/{pose}/profile.json'
                prof_bytes = json.dumps(prof_doc, sort_keys=True).encode('utf-8')
                runtime_files[prof_rel] = prof_bytes
                assembly_files[prof_rel] = prof_bytes

            if mutate_runtime is not None:
                mutate_runtime(runtime_files)
            if mutate_assembly is not None:
                mutate_assembly(assembly_files)

            assembly_members = {f'export/{k}': release.digest(v) for k, v in sorted(assembly_files.items())}
            runtime_bytes = make_tar_gz({f'onboard-simulation/{k}': v for k, v in runtime_files.items()})
            assembly_bytes = make_tar_gz({f'export/{k}': v for k, v in assembly_files.items()})
            (dest_dir / 'onboard-v0.4.1-linux-x86_64.tar.gz').write_bytes(runtime_bytes)
            (dest_dir / 'assembly-inputs.tar.gz').write_bytes(assembly_bytes)
            assets['assembly-inputs.tar.gz'] = {
                'bytes': len(assembly_bytes),
                'sha256': release.digest(assembly_bytes),
            }
            rev_key = 'source_revisions' if handoff_state == 'protected-main' else 'source_candidates'
            ri = {
                'handoff_state': handoff_state,
                'target': 'linux-x86_64',
                rev_key: {repo: {'commit': sha} for repo, sha in commits.items()},
                'expected_poses': expected_poses,
                'deployment_models': deployment_models,
                'program_sha256': {'control': ctrl_sha, 'skill': skill_rt_sha},
                'wasm_guests': {'guests': wasm_guests_map},
                'motion_runtime_members': motion_runtime_members,
                'assembly_members': assembly_members,
                'publication': {
                    'tag': 'v0.4.1',
                    'runtime': {
                        'name': 'onboard-v0.4.1-linux-x86_64.tar.gz',
                        'bytes': len(runtime_bytes),
                        'sha256': release.digest(runtime_bytes),
                    },
                },
                'assets': assets,
            }
            if mutate_inputs is not None:
                mutate_inputs(ri)
            return ri, digests

        sdk_dir = self.root / 'sdks'
        release_inputs, digests = build_release_bundle(sdk_dir, handoff_state='protected-main')

        def all_green(repo, workflow, sha):
            return [{'id': 99, 'run_attempt': 1, 'head_sha': sha, 'event': 'push', 'head_branch': 'main',
                     'status': 'completed', 'conclusion': 'success', 'html_url': f'https://example/{repo}'}]

        expected_by_repo = {
            'mimicverse/onboard-robot-control': {
                'onboard-hardware-sdk-0.13.0.crate': digests['onboard-hardware-sdk-0.13.0.crate'],
            },
            'mimicverse/onboard-skill-execution': {
                'onboard-robot-control-sdk-0.3.0.crate': digests['onboard-robot-control-sdk-0.3.0.crate'],
            },
            'mimicverse/onboard': dict(digests),
        }

        def matching_sdks(repo, run_id):
            return dict(expected_by_repo[repo])

        verified = verify_release_ci.verify_release_gate(
            release_inputs, sdk_dir=sdk_dir, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
        )
        self.assertEqual(len(verified), 3)

        # Negative regressions on inner qualification completeness & bindings (fail closed!).
        # 1. Hollow 2-field evidence JSON must NEVER pass.
        hollow_dir = self.root / 'neg-hollow'
        hollow_ri, _ = build_release_bundle(
            hollow_dir,
            handoff_state='protected-main',
            ev_override=lambda _p, _s, _ev: {'sdk_handoff_state': 'protected-main', 'test_only': False},
        )
        with self.assertRaisesRegex(ValueError, 'schema_version'):
            verify_release_ci.verify_release_gate(
                hollow_ri, sdk_dir=hollow_dir, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        # 2. Missing 1 of 16 evidence files (15/16) in BOTH archives must fail closed.
        missing_ev_key = 'payload/start-profiles/quadrupedal-transition/quadrupedal_to_bipedal.evidence.json'
        dir_15 = self.root / 'neg-15'
        ri_15, _ = build_release_bundle(
            dir_15,
            handoff_state='protected-main',
            mutate_runtime=lambda m: m.pop(missing_ev_key),
            mutate_assembly=lambda m: m.pop(missing_ev_key),
        )
        with self.assertRaisesRegex(ValueError, 'evidence.json set mismatch'):
            verify_release_ci.verify_release_gate(
                ri_15, sdk_dir=dir_15, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        # 3. Extra 17th evidence file (17/16) in BOTH archives must fail closed.
        extra_ev_key = 'payload/evidence/extra_stray.evidence.json'
        dir_17 = self.root / 'neg-17'
        ri_17, _ = build_release_bundle(
            dir_17,
            handoff_state='protected-main',
            mutate_runtime=lambda m: m.__setitem__(extra_ev_key, b'{"stray":true}'),
            mutate_assembly=lambda m: m.__setitem__(extra_ev_key, b'{"stray":true}'),
        )
        with self.assertRaisesRegex(ValueError, 'evidence.json set mismatch'):
            verify_release_ci.verify_release_gate(
                ri_17, sdk_dir=dir_17, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        # 4. Duplicate skill entry in a pose profile must fail closed.
        def dup_skill(m: dict[str, bytes]) -> None:
            prof = json.loads(m['profile.json'])
            prof['skill']['library']['entries'][1] = dict(prof['skill']['library']['entries'][0])
            m['profile.json'] = json.dumps(prof, sort_keys=True).encode('utf-8')

        dir_dup = self.root / 'neg-dup'
        ri_dup, _ = build_release_bundle(
            dir_dup, handoff_state='protected-main', mutate_runtime=dup_skill, mutate_assembly=dup_skill,
        )
        with self.assertRaisesRegex(ValueError, 'Duplicate skill entry'):
            verify_release_ci.verify_release_gate(
                ri_dup, sdk_dir=dir_dup, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        # 5. Mismatched ONNX model_sha256 inside one evidence record must fail closed.
        dir_bad_onnx = self.root / 'neg-onnx'
        ri_bad_onnx, _ = build_release_bundle(
            dir_bad_onnx,
            handoff_state='protected-main',
            ev_override=lambda p, s, ev: (
                ev
                if not (p == 'bipedal-home' and s == 'bipedal_walk')
                else (ev['selection']['control'].__setitem__('model_sha256', '0' * 64) or ev)
            ),
        )
        with self.assertRaisesRegex(ValueError, 'selection.control mismatch'):
            verify_release_ci.verify_release_gate(
                ri_bad_onnx, sdk_dir=dir_bad_onnx, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        # 6. Mismatched control_sdk.source_commit or non-zero check_policy_readback.exit must fail closed.
        dir_bad_sdk = self.root / 'neg-sdk-commit'
        ri_bad_sdk, _ = build_release_bundle(
            dir_bad_sdk,
            handoff_state='protected-main',
            ev_override=lambda p, s, ev: (
                ev
                if not (p == 'quadrupedal-home' and s == 'quadrupedal_walk')
                else (ev['selection']['control_sdk'].__setitem__('source_commit', 'f' * 40) or ev)
            ),
        )
        with self.assertRaisesRegex(ValueError, 'control_sdk'):
            verify_release_ci.verify_release_gate(
                ri_bad_sdk, sdk_dir=dir_bad_sdk, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        dir_bad_readback = self.root / 'neg-readback'
        ri_bad_readback, _ = build_release_bundle(
            dir_bad_readback,
            handoff_state='protected-main',
            ev_override=lambda p, s, ev: (
                ev
                if not (p == 'bipedal-transition' and s == 'bipedal_to_quadrupedal')
                else (ev['check_policy_readback'].__setitem__('exit', 1) or ev)
            ),
        )
        with self.assertRaisesRegex(ValueError, 'failed check_policy_readback'):
            verify_release_ci.verify_release_gate(
                ri_bad_readback, sdk_dir=dir_bad_readback, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        # 7. Verification protobuf mismatch between runtime tarball and assembly-inputs.tar.gz must fail closed.
        dir_ver_skew = self.root / 'neg-ver-skew'
        ri_ver_skew, _ = build_release_bundle(
            dir_ver_skew,
            handoff_state='protected-main',
            mutate_runtime=lambda m: m.__setitem__('skills/bipedal_walk.verification.pb', b'tampered-ver'),
        )
        with self.assertRaisesRegex(ValueError, 'verifications differ'):
            verify_release_ci.verify_release_gate(
                ri_ver_skew, sdk_dir=dir_ver_skew, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        # Protected-main must reject pull_request or non-main branch runs.
        def pr_only(repo, workflow, sha):
            return [{'id': 99, 'run_attempt': 1, 'head_sha': sha, 'event': 'pull_request', 'head_branch': 'feat',
                     'status': 'completed', 'conclusion': 'success'}]

        with self.assertRaisesRegex(ValueError, 'No GitHub Actions main push run'):
            verify_release_ci.verify_release_gate(
                release_inputs, sdk_dir=sdk_dir, fetch_runs=pr_only, fetch_run_sdks=matching_sdks,
            )

        # Candidate uses source_candidates (not source_revisions); mismatched keys and inner evidence are rejected.
        cand_dir = self.root / 'sdks-cand'
        candidate_inputs, _ = build_release_bundle(cand_dir, handoff_state='candidate')
        with self.assertRaisesRegex(ValueError, 'Unsupported handoff_state'):
            verify_release_ci.verify_release_gate(
                candidate_inputs, sdk_dir=cand_dir, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )
        # Negative regression: outer claims protected-main while inner tarball carries candidate/test_only=true.
        spoofed_protected = dict(candidate_inputs)
        spoofed_protected['handoff_state'] = 'protected-main'
        spoofed_protected['source_revisions'] = spoofed_protected.pop('source_candidates')
        with self.assertRaisesRegex(ValueError, 'Inner qualification evidence'):
            verify_release_ci.verify_release_gate(
                spoofed_protected, sdk_dir=cand_dir, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )
        self.assertEqual(
            len(verify_release_ci.verify_release_gate(
                candidate_inputs, sdk_dir=cand_dir, allow_candidate=True,
                fetch_runs=pr_only, fetch_run_sdks=matching_sdks,
            )),
            3,
        )
        mismatched_candidate = candidate_inputs | {'source_revisions': release_inputs['source_revisions']}
        with self.assertRaisesRegex(ValueError, 'must not contain'):
            verify_release_ci.verify_release_gate(
                mismatched_candidate, sdk_dir=cand_dir, allow_candidate=True,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )

        # An older green run must NEVER mask a newer failed run on the same SHA.
        def green_then_red(repo, workflow, sha):
            if repo == 'mimicverse/onboard':
                return [
                    {'id': 99, 'run_attempt': 1, 'head_sha': sha, 'event': 'push', 'head_branch': 'main',
                     'status': 'completed', 'conclusion': 'success'},
                    {'id': 100, 'run_attempt': 1, 'head_sha': sha, 'event': 'push', 'head_branch': 'main',
                     'status': 'completed', 'conclusion': 'failure'},
                ]
            return all_green(repo, workflow, sha)

        with self.assertRaisesRegex(ValueError, 'Latest GitHub Actions run did not pass'):
            verify_release_ci.verify_release_gate(
                release_inputs, sdk_dir=sdk_dir, fetch_runs=green_then_red, fetch_run_sdks=matching_sdks,
            )

        # Mismatched or unexpected SDK set consumed by a passing CI run must be rejected.
        def wrong_ci_sdk(repo, run_id):
            return expected_by_repo[repo] | {'onboard-hardware-sdk-0.13.0.crate': '0' * 64}

        with self.assertRaisesRegex(ValueError, 'consumed mismatched SDK'):
            verify_release_ci.verify_release_gate(
                release_inputs, sdk_dir=sdk_dir, fetch_runs=all_green, fetch_run_sdks=wrong_ci_sdk,
            )

        def extra_ci_sdk(repo, run_id):
            return expected_by_repo[repo] | {'extra-crate-0.0.1.crate': 'f' * 64}

        with self.assertRaisesRegex(ValueError, 'unexpected SDK set'):
            verify_release_ci.verify_release_gate(
                release_inputs, sdk_dir=sdk_dir, fetch_runs=all_green, fetch_run_sdks=extra_ci_sdk,
            )

        # Publish entrypoint downloads and verifies the actual draft assets and SHA256SUMS,
        # then re-fetches remote metadata immediately before promoting.
        def write_valid_draft(_tag: str, dest: Path) -> None:
            sums = []
            for item in sorted(sdk_dir.iterdir()):
                data = item.read_bytes()
                (dest / item.name).write_bytes(data)
                sums.append(f'{release.digest(data)}  {item.name}')
            inputs_bytes = json.dumps(release_inputs).encode('utf-8')
            (dest / 'release-inputs.json').write_bytes(inputs_bytes)
            sums.append(f'{release.digest(inputs_bytes)}  release-inputs.json')
            (dest / 'SHA256SUMS').write_text('\n'.join(sorted(sums)) + '\n', encoding='utf-8')

        def write_tampered_draft(_tag: str, dest: Path) -> None:
            write_valid_draft(_tag, dest)
            (dest / 'onboard-v0.4.1-linux-x86_64.tar.gz').write_bytes(b'tampered-tarball')

        def write_missing_sums_draft(_tag: str, dest: Path) -> None:
            write_valid_draft(_tag, dest)
            (dest / 'SHA256SUMS').unlink()

        def write_missing_inputs_draft(_tag: str, dest: Path) -> None:
            write_valid_draft(_tag, dest)
            (dest / 'release-inputs.json').unlink()
            filtered = [
                line
                for line in (dest / 'SHA256SUMS').read_text(encoding='utf-8').splitlines()
                if not line.endswith('  release-inputs.json')
            ]
            (dest / 'SHA256SUMS').write_text('\n'.join(filtered) + '\n', encoding='utf-8')

        def draft_meta_for(target_commit: str, *, release_id: int = 777, mutate_second_call=None):
            calls = {'n': 0}

            def _fetch(_tag: str) -> dict:
                calls['n'] += 1
                with TemporaryDirectory() as tmp:
                    tmp_dir = Path(tmp)
                    write_valid_draft('v0.4.1', tmp_dir)
                    remote_assets = [
                        {
                            'id': 1000 + idx,
                            'name': item.name,
                            'size': item.stat().st_size,
                            'updated_at': '2026-12-12T10:00:00Z',
                            'digest': f'sha256:{release.digest(item.read_bytes())}',
                        }
                        for idx, item in enumerate(sorted(tmp_dir.iterdir()))
                    ]
                doc = {
                    'id': release_id,
                    'tag_name': 'v0.4.1',
                    'draft': True,
                    'target_commitish': target_commit,
                    'assets': remote_assets,
                }
                if calls['n'] >= 2 and mutate_second_call is not None:
                    mutate_second_call(doc)
                return doc

            return _fetch

        valid_draft_meta = draft_meta_for(commits['mimicverse/onboard'], release_id=777)
        wrong_commit_meta = draft_meta_for('9' * 40, release_id=777)

        promoted: list[int] = []
        with self.assertRaisesRegex(ValueError, 'target_commitish'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                fetch_draft_metadata=wrong_commit_meta,
                download_draft=write_valid_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        with self.assertRaisesRegex(ValueError, 'Archive size mismatch'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                fetch_draft_metadata=valid_draft_meta,
                download_draft=write_tampered_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        with self.assertRaisesRegex(ValueError, 'missing SHA256SUMS'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                fetch_draft_metadata=valid_draft_meta,
                download_draft=write_missing_sums_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        with self.assertRaisesRegex(ValueError, 'missing release-inputs.json'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                fetch_draft_metadata=valid_draft_meta,
                download_draft=write_missing_inputs_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        with self.assertRaisesRegex(ValueError, 'Latest GitHub Actions run did not pass'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=green_then_red, fetch_run_sdks=matching_sdks,
                fetch_draft_metadata=valid_draft_meta,
                download_draft=write_valid_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        with self.assertRaisesRegex(ValueError, 'consumed mismatched SDK'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=wrong_ci_sdk,
                fetch_draft_metadata=valid_draft_meta,
                download_draft=write_valid_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])

        # Remote draft mutation between verification and promote MUST abort before PATCH!
        mutated_asset_meta = draft_meta_for(
            commits['mimicverse/onboard'],
            release_id=777,
            mutate_second_call=lambda doc: doc['assets'][0].__setitem__('updated_at', '2026-12-12T10:05:00Z'),
        )
        with self.assertRaisesRegex(ValueError, 'changed between verification and promotion'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                fetch_draft_metadata=mutated_asset_meta,
                download_draft=write_valid_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])

        mutated_id_meta = draft_meta_for(
            commits['mimicverse/onboard'],
            release_id=777,
            mutate_second_call=lambda doc: doc.__setitem__('id', 888),
        )
        with self.assertRaisesRegex(ValueError, 'id changed before promotion'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                fetch_draft_metadata=mutated_id_meta,
                download_draft=write_valid_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])

        mutated_commit_meta = draft_meta_for(
            commits['mimicverse/onboard'],
            release_id=777,
            mutate_second_call=lambda doc: doc.__setitem__('target_commitish', '9' * 40),
        )
        with self.assertRaisesRegex(ValueError, 'target_commitish'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                fetch_draft_metadata=mutated_commit_meta,
                download_draft=write_valid_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])

        verify_release_ci.publish_draft_release(
            release_inputs, tag='v0.4.1', release_dir=sdk_dir,
            fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            fetch_draft_metadata=valid_draft_meta,
            download_draft=write_valid_draft, promote=promoted.append,
        )
        self.assertEqual(promoted, [777])

        # fetch_github_run_sdks must select the highest artifact id (newest attempt, not oldest).
        def zip_bytes(line: str) -> bytes:
            buf = io.BytesIO()
            with zipfile.ZipFile(buf, 'w') as zf:
                zf.writestr('consumed-sdk-sha256.txt', line + '\n')
            return buf.getvalue()

        good_line = f"{digests['onboard-hardware-sdk-0.13.0.crate']}  /tmp/onboard-hardware-sdk-0.13.0.crate"
        bad_line = f"{'0' * 64}  /tmp/onboard-hardware-sdk-0.13.0.crate"

        def fake_gh(cmd, **kwargs):
            endpoint = cmd[2]
            if '/artifacts?' in endpoint:
                return json.dumps({
                    'total_count': 2,
                    'artifacts': [
                        {'id': 500, 'name': verify_release_ci.CONSUMED_SDK_ARTIFACT, 'expired': False},
                        {'id': 100, 'name': verify_release_ci.CONSUMED_SDK_ARTIFACT, 'expired': False},
                    ],
                })
            if endpoint.endswith('/500/zip'):
                return zip_bytes(good_line)
            if endpoint.endswith('/100/zip'):
                return zip_bytes(bad_line)
            raise AssertionError(f'unexpected endpoint {endpoint}')

        with patch.object(verify_release_ci.subprocess, 'check_output', side_effect=fake_gh):
            parsed = verify_release_ci.fetch_github_run_sdks('mimicverse/onboard-robot-control', 99)
        self.assertEqual(
            parsed, {'onboard-hardware-sdk-0.13.0.crate': digests['onboard-hardware-sdk-0.13.0.crate']},
        )

        # CLI main() rejects --publish-draft + --allow-candidate and succeeds on valid inputs.
        inputs_file = self.root / 'release-inputs.json'
        inputs_file.write_text(json.dumps(release_inputs), encoding='utf-8')
        stderr_buf = io.StringIO()
        with contextlib.redirect_stderr(stderr_buf):
            self.assertEqual(
                verify_release_ci.main([
                    '--inputs', str(inputs_file), '--sdk-dir', str(sdk_dir),
                    '--allow-candidate', '--publish-draft', 'v0.4.1',
                ]),
                1,
            )
        self.assertIn('--publish-draft cannot be combined with --allow-candidate', stderr_buf.getvalue())
        stdout_buf = io.StringIO()
        with (
            patch.object(verify_release_ci, 'fetch_github_workflow_runs', side_effect=lambda r, w, s, **_: all_green(r, w, s)),
            patch.object(verify_release_ci, 'fetch_github_run_sdks', side_effect=lambda r, i, **_: matching_sdks(r, i)),
            contextlib.redirect_stdout(stdout_buf),
        ):
            self.assertEqual(
                verify_release_ci.main(['--inputs', str(inputs_file), '--sdk-dir', str(sdk_dir)]),
                0,
            )
        self.assertEqual(len(json.loads(stdout_buf.getvalue())['verified']), 3)

    def test_dirty_checkout_is_rejected(self):
        def git(*args):
            return subprocess.check_output(['git', *args], cwd=self.root, text=True)

        git('init', '-q')
        git('-c', 'user.name=Fixture', '-c', 'user.email=fixture@example.test',
            'commit', '--allow-empty', '-m', 'Fixture')
        (self.root / 'untracked').write_text('dirty')
        with patch('build.cargo_manifest.CHECKOUT', self.root):
            with self.assertRaisesRegex(ValueError, 'clean Onboard checkout'):
                release.seal(SimpleNamespace())


class DisclosureProtobufContractTest(unittest.TestCase):
    @staticmethod
    def _varint(val: int) -> bytes:
        out = bytearray()
        while True:
            b = val & 0x7F
            val >>= 7
            if val:
                out.append(b | 0x80)
            else:
                out.append(b)
                return bytes(out)

    @classmethod
    def _f_varint(cls, field_no: int, val: int) -> bytes:
        return cls._varint((field_no << 3) | 0) + cls._varint(val)

    @classmethod
    def _f_fixed64(cls, field_no: int, raw8: bytes) -> bytes:
        return cls._varint((field_no << 3) | 1) + raw8

    @classmethod
    def _f_fixed32(cls, field_no: int, raw4: bytes) -> bytes:
        return cls._varint((field_no << 3) | 5) + raw4

    @classmethod
    def _f_ld(cls, field_no: int, payload: bytes) -> bytes:
        return cls._varint((field_no << 3) | 2) + cls._varint(len(payload)) + payload

    def test_schema_decoder_rejects_unknown_fields_and_wrong_wire_types(self):
        import hashlib
        import importlib.util

        checker_path = Path(__file__).resolve().parents[1] / 'ci' / 'check_disclosure.py'
        spec = importlib.util.spec_from_file_location('check_disclosure', checker_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        def scan(loc: str, data: bytes) -> list[str]:
            scanner = mod.Scanner([])
            scanner.scan_bytes(loc, data)
            return scanner.findings

        tricky_sha = hashlib.sha256(b'{"sample":1033202}').digest()
        cjk_bytes = (chr(0x4E2D) + chr(0x6587)).encode('utf-8')

        # 1. Valid VerificationReport containing real SHA-256 whose prefix looks like protobuf+CJK
        clean_report = (
            self._f_ld(1, tricky_sha)
            + self._f_ld(2, b'simulation')
            + self._f_ld(3, tricky_sha)
            + self._f_varint(4, 1)
            + self._f_varint(5, 2)
        )
        self.assertEqual(scan('a.verification.pb', clean_report), [])

        # 2. Valid LibraryRelease with nested EntryMetadata + form-feed + CJK is caught
        meta_cjk = (
            self._f_ld(1, b'Walk')
            + self._f_ld(2, b'clean\x0c' + cjk_bytes)
            + self._f_ld(3, b'standard')
            + self._f_ld(4, self._f_ld(1, b'onnx') + self._f_ld(2, b'application/octet-stream') + self._f_ld(3, tricky_sha) + self._f_varint(4, 128))
        )
        skill_entry = (
            self._f_ld(1, b'walk')
            + self._f_ld(2, b'walk.v1')
            + self._f_ld(3, tricky_sha)
            + self._f_ld(4, tricky_sha)
            + self._f_ld(5, b'wasm')
            + self._f_ld(6, b'v1')
            + self._f_ld(7, b'device_walk_plan')
            + self._f_ld(8, meta_cjk)
        )
        lib_cjk = (
            self._f_ld(1, b'mimicverse')
            + self._f_ld(2, b'core')
            + self._f_ld(3, b'0.5.0')
            + self._f_ld(5, self._f_ld(1, skill_entry) + self._f_ld(2, tricky_sha) + self._f_ld(3, tricky_sha))
            + self._f_varint(7, 2)
        )
        findings = scan('library.pb', lib_cjk)
        self.assertTrue(any('[cjk-text]' in f for f in findings), findings)

        # 3. Clean LibraryRelease with tricky SHA-256 in every digest slot passes with 0 findings
        clean_meta = self._f_ld(1, b'Walk') + self._f_ld(2, b'Neutral description') + self._f_ld(3, b'standard')
        clean_entry = (
            self._f_ld(1, b'walk')
            + self._f_ld(2, b'walk.v1')
            + self._f_ld(3, tricky_sha)
            + self._f_ld(4, tricky_sha)
            + self._f_ld(5, b'wasm')
            + self._f_ld(6, b'v1')
            + self._f_ld(7, b'device_walk_plan')
            + self._f_ld(8, clean_meta)
        )
        clean_lib = (
            self._f_ld(1, b'mimicverse')
            + self._f_ld(2, b'core')
            + self._f_ld(3, b'0.5.0')
            + self._f_ld(5, self._f_ld(1, clean_entry) + self._f_ld(2, tricky_sha) + self._f_ld(3, tricky_sha))
            + self._f_varint(7, 2)
        )
        self.assertEqual(scan('library.pb', clean_lib), [])

        # 4. Fail-closed checks: unknown .pb, unknown field 99 across wire types 0/1/2/5,
        #    wrong wire types on known string/sha256/varint/nested fields, bad digest len, invalid UTF-8
        unknown_res = scan('unknown.pb', clean_report)
        self.assertTrue(any('[protobuf-unknown-schema]' in f for f in unknown_res), unknown_res)
        bad_reports = [
            clean_report + self._f_varint(99, 1),
            clean_report + self._f_fixed64(99, b'\x00' * 8),
            clean_report + self._f_ld(99, b'x'),
            clean_report + self._f_fixed32(99, b'\x00' * 4),
            self._f_varint(1, 1),                  # sha256 mutated to varint
            self._f_fixed64(2, b'\x00' * 8),       # string mutated to fixed64
            self._f_fixed32(3, b'\x00' * 4),       # sha256 mutated to fixed32
            self._f_ld(4, b'true'),                # bool varint mutated to length-delimited
            self._f_ld(1, tricky_sha[:31]),        # 31-byte digest
            self._f_ld(2, b'\xff\xfe'),            # invalid UTF-8 string
        ]
        for idx, payload in enumerate(bad_reports):
            res = scan('bad.verification.pb', payload)
            self.assertEqual(len(res), 1, f'case {idx}: {res}')
            self.assertIn('[protobuf-schema-error]', res[0], f'case {idx}: {res}')

        # Wrong wire type inside nested EntryMetadata message fails closed
        bad_nested_lib = (
            clean_lib
            + self._f_ld(5, self._f_ld(1, self._f_ld(8, self._f_fixed32(1, b'\x00' * 4))))
        )
        res_nested = scan('library.pb', bad_nested_lib)
        self.assertEqual(len(res_nested), 1, res_nested)
        self.assertIn('[protobuf-schema-error]', res_nested[0], res_nested)

        # 5. 10th-byte uint64 varint bounds match prost 0.14.6 across VerificationReport, LibraryRelease & nested SkillContract
        u64_max_bytes = b'\xff' * 9 + b'\x01'
        self.assertEqual(
            scan('max.verification.pb', clean_report + self._varint((4 << 3) | 0) + u64_max_bytes),
            [],
        )
        self.assertEqual(
            scan('library.pb', clean_lib + self._f_ld(4, self._varint((7 << 3) | 0) + u64_max_bytes)),
            [],
        )
        for bad_varint in (
            b'\x80' * 9 + b'\x02',   # 10th byte overflow (0x02)
            b'\xff' * 9 + b'\x02',   # 10th byte overflow (0x02 after 0xff)
            b'\x80' * 10 + b'\x00',  # 11-byte overlong varint
        ):
            r_rep = scan('overflow.verification.pb', clean_report + self._varint((4 << 3) | 0) + bad_varint)
            self.assertEqual(len(r_rep), 1, r_rep)
            self.assertIn('[protobuf-schema-error]', r_rep[0], r_rep)
            r_lib = scan('library.pb', clean_lib + self._varint((7 << 3) | 0) + bad_varint)
            self.assertEqual(len(r_lib), 1, r_lib)
            self.assertIn('[protobuf-schema-error]', r_lib[0], r_lib)
            r_nested = scan('library.pb', clean_lib + self._f_ld(4, self._varint((7 << 3) | 0) + bad_varint))
            self.assertEqual(len(r_nested), 1, r_nested)
            self.assertIn('[protobuf-schema-error]', r_nested[0], r_nested)

        # 6. ONNX recursive schema traversal catches TensorProto.metadata_props, external_data,
        #    ValueInfoProto.metadata_props, and nested AttributeProto.t while ignoring raw numeric weights.
        home_prefix = b'/' + b'home/'
        users_prefix = b'/' + b'Users/'
        kv_meta = self._f_ld(1, b'provenance') + self._f_ld(2, home_prefix + b'alice/secret-train.pt')
        kv_ext = self._f_ld(1, b'location') + self._f_ld(2, users_prefix + b'bob/weights.bin')
        tensor_proto = (
            self._varint((2 << 3) | 0)
            + self._varint(1)  # TensorProto.FLOAT
            + self._f_ld(8, b'layer0.weight')
            + self._f_ld(9, home_prefix + b'ignored/raw_weight_bytes')
            + self._f_ld(16, kv_meta)
        )
        tensor_ext = (
            self._varint((2 << 3) | 0)
            + self._varint(1)
            + self._f_ld(8, b'layer1.weight')
            + self._f_ld(13, kv_ext)
        )
        attr_tensor = self._f_ld(1, b'const_val') + self._f_ld(5, tensor_ext)
        attr_ints = self._f_ld(1, b'dims') + self._varint((8 << 3) | 0) + self._varint(42)
        attr_strings = self._f_ld(1, b'tags') + self._f_ld(9, home_prefix + b'dave/attr-str-leak')
        node_proto = (
            self._f_ld(3, b'Const_0')
            + self._f_ld(4, b'Constant')
            + self._f_ld(5, attr_tensor)
            + self._f_ld(5, attr_ints)
            + self._f_ld(5, attr_strings)
        )
        vi_proto = self._f_ld(1, b'obs') + self._f_ld(
            4, self._f_ld(1, b'note') + self._f_ld(2, b'leaked_' + home_prefix + b'carol/work')
        )
        graph_proto = (
            self._f_ld(1, node_proto)
            + self._f_ld(2, b'main')
            + self._f_ld(5, tensor_proto)
            + self._f_ld(11, vi_proto)
        )
        model_proto = self._f_ld(7, graph_proto)
        onnx_hits = scan('synthetic.onnx', model_proto)
        self.assertTrue(any('alice' in h for h in onnx_hits), onnx_hits)
        self.assertTrue(any('bob' in h for h in onnx_hits), onnx_hits)
        self.assertTrue(any('carol' in h for h in onnx_hits), onnx_hits)
        self.assertTrue(any('dave' in h for h in onnx_hits), onnx_hits)
        self.assertFalse(any('ignored' in h for h in onnx_hits), onnx_hits)
        self.assertFalse(any('[onnx-schema-error]' in h for h in onnx_hits), onnx_hits)

        # Unknown ONNX length-delimited field fails closed with [onnx-schema-error].
        bad_onnx = scan('bad.onnx', model_proto + self._f_ld(99, b'unexpected'))
        self.assertTrue(any('[onnx-schema-error]' in h for h in bad_onnx), bad_onnx)

    def test_rebuild_from_release_offline_preflight_fails_without_network_fallback(self):
        import sys
        script = Path(__file__).resolve().parents[1] / 'build/rebuild_from_release.py'
        with TemporaryDirectory() as tmp:
            assets = Path(tmp) / 'assets'
            assets.mkdir()
            (assets / 'onboard-robot-control-sdk-0.3.0.crate').write_bytes(b'stub')
            (assets / 'release-inputs.json').write_text(json.dumps({
                'publication': {'tag': 'v0.5.0', 'runtime': {'name': 'onboard-v0.5.0-linux-x86_64.tar.gz', 'sha256': '0' * 64}},
                'assets': {'assembly-inputs.tar.gz': {'sha256': '1' * 64}},
                'source_revisions': {
                    'mimicverse/onboard-robot-control': {'commit': 'a' * 40},
                    'mimicverse/onboard-skill-execution': {'commit': 'b' * 40},
                    'mimicverse/onboard': {'commit': 'c' * 40},
                },
                'inference_runtime_members': {'ort.so': {'sha256': 'd' * 64}},
            }), encoding='utf-8')
            proc = subprocess.run(
                [sys.executable, '-B', str(script), '--assets-dir', str(assets), '--offline'],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn('Offline preflight failed', proc.stderr)
            self.assertIn('assembly-inputs.tar.gz', proc.stderr)
            self.assertIn('--sources-dir', proc.stderr)
            self.assertIn('--wheelhouse', proc.stderr)
            self.assertIn('--ort-wheel or --ort-members-dir', proc.stderr)

    def test_rebuild_from_release_offline_overrides_fetch_env_and_checks_locked_deps(self):
        import os
        import sys
        import build.archives as archives_mod

        # 1. archives.public_archive refuses fetch whenever CARGO_NET_OFFLINE=true even if CARGO_ARCHIVES_FETCH=1.
        with TemporaryDirectory() as tmp:
            prev_home = os.environ.get('CARGO_HOME')
            prev_fetch = os.environ.get('CARGO_ARCHIVES_FETCH')
            prev_offline = os.environ.get('CARGO_NET_OFFLINE')
            try:
                os.environ['CARGO_HOME'] = tmp
                os.environ['CARGO_ARCHIVES_FETCH'] = '1'
                os.environ['CARGO_NET_OFFLINE'] = 'true'
                with self.assertRaisesRegex(ValueError, 'Missing locked public Cargo archive'):
                    archives_mod.public_archive('demo', 'demo-1.0.0.crate', '0' * 64, Path(tmp))
            finally:
                for k, v in (
                    ('CARGO_HOME', prev_home),
                    ('CARGO_ARCHIVES_FETCH', prev_fetch),
                    ('CARGO_NET_OFFLINE', prev_offline),
                ):
                    if v is None:
                        os.environ.pop(k, None)
                    else:
                        os.environ[k] = v

        # 2. preflight_offline checks exact locked wheels and locked crates even when dummy .whl/.crate exist.
        script = Path(__file__).resolve().parents[1] / 'build/rebuild_from_release.py'
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            sources = root / 'sources'
            assets = root / 'assets'
            wheels = root / 'wheels'
            ort_dir = root / 'ort'
            cargo_home = root / 'cargo'
            for d in (sources, assets, wheels, ort_dir, cargo_home / 'registry/cache/index.crates.io-stub'):
                d.mkdir(parents=True)

            # Create tiny git repos containing locked requirements.txt and Cargo.lock.
            commits = {}
            for repo_name, files in (
                (
                    'onboard-robot-control',
                    {
                        'simulation/mujoco/requirements-linux-x86_64-cp312.txt': (
                            'numpy==2.0.0 \\\n    --hash=sha256:' + 'a' * 64 + '\n'
                        ),
                        'Cargo.lock': (
                            '[[package]]\nname = "missing-locked-crate"\nversion = "0.1.2"\n'
                            'source = "registry+https://github.com/rust-lang/crates.io-index"\n'
                            'checksum = "' + 'b' * 64 + '"\n'
                        ),
                    },
                ),
                ('onboard-skill-execution', {'Cargo.lock': 'version = 4\n'}),
                ('onboard', {'apps/operator-console/Cargo.lock': 'version = 4\n'}),
            ):
                rdir = sources / repo_name
                rdir.mkdir()
                subprocess.run(['git', 'init', '-q'], cwd=rdir, check=True)
                for rel, content in files.items():
                    p = rdir / rel
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_text(content, encoding='utf-8')
                subprocess.run(['git', 'add', '.'], cwd=rdir, check=True)
                subprocess.run(
                    ['git', '-c', 'user.name=Test', '-c', 'user.email=t@example.com', 'commit', '-q', '-m', 'init'],
                    cwd=rdir,
                    check=True,
                )
                commits[repo_name] = subprocess.check_output(
                    ['git', 'rev-parse', 'HEAD'], cwd=rdir, text=True
                ).strip()

            # Populate dummy wheel and dummy crate that do NOT satisfy the locked requirements.
            (wheels / 'dummy-0.0.1-py3-none-any.whl').write_bytes(b'not-numpy')
            (cargo_home / 'registry/cache/index.crates.io-stub/other-1.0.0.crate').write_bytes(b'other')
            (ort_dir / 'ort.so').write_bytes(b'ort')
            ort_sha = hashlib.sha256(b'ort').hexdigest()
            (assets / 'onboard-robot-control-sdk-0.3.0.crate').write_bytes(b'sdk')
            (assets / 'release-inputs.json').write_text(
                json.dumps(
                    {
                        'publication': {
                            'tag': 'v0.5.0',
                            'runtime': {'name': 'onboard-v0.5.0-linux-x86_64.tar.gz', 'sha256': '0' * 64},
                        },
                        'assets': {},
                        'source_revisions': {
                            f'mimicverse/{k}': {'commit': v} for k, v in commits.items()
                        },
                        'runtime_wheels': {
                            'numpy-2.0.0-cp312-cp312-manylinux_2_28_x86_64.whl': 'a' * 64,
                        },
                        'inference_runtime_members': {'ort.so': {'sha256': ort_sha}},
                    }
                ),
                encoding='utf-8',
            )
            env = dict(os.environ)
            env['CARGO_HOME'] = str(cargo_home)
            env['CARGO_ARCHIVES_FETCH'] = '1'  # Inherited fetch flag MUST be overridden by --offline!
            proc = subprocess.run(
                [
                    sys.executable,
                    '-B',
                    str(script),
                    '--assets-dir',
                    str(assets),
                    '--sources-dir',
                    str(sources),
                    '--wheelhouse',
                    str(wheels),
                    '--ort-members-dir',
                    str(ort_dir),
                    '--offline',
                ],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn('locked wheel numpy==2.0.0', proc.stderr)
            self.assertIn('locked Cargo crate missing-locked-crate-0.1.2.crate', proc.stderr)

    def test_preflight_offline_validates_wheel_filename_and_selects_verified_duplicate_crate(self):
        import build.rebuild_from_release as rebuild_mod

        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            sources = root / 'sources'
            assets = root / 'assets'
            wheels = root / 'wheels'
            ort_dir = root / 'ort'
            cargo_home = root / 'cargo'
            cache_bad = cargo_home / 'registry/cache/aaa-corrupt'
            cache_good = cargo_home / 'registry/cache/zzz-valid'
            for d in (sources, assets, wheels, ort_dir, cache_bad, cache_good):
                d.mkdir(parents=True)

            whl_bytes = b'exact-wheel-payload'
            whl_sha = hashlib.sha256(whl_bytes).hexdigest()
            crate_bytes = b'exact-crate-payload'
            crate_sha = hashlib.sha256(crate_bytes).hexdigest()
            ort_bytes = b'ort-so-payload'
            ort_sha = hashlib.sha256(ort_bytes).hexdigest()
            (ort_dir / 'ort.so').write_bytes(ort_bytes)

            commits = {}
            for repo_name, files in (
                (
                    'onboard-robot-control',
                    {
                        'simulation/mujoco/requirements-linux-x86_64-cp312.txt': (
                            f'numpy==2.0.0 \\\n    --hash=sha256:{whl_sha}\n'
                        ),
                        'Cargo.lock': (
                            '[[package]]\nname = "demo-crate"\nversion = "1.2.3"\n'
                            'source = "registry+https://github.com/rust-lang/crates.io-index"\n'
                            f'checksum = "{crate_sha}"\n'
                        ),
                    },
                ),
                ('onboard-skill-execution', {'Cargo.lock': 'version = 4\n'}),
                ('onboard', {'apps/operator-console/Cargo.lock': 'version = 4\n'}),
            ):
                rdir = sources / repo_name
                rdir.mkdir()
                subprocess.run(['git', 'init', '-q'], cwd=rdir, check=True)
                for rel, content in files.items():
                    p = rdir / rel
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_text(content, encoding='utf-8')
                subprocess.run(['git', 'add', '.'], cwd=rdir, check=True)
                subprocess.run(
                    ['git', '-c', 'user.name=Test', '-c', 'user.email=t@example.com', 'commit', '-q', '-m', 'init'],
                    cwd=rdir,
                    check=True,
                )
                commits[repo_name] = subprocess.check_output(
                    ['git', 'rev-parse', 'HEAD'], cwd=rdir, text=True
                ).strip()

            locked_whl_name = 'numpy-2.0.0-cp312-cp312-manylinux_2_28_x86_64.whl'
            ri = {
                'assets': {},
                'runtime_wheels': {locked_whl_name: whl_sha},
                'inference_runtime_members': {'ort.so': {'sha256': ort_sha}},
            }
            source_map = {f'mimicverse/{k}': {'commit': v} for k, v in commits.items()}
            env = {'CARGO_HOME': str(cargo_home)}

            # Duplicate crate: alphabetically first cache dir is corrupt, second is valid.
            (cache_bad / 'demo-crate-1.2.3.crate').write_bytes(b'corrupted-crate-bytes')
            good_crate = cache_good / 'demo-crate-1.2.3.crate'
            good_crate.write_bytes(crate_bytes)

            # Counterexample 1a: matching SHA-256 wheel with invalid PEP 427 filename MUST fail preflight!
            bad_whl = wheels / 'renamed_bad.whl'
            bad_whl.write_bytes(whl_bytes)
            with self.assertRaises(SystemExit) as ctx:
                rebuild_mod.preflight_offline(assets, ri, source_map, sources, wheels, None, ort_dir, env)
            self.assertIn(f'locked wheel {locked_whl_name}', str(ctx.exception))
            bad_whl.unlink()

            # Counterexample 1b: valid PEP 427 wheel with WRONG Python/ABI tag (cp311 instead of locked cp312)
            # and identical SHA-256 MUST fail preflight when locked filename is absent!
            wrong_abi_whl = wheels / 'numpy-2.0.0-cp311-cp311-manylinux_2_28_x86_64.whl'
            wrong_abi_whl.write_bytes(whl_bytes)
            with self.assertRaises(SystemExit) as ctx:
                rebuild_mod.preflight_offline(assets, ri, source_map, sources, wheels, None, ort_dir, env)
            self.assertIn(f'locked wheel {locked_whl_name}', str(ctx.exception))

            # Positive case + Counterexample 2: even when alphabetically earlier wrong-ABI cp311 alias
            # sits alongside the exact locked cp312 wheel, preflight ignores the cp311 alias and selects
            # ONLY the exact locked cp312 filename and verified duplicate crate from cache_good.
            good_whl = wheels / locked_whl_name
            good_whl.write_bytes(whl_bytes)
            resolved = rebuild_mod.preflight_offline(
                assets, ri, source_map, sources, wheels, None, ort_dir, env
            )
            self.assertEqual(resolved.wheels[locked_whl_name], good_whl)
            self.assertEqual(resolved.crates['demo-crate-1.2.3.crate'], good_crate)


if __name__ == '__main__':
    unittest.main()
