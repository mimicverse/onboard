# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

import contextlib
import gzip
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
        sdk_dir = self.root / 'sdks'
        sdk_dir.mkdir()
        sdk_names = (
            'onboard-hardware-sdk-0.12.2.crate',
            'onboard-robot-control-sdk-0.2.0.crate',
            'onboard-skill-execution-sdk-0.1.1.crate',
            'onboard-task-api-0.1.1.crate',
        )
        assets = {}
        digests = {}
        for name in sdk_names:
            payload = f'crate:{name}'.encode()
            (sdk_dir / name).write_bytes(payload)
            digests[name] = release.digest(payload)
            assets[name] = {'bytes': len(payload), 'sha256': digests[name]}
        runtime_bytes = b'runtime-tarball'
        (sdk_dir / 'onboard-v0.4.1-linux-x86_64.tar.gz').write_bytes(runtime_bytes)

        release_inputs = {
            'handoff_state': 'protected-main',
            'source_revisions': {repo: {'commit': sha} for repo, sha in commits.items()},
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

        def all_green(repo, workflow, sha):
            return [{'id': 99, 'run_attempt': 1, 'head_sha': sha, 'event': 'push', 'head_branch': 'main',
                     'status': 'completed', 'conclusion': 'success', 'html_url': f'https://example/{repo}'}]

        expected_by_repo = {
            'mimicverse/onboard-robot-control': {
                'onboard-hardware-sdk-0.12.2.crate': digests['onboard-hardware-sdk-0.12.2.crate'],
            },
            'mimicverse/onboard-skill-execution': {
                'onboard-robot-control-sdk-0.2.0.crate': digests['onboard-robot-control-sdk-0.2.0.crate'],
            },
            'mimicverse/onboard': dict(digests),
        }

        def matching_sdks(repo, run_id):
            return dict(expected_by_repo[repo])

        verified = verify_release_ci.verify_release_gate(
            release_inputs, sdk_dir=sdk_dir, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
        )
        self.assertEqual(len(verified), 3)

        # Protected-main must reject pull_request or non-main branch runs.
        def pr_only(repo, workflow, sha):
            return [{'id': 99, 'run_attempt': 1, 'head_sha': sha, 'event': 'pull_request', 'head_branch': 'feat',
                     'status': 'completed', 'conclusion': 'success'}]

        with self.assertRaisesRegex(ValueError, 'No GitHub Actions main push run'):
            verify_release_ci.verify_release_gate(
                release_inputs, sdk_dir=sdk_dir, fetch_runs=pr_only, fetch_run_sdks=matching_sdks,
            )

        # Candidate uses source_candidates (not source_revisions); mismatched keys are rejected.
        candidate_inputs = {
            'handoff_state': 'candidate',
            'source_candidates': {repo: {'commit': sha} for repo, sha in commits.items()},
            'assets': assets,
        }
        with self.assertRaisesRegex(ValueError, 'Unsupported handoff_state'):
            verify_release_ci.verify_release_gate(
                candidate_inputs, sdk_dir=sdk_dir, fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            )
        self.assertEqual(
            len(verify_release_ci.verify_release_gate(
                candidate_inputs, sdk_dir=sdk_dir, allow_candidate=True,
                fetch_runs=pr_only, fetch_run_sdks=matching_sdks,
            )),
            3,
        )
        mismatched_candidate = candidate_inputs | {'source_revisions': release_inputs['source_revisions']}
        with self.assertRaisesRegex(ValueError, 'must not contain'):
            verify_release_ci.verify_release_gate(
                mismatched_candidate, sdk_dir=sdk_dir, allow_candidate=True,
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
            return expected_by_repo[repo] | {'onboard-hardware-sdk-0.12.2.crate': '0' * 64}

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

        # Publish entrypoint downloads and verifies the actual draft assets and SHA256SUMS before promoting.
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

        promoted: list[str] = []
        with self.assertRaisesRegex(ValueError, 'Archive size mismatch'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                download_draft=write_tampered_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        with self.assertRaisesRegex(ValueError, 'missing SHA256SUMS'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=matching_sdks,
                download_draft=write_missing_sums_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        with self.assertRaisesRegex(ValueError, 'Latest GitHub Actions run did not pass'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=green_then_red, fetch_run_sdks=matching_sdks,
                download_draft=write_valid_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        with self.assertRaisesRegex(ValueError, 'consumed mismatched SDK'):
            verify_release_ci.publish_draft_release(
                release_inputs, tag='v0.4.1', release_dir=sdk_dir,
                fetch_runs=all_green, fetch_run_sdks=wrong_ci_sdk,
                download_draft=write_valid_draft, promote=promoted.append,
            )
        self.assertEqual(promoted, [])
        verify_release_ci.publish_draft_release(
            release_inputs, tag='v0.4.1', release_dir=sdk_dir,
            fetch_runs=all_green, fetch_run_sdks=matching_sdks,
            download_draft=write_valid_draft, promote=promoted.append,
        )
        self.assertEqual(promoted, ['v0.4.1'])

        # fetch_github_run_sdks must select the highest artifact id (newest attempt, not oldest).
        def zip_bytes(line: str) -> bytes:
            buf = io.BytesIO()
            with zipfile.ZipFile(buf, 'w') as zf:
                zf.writestr('consumed-sdk-sha256.txt', line + '\n')
            return buf.getvalue()

        good_line = f"{digests['onboard-hardware-sdk-0.12.2.crate']}  /tmp/onboard-hardware-sdk-0.12.2.crate"
        bad_line = f"{'0' * 64}  /tmp/onboard-hardware-sdk-0.12.2.crate"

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
            parsed, {'onboard-hardware-sdk-0.12.2.crate': digests['onboard-hardware-sdk-0.12.2.crate']},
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


if __name__ == '__main__':
    unittest.main()
