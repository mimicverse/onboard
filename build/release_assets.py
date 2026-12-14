# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Project Description assets and seal a verified Onboard Linux simulation release."""

import argparse
import io
import json
import posixpath
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import xml.etree.ElementTree as ET
from xml.parsers import expat

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build.cargo_manifest import checkout_identity
from build.integrity import (
    ELF_MACHINE_X86_64,
    format_sha256sums,
    hex_digest,
    parse_sha256sums,
    require_elf64,
    sha256_bytes as digest,
    sha256_file,
)
from build.locked_json import json_object
from build.motion_profile import resolve_motion_methods
from simulation.camera_supply import CAMERA_BUILD_RECORD, CAMERA_EXECUTABLE, read_camera_build
from simulation.control_supply import BYTECODE_HEADER, CONTROL_REPOSITORY, read_control_build
from simulation.profiles import require_deployment_voice

XML_ROOTS = {'urdf/robot.urdf': ('robot', 'name'), 'mjcf/robot.xml': ('mujoco', 'model')}
SCHEMA = 'onboard.description-runtime/v1'
MESH_PATH = re.compile(r'(?:meshes/visual/[A-Za-z0-9_.-]+\.stl|mjcf/collision/[A-Za-z0-9_.-]+\.obj)')
LINUX_SIMULATION_TARGET = 'linux-x86_64'
SKILL_REPOSITORY = 'mimicverse/onboard-skill-execution'
EXCLUDED_EXAMPLES = {'uv.lock', 'evaluation.toml', 'input-lock.toml', 'flat_walk.toml'}
TAG = re.compile(rb"<[\w:.-]+(?P<attributes>(?:[^>\"']|\"[^\"]*\"|'[^']*')*)>")
ATTRIBUTE = re.compile(rb"([\w:.-]+)\s*=\s*([\"'])(.*?)\2", re.DOTALL)


def encoded(value):
    return (json.dumps(value, indent=2, sort_keys=True) + '\n').encode()


def linux_release_names(version):
    if not re.fullmatch(
        r'[0-9]+(?:\.[0-9]+)+(?:-[0-9A-Za-z-]+(?:\.[0-9A-Za-z-]+)*)?'
        r'(?:\+[0-9A-Za-z-]+(?:\.[0-9A-Za-z-]+)*)?',
        version,
    ):
        raise ValueError('Invalid release version; use a version such as 1.2.3 without the v prefix')
    tag = f'v{version}'
    return {
        'release_version': version,
        'tag': tag,
        'title': f'Onboard {tag}',
        'platform': LINUX_SIMULATION_TARGET,
        'archive': f'onboard-{tag}-{LINUX_SIMULATION_TARGET}.tar.gz',
    }


def require(condition, message):
    if not condition:
        raise ValueError(message)


def source_identity(commit, tree):
    require(all(hex_digest(value, 40) for value in (commit, tree)), 'Expected an exact Git commit and tree')
    return {'commit': commit, 'tree': tree}


def scene_matches_description(description, source, manifest_sha256):
    if (
        not isinstance(source, dict)
        or not isinstance(description, dict)
        or description.get('manifest_sha256') != manifest_sha256
    ):
        return False
    pins = source.get('packages')
    return (
        set(source) == {'packages'}
        and isinstance(pins, dict)
        and set(pins) == {'urdf', 'mjcf'}
        and all(hex_digest(pin, 64) for pin in pins.values())
        and set(description) == {'manifest_sha256', 'packages'}
        and description['packages'] == pins
    )


def relative_path(name):
    require(isinstance(name, str) and bool(name) and '\\' not in name, 'Invalid relative path')
    path = PurePosixPath(name)
    require(
        bool(path.parts) and not path.is_absolute() and '..' not in path.parts and path.as_posix() == name,
        f'Invalid relative path: {name}',
    )
    return path


def confined_file(root, name):
    require(not root.is_symlink(), f'Input root is a symlink: {root}')
    base = root.resolve(strict=True)
    path = base
    for part in relative_path(name).parts:
        path /= part
        require(not path.is_symlink(), f'Input path component is a symlink: {name}')
    require(
        path.is_file() and path.resolve(strict=True).is_relative_to(base),
        f'Expected a regular file inside the input root: {name}',
    )
    return path


def read_approved(path, expected, label):
    data = confined_file(path.parent, path.name).read_bytes()
    require(digest(data) == expected, f'{label} SHA-256 differs')
    return data


def neutral_root(data, tag, attribute):
    parser = expat.ParserCreate()
    location = []

    def record_start(name, attributes):
        if location:
            return
        if name != tag or attribute not in attributes:
            raise ValueError(f'Expected the {tag} root identity {attribute}')
        location.append(parser.CurrentByteIndex)

    parser.StartElementHandler = record_start
    parser.Parse(data, True)
    root = TAG.match(data, location[0])
    if root is None:
        raise ValueError(f'Cannot locate the {tag} root attributes')
    offset = root.start('attributes')
    for match in ATTRIBUTE.finditer(root.group('attributes')):
        if match[1] != attribute.encode():
            continue
        start, end = (offset + point for point in match.span(3))
        neutral = data[:start] + b'robot' + data[end:]
        if ET.fromstring(neutral).get(attribute) != 'robot':
            raise ValueError(f'Invalid neutral identity for {tag}')
        return neutral
    raise ValueError(f'Cannot locate the {tag} root identity {attribute}')


def runtime_geometry(roots):
    paths = set(XML_ROOTS)
    for path, tag, attribute in (('urdf/robot.urdf', 'robot', 'filename'), ('mjcf/robot.xml', 'mujoco', 'file')):
        root = ET.fromstring(roots[path])
        require(root.tag == tag, f'Invalid Description root: {path}')
        for element in root.iter():
            require(
                element.tag != 'include'
                and not (
                    element.tag == 'compiler'
                    and {'assetdir', 'meshdir', 'texturedir', 'strippath'} & element.attrib.keys()
                ),
                f'Unsupported external asset resolution: {path}',
            )
            if element.tag != 'mesh':
                require(not {'file', 'filename'} & element.attrib.keys(), f'Unsupported external asset: {path}')
                continue
            if attribute in element.attrib:
                reference = element.attrib[attribute]
                require(not reference.startswith('/') and '\\' not in reference, f'Invalid mesh reference: {reference}')
                name = posixpath.normpath(posixpath.join(posixpath.dirname(path), reference))
                require(MESH_PATH.fullmatch(name), f'Mesh falls outside the Description runtime closure: {name}')
                paths.add(name)
    require(len(paths) > len(XML_ROOTS), 'Description runtime inventory has no meshes')
    return paths


def manifest_inventory(manifest):
    require(isinstance(manifest['files'], list), 'Expected a Description file list')
    inventory = {}
    for row in manifest['files']:
        require(isinstance(row, dict), 'Expected a Description file record')
        name = row['path']
        relative_path(name)
        require(name not in inventory, f'Duplicate Description path: {name}')
        require(
            hex_digest(row['sha256'], 64) and type(row['bytes']) is int and row['bytes'] >= 0,
            f'Invalid Description file record: {name}',
        )
        inventory[name] = row
    return inventory


def check_archive(archive):
    seen = set()
    for entry in archive.getmembers():
        relative_path(entry.name)
        require(entry.name not in seen, f'Duplicate archive member: {entry.name}')
        require(entry.isdir() or entry.isfile(), f'Unsupported archive member type: {entry.name}')
        seen.add(entry.name)


def member(archive, name):
    item = archive.getmember(name)
    require(item.isfile(), f'Expected a regular archive member: {name}')
    with archive.extractfile(item) as stream:
        return stream.read()


def require_elf(archive, name, machine):
    item = archive.getmember(name)
    require(item.isfile(), f'Expected an executable file: {name}')
    with archive.extractfile(item) as stream:
        header = stream.read(20)
    require_elf64(header, machine, name)


def skill_ids(entries):
    require(isinstance(entries, list), 'Expected a Skill entry list')
    ids = set()
    for entry in entries:
        require(
            isinstance(entry, dict)
            and isinstance(entry.get('id'), str)
            and re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._-]*', entry['id']),
            'Invalid Skill entry ID',
        )
        identifier = entry['id']
        require(identifier not in ids, f'Duplicate Skill entry ID: {identifier}')
        ids.add(identifier)
    return ids


def file_record(path):
    return {'path': path.name, 'sha256': sha256_file(path)}


def write_projection(output, normalized, source, transforms):
    records = [{'path': path, 'bytes': len(data), 'sha256': digest(data)} for path, data in normalized.items()]
    manifest = {
        'schema': SCHEMA,
        'purpose': 'runtime_geometry',
        'source': source,
        'transform': {'schema': SCHEMA, 'xml_roots': sorted(transforms, key=lambda row: row['path'])},
        'files': sorted(records, key=lambda row: row['path']),
    }
    if output.exists() or output.is_symlink():
        raise FileExistsError(output)
    with tempfile.TemporaryDirectory(prefix='onboard-description-', dir=output.parent) as temporary:
        target = Path(temporary) / 'runtime'
        target.mkdir()
        for name, data in normalized.items():
            path = target / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        (target / 'manifest.json').write_bytes(encoded(manifest))
        target.rename(output)
    return digest(encoded(manifest))


def project_model_packages(args):
    """Reconstruct Linux runtime geometry from the two independently distributed model archives."""
    packages = {'urdf': args.urdf_sha256, 'mjcf': args.mjcf_sha256}
    geometry = {}
    transforms = []
    revisions = set()
    for xml_path, (tag, identity_attr) in XML_ROOTS.items():
        kind, filename = xml_path.split('/')
        archive_bytes = read_approved(getattr(args, kind), packages[kind], f'{kind.upper()} archive')
        with tarfile.open(fileobj=io.BytesIO(archive_bytes), mode='r:gz') as archive:
            check_archive(archive)
            roots = {PurePosixPath(m.name).parts[0] for m in archive.getmembers()}
            require(len(roots) == 1, f'Expected one root directory in the {kind.upper()} archive')
            prefix = roots.pop() + '/'
            notice = member(archive, prefix + 'NOTICE.txt').splitlines()
            require(
                notice
                and sum(line.lstrip().startswith(b'Revision:') for line in notice) == 1
                and re.fullmatch(rb'Revision: [0-9a-f]{40}', notice[-1]),
                f'Expected one final full Revision in {kind.upper()} NOTICE.txt',
            )
            revisions.add(notice[-1])

            xml = member(archive, prefix + filename)
            root = ET.fromstring(neutral_root(xml, tag, identity_attr))
            attr = 'filename' if kind == 'urdf' else 'file'
            mesh_paths = set()
            for mesh in root.iter('mesh'):
                if attr not in mesh.attrib:
                    continue
                name = mesh.attrib[attr]
                runtime_path = name
                if name.startswith('meshes/collision/'):
                    runtime_path = 'mjcf/' + name.removeprefix('meshes/')
                require(
                    name.startswith('meshes/') and MESH_PATH.fullmatch(runtime_path),
                    f'Unsupported standalone model mesh path: {name}',
                )
                if name not in mesh_paths:
                    data = member(archive, prefix + name)
                    require(
                        geometry.setdefault(runtime_path, data) == data,
                        f'Model archives disagree on shared mesh: {runtime_path}',
                    )
                    mesh_paths.add(name)
                mesh.set(attr, posixpath.relpath(runtime_path, kind))
            geometry[xml_path] = ET.tostring(root, encoding='utf-8', xml_declaration=True) + b'\n'
            transforms.append({
                'path': xml_path,
                'root': tag,
                'attribute': identity_attr,
                'input_sha256': digest(xml),
                'output_sha256': digest(geometry[xml_path]),
            })

    require(len(revisions) == 1, 'Model archives have different revisions')
    require(runtime_geometry(geometry) == geometry.keys(), 'Projected mesh inventory differs from the XML references')
    return write_projection(args.output, geometry, {'packages': packages}, transforms)


def read_description_projection(directory, expected):
    projection_bytes = read_approved(directory / 'manifest.json', expected, 'Description projection manifest')
    projection = json_object(projection_bytes)
    require(
        projection['schema'] == SCHEMA and projection['purpose'] == 'runtime_geometry',
        'Unsupported Description runtime projection',
    )
    records = manifest_inventory(projection)
    roots = {path: confined_file(directory, path).read_bytes() for path in XML_ROOTS}
    require(
        records.keys() == runtime_geometry(roots),
        'Description projection inventory differs from its XML mesh closure',
    )
    geometry = {}
    for path, row in records.items():
        source = confined_file(directory, path)
        require(
            source.stat().st_size == row['bytes'] and sha256_file(source) == row['sha256'],
            f'Description projection file differs: {path}',
        )
        geometry[path] = row['sha256']
    for path, (tag, identity_attr) in XML_ROOTS.items():
        root = ET.fromstring(roots[path])
        require(
            root.tag == tag and root.get(identity_attr) == 'robot',
            f'Description root identity is not neutral: {path}',
        )
    return projection_bytes, geometry


def verify_native_inputs(native, prefix, manifest, materials_bytes, expected, control_sdk):
    require(
        digest(materials_bytes) == expected == manifest['materials_sha256'],
        'Simulation approved materials SHA-256 differs',
    )
    materials = json_object(materials_bytes)
    native_artifacts = manifest['executables']
    require(
        materials.keys() == {'schema_version', 'profile_sha256', 'executables'}
        and type(materials['schema_version']) is int
        and materials['schema_version'] == 1
        and manifest['source_profile_sha256'] == materials['profile_sha256']
        and {
            name: {key: value for key, value in record.items() if key != 'path'}
            for name, record in native_artifacts.items()
        }
        == materials['executables'],
        'Simulation release differs from the approved materials',
    )
    build = read_control_build(member(native, prefix + 'bin/build.json'), native_artifacts['control'])
    selected_sdk = build['archives']['onboard-robot-control-sdk']
    require(
        selected_sdk.get('repository') == CONTROL_REPOSITORY
        and all(selected_sdk[key] == control_sdk[key] for key in ('source_commit', 'sha256')),
        'Simulation Control SDK differs from the approved Skill handoff',
    )
    files = build['runtime_files']
    require(
        {
            item.name
            for item in native.getmembers()
            if item.isfile() and item.name.startswith(prefix + 'simulation/mujoco/')
        }
        == {prefix + name for name in files},
        'Simulation Control runtime inventory differs',
    )
    for path, pin in files.items():
        data = member(native, prefix + path)
        require(digest(data) == pin, f'Simulation Control runtime file differs: {path}')
        if path.endswith('.pyc'):
            require(data.startswith(BYTECODE_HEADER), f'Simulation Control bytecode header differs: {path}')
    if camera := native_artifacts.get('camera_provider'):
        require(camera['path'] == f'bin/{CAMERA_EXECUTABLE}', 'Simulation camera executable path differs')
        onboard = manifest['onboard']
        read_camera_build(
            member(native, prefix + f'bin/{CAMERA_BUILD_RECORD}'),
            camera,
            (onboard['source_commit'], onboard['source_tree']),
        )


def _verify_native_executables(native, prefix, native_manifest, skill_handoff, identity):
    native_artifacts = native_manifest['executables']
    for name, record in native_artifacts.items():
        path = prefix + record['path']
        require_elf(native, path, ELF_MACHINE_X86_64)
        require(digest(member(native, path)) == record['sha256'], f'Native executable SHA-256 differs: {name}')
    skill_exec = native_artifacts['skill']
    expected_skill = skill_handoff['runtime'].get(LINUX_SIMULATION_TARGET)
    require(
        expected_skill is not None
        and skill_exec['sha256'] == expected_skill['sha256']
        and skill_exec['source_commit'] == skill_handoff['source_commit']
        and skill_exec['source_tree'] == skill_handoff['source_tree'],
        'Simulation Skill Runtime differs from the approved Skill handoff',
    )
    for name in ('console', 'realtime_relay'):
        rec = native_artifacts[name]
        require(
            rec['source_commit'] == identity['commit'] and rec['source_tree'] == identity['tree'],
            f'Simulation {name} provenance differs from Onboard checkout',
        )


def _verify_native_scene(native, prefix, native_manifest, projection_bytes, projection, geometry):
    scene_path = prefix + native_manifest['scene']['path']
    scene_bytes = member(native, scene_path)
    require(digest(scene_bytes) == native_manifest['scene']['sha256'], 'Native scene SHA-256 differs')
    scene = json_object(scene_bytes)
    scene_directory = PurePosixPath(scene_path).parent
    require(
        scene_matches_description(scene['source']['description'], projection['source'], digest(projection_bytes)),
        'Native scene provenance differs from the Description projection',
    )
    require(
        member(native, prefix + 'payload/description/manifest.json') == projection_bytes,
        'Native archive lacks the matching Description projection manifest',
    )
    for path, expected in geometry.items():
        require(
            digest(member(native, str(scene_directory / path))) == expected,
            f'Native Description member differs: {path}',
        )


def _verify_native_profile_and_skills(native, prefix, native_manifest, native_files):
    native_profile_bytes = member(native, prefix + 'profile.json')
    require(digest(native_profile_bytes) == native_manifest['profile_sha256'], 'Native Profile SHA-256 differs')
    native_profile = json_object(native_profile_bytes)
    require_deployment_voice(native_profile)
    require(
        isinstance(native_profile.get('payload'), dict)
        and native_profile['payload'].get('directory') == 'payload'
        and 'sha256' not in native_profile['payload'],
        'Native Profile must use payload.directory == "payload" and omit legacy payload.sha256',
    )
    for mode in native_profile['control']['control']['modes']:
        policy = (mode.get('tracking') or {}).get('policy')
        if policy:
            for key in ('model', 'manifest'):
                raw = policy.get(key)
                require(isinstance(raw, str), f'Invalid native policy {key} path: {raw!r}')
                p = PurePosixPath(raw)
                require(not p.is_absolute() and '..' not in p.parts and p.parts[:1] == ('payload',), f'Unsafe native policy {key} path: {raw!r}')
                rel = p.relative_to('payload').as_posix()
                require('payload/' + rel in native_files, f'Missing native policy asset: {rel}')
            if (entry := policy.get('entry')) and isinstance(entry, dict) and 'poses_file' in entry:
                raw = entry['poses_file']
                require(isinstance(raw, str), f'Invalid native entry poses_file path: {raw!r}')
                p = PurePosixPath(raw)
                require(not p.is_absolute() and '..' not in p.parts and p.parts[:1] == ('payload',), f'Unsafe native entry poses_file path: {raw!r}')
                rel = p.relative_to('payload').as_posix()
                require('payload/' + rel in native_files, f'Missing native entry poses asset: {rel}')
            if (transition := policy.get('transition')) and 'reference' in transition:
                raw = transition['reference']
                require(isinstance(raw, str), f'Invalid native transition reference path: {raw!r}')
                p = PurePosixPath(raw)
                require(not p.is_absolute() and '..' not in p.parts and p.parts[:1] == ('payload',), f'Unsafe native transition reference path: {raw!r}')
                rel = p.relative_to('payload').as_posix()
                require('payload/' + rel in native_files, f'Missing native transition reference: {rel}')
    lib_ref = native_profile['skill']['library']
    require(
        native_manifest['skill_library'] == {'path': lib_ref['manifest'], 'sha256': lib_ref['sha256']}
        and digest(member(native, prefix + lib_ref['manifest'])) == lib_ref['sha256'],
        'Native default Skill Library digest differs from release.json',
    )
    selected = resolve_motion_methods(native_profile['motion_actions'], native_profile['skill']['task_methods'])
    entries_by_id = {entry['id']: entry for entry in lib_ref['entries']}
    for item in selected:
        entry = entries_by_id.get(item.step['entry_id'])
        require(entry is not None, f'Missing library entry for selected action: {item.action_id}')
        for key in ('artifact', 'verification', 'evidence'):
            target_path = entry[key]
            require(target_path in native_files, f'Missing {key} member for {item.action_id}: {target_path}')


def _verify_native_checksums(native, prefix, native_files):
    sums = parse_sha256sums(member(native, prefix + 'SHA256SUMS').decode('utf-8'), strict=True)
    require(sums.keys() == native_files - {'SHA256SUMS'}, 'Native SHA256SUMS inventory differs from archive members')
    for rel, expected_digest in sums.items():
        require(digest(member(native, prefix + rel)) == expected_digest, f'Native archive checksum mismatch: {rel}')
    for rel in sorted(native_files):
        if PurePosixPath(rel).match('payload/start-profiles/*/profile.json'):
            start_profile = json_object(member(native, prefix + rel))
            require_deployment_voice(start_profile)
            payload_cfg = start_profile.get('payload')
            if isinstance(payload_cfg, dict):
                require(
                    'sha256' not in payload_cfg,
                    f'Bundled start Profile {rel} must not duplicate payload.sha256',
                )


def publish_stage(stage, output, identity):
    require(source_identity(*checkout_identity()) == identity, 'Onboard checkout changed during sealing')
    if output.exists() or output.is_symlink():
        raise FileExistsError(output)
    stage.rename(output)


def seal(args):
    """Seal a verified standalone Linux x86-64 simulation release archive."""
    identity = source_identity(*checkout_identity())
    projection_bytes, geometry = read_description_projection(args.description, args.description_sha256)
    projection = json_object(projection_bytes)
    names = linux_release_names(args.release_version)
    native_archive = confined_file(args.simulation.parent, args.simulation.name)
    native_digest = sha256_file(native_archive)
    materials_bytes = confined_file(args.simulation_materials.parent, args.simulation_materials.name).read_bytes()
    skill_bytes = read_approved(args.skill_handoff, args.skill_handoff_sha256, 'Skill supplier handoff')
    skill_handoff = json_object(skill_bytes)
    handoff_state = skill_handoff.get('state')
    require(
        handoff_state in {'protected-main', 'candidate'},
        f'Unsupported Skill supplier handoff state: {handoff_state}',
    )
    control_sdk = skill_handoff['robot_control']['sdk']
    require(
        hex_digest(control_sdk.get('source_commit'), 40) and hex_digest(control_sdk.get('sha256'), 64),
        'Skill supplier handoff requires locked Control SDK provenance',
    )

    prefix = 'onboard-simulation/'
    root_dir = prefix.rstrip('/')
    with tarfile.open(native_archive, 'r:gz') as native:
        check_archive(native)
        members = native.getmembers()
        outside = [
            item.name
            for item in members
            if item.name != root_dir and not item.name.startswith(prefix)
        ]
        require(not outside, f'Native archive contains members outside {prefix}: {outside[:5]}')
        for item in members:
            if item.name == root_dir:
                require(item.isdir(), f'Native archive root member must be a directory: {root_dir}')
        native_files = {
            item.name.removeprefix(prefix)
            for item in members
            if item.isfile() and item.name.startswith(prefix)
        }
        require(
            not any(
                PurePosixPath(path).suffix in {'.pt', '.ckpt'} or PurePosixPath(path).name in EXCLUDED_EXAMPLES
                for path in native_files
            ),
            'Training inputs are not runtime assets',
        )
        native_manifest_bytes = member(native, prefix + 'release.json')
        native_manifest = json_object(native_manifest_bytes)
        require(
            type(native_manifest['schema_version']) is int
            and native_manifest['schema_version'] == 1
            and native_manifest['target'] == LINUX_SIMULATION_TARGET
            and native_manifest['onboard'] == {'source_commit': identity['commit'], 'source_tree': identity['tree']},
            'Native archive platform or Onboard provenance differs',
        )
        require(native_manifest.get('release_names') == names, 'Simulation release names differ from --release-version')
        verify_native_inputs(
            native, prefix, native_manifest, materials_bytes, args.simulation_materials_sha256, control_sdk
        )
        _verify_native_executables(native, prefix, native_manifest, skill_handoff, identity)
        _verify_native_scene(native, prefix, native_manifest, projection_bytes, projection, geometry)
        _verify_native_profile_and_skills(native, prefix, native_manifest, native_files)
        _verify_native_checksums(native, prefix, native_files)

    output = args.output
    if output.exists() or output.is_symlink():
        raise FileExistsError(output)
    with tempfile.TemporaryDirectory(prefix='onboard-sim-release-', dir=output.parent) as temporary:
        stage = Path(temporary) / 'release'
        stage.mkdir()
        native_file = stage / names['archive']
        shutil.copyfile(native_archive, native_file)
        require(sha256_file(native_file) == native_digest, 'Simulation archive changed during sealing')
        index = {
            'schema_version': 1,
            'release_version': args.release_version,
            'release_names': names,
            'scope': 'desktop-simulation',
            'handoff_state': handoff_state,
            'provenance': {
                'onboard': identity | {'release_tool_sha256': sha256_file(Path(__file__))},
                'skill': {
                    'repository': SKILL_REPOSITORY,
                    'state': handoff_state,
                    'source_commit': skill_handoff['source_commit'],
                    'source_tree': skill_handoff['source_tree'],
                    'handoff_sha256': args.skill_handoff_sha256,
                },
                'description': projection['source']
                | {
                    'runtime_manifest_sha256': args.description_sha256,
                    'transform': projection['transform'],
                },
            },
            'common_assets': {'description': geometry},
            'targets': {
                LINUX_SIMULATION_TARGET: {
                    'archive': file_record(native_file),
                    'manifest_sha256': digest(native_manifest_bytes),
                    'scene': native_manifest['scene'],
                    'materials_sha256': args.simulation_materials_sha256,
                },
            },
        }
        (stage / 'release-manifest.json').write_bytes(encoded(index))
        entries = {path.name: sha256_file(path) for path in sorted(stage.iterdir())}
        (stage / 'SHA256SUMS').write_text(format_sha256sums(entries))
        publish_stage(stage, output, identity)
    return sha256_file(output / 'release-manifest.json')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    models = commands.add_parser('project-model-packages', help='Project standalone URDF and MJCF release archives')
    for kind in ('urdf', 'mjcf'):
        models.add_argument('--' + kind, type=Path, required=True)
        models.add_argument('--' + kind + '-sha256', required=True)
    models.add_argument('--output', type=Path, required=True)
    sim_seal = commands.add_parser('seal', help='Seal a verified standalone Linux x86-64 simulation archive')
    for option in ('description', 'simulation', 'output', 'skill-handoff', 'simulation-materials'):
        sim_seal.add_argument('--' + option, type=Path, required=True)
    sim_seal.add_argument('--release-version', required=True)
    sim_seal.add_argument('--description-sha256', required=True)
    sim_seal.add_argument('--skill-handoff-sha256', required=True)
    sim_seal.add_argument('--simulation-materials-sha256', required=True)
    args = parser.parse_args()
    try:
        run = {'project-model-packages': project_model_packages, 'seal': seal}
        print(run[args.command](args))
    except (
        KeyError,
        OSError,
        TypeError,
        ValueError,
        subprocess.CalledProcessError,
        tarfile.TarError,
        expat.ExpatError,
        ET.ParseError,
    ) as error:
        parser.exit(1, f'Onboard release: {error}\n')


if __name__ == '__main__':
    main()
