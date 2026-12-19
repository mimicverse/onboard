#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Minimal SSOT packager and verifier for the four locked Onboard SDK `.crate` archives.

Subcommands:
  - `pack`:   Package specified SDK crates via `cargo package --locked --offline --no-verify`,
              verify LICENSE parity and optional disclosure scan, and emit canonical `SHA256SUMS`.
  - `unpack`: Verify `.crate` archives strictly against `SHA256SUMS`, extract safely (no symlinks
              or path traversal) into `--dest`, and optionally write a gitignored `.cargo/config.toml`
              `[patch.crates-io]` table for offline/standalone Cargo builds.
"""

from __future__ import annotations

import argparse
import hashlib
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

REQUIRED_SDK_CRATES: tuple[str, ...] = (
    "onboard-hardware-sdk",
    "onboard-skill-sdk",
    "onboard-robot-control-sdk",
    "onboard-robot-control-policy",
)

_SHA256_LINE_RE = re.compile(r"^([0-9a-f]{64})  ([^\s/]+)$")


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fobj:
        for chunk in iter(lambda: fobj.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_sha256sums(path: Path) -> dict[str, str]:
    entries: dict[str, str] = {}
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        m = _SHA256_LINE_RE.match(line)
        if not m:
            raise ValueError(f"Malformed SHA256SUMS line in {path}: {raw_line!r}")
        digest, filename = m.group(1), m.group(2)
        if filename in entries:
            raise ValueError(f"Duplicate SHA256SUMS entry for {filename}")
        entries[filename] = digest
    return entries


def _safe_extract_crate(crate_path: Path, dest_dir: Path) -> None:
    if dest_dir.exists():
        shutil.rmtree(dest_dir)
    dest_dir.mkdir(parents=True, exist_ok=True)
    root_resolved = dest_dir.resolve()
    with tarfile.open(crate_path, "r:gz") as tf:
        for member in tf.getmembers():
            if member.issym() or member.islnk() or member.isdev():
                raise ValueError(f"Refusing unsafe tar member {member.name!r} in {crate_path.name}")
            parts = Path(member.name).parts
            if len(parts) < 2:
                continue
            rel = Path(*parts[1:])
            if rel.is_absolute() or ".." in rel.parts:
                raise ValueError(f"Refusing path traversal member {member.name!r} in {crate_path.name}")
            out_path = (dest_dir / rel).resolve()
            if root_resolved not in out_path.parents and out_path != root_resolved:
                raise ValueError(f"Refusing escaping member {member.name!r} in {crate_path.name}")
            if member.isdir():
                out_path.mkdir(parents=True, exist_ok=True)
            elif member.isfile():
                out_path.parent.mkdir(parents=True, exist_ok=True)
                src = tf.extractfile(member)
                if src is None:
                    raise ValueError(f"Cannot read tar member {member.name!r} in {crate_path.name}")
                with src, out_path.open("wb") as dst:
                    shutil.copyfileobj(src, dst)


def verify_and_unpack_sdks(
    sdk_dir: Path,
    dest_root: Path,
    *,
    crates: tuple[str, ...] = REQUIRED_SDK_CRATES,
    cargo_config_path: Path | None = None,
    checksum_out: Path | None = None,
) -> dict[str, Path]:
    sums_path = sdk_dir / "SHA256SUMS"
    if not sums_path.is_file():
        raise FileNotFoundError(f"Missing SHA256SUMS in {sdk_dir}")
    expected = parse_sha256sums(sums_path)

    unpacked: dict[str, Path] = {}
    verified_lines: list[str] = []
    for crate_name in crates:
        matches = sorted(sdk_dir.glob(f"{crate_name}-*.crate"))
        if len(matches) != 1:
            raise ValueError(
                f"Expected exactly one {crate_name}-*.crate in {sdk_dir}, found {[m.name for m in matches]}"
            )
        crate_file = matches[0]
        want_sha = expected.get(crate_file.name)
        if want_sha is None:
            raise ValueError(f"SHA256SUMS has no entry for {crate_file.name}")
        got_sha = sha256_file(crate_file)
        if got_sha != want_sha:
            raise ValueError(f"SHA-256 mismatch for {crate_file.name}: expected {want_sha}, got {got_sha}")
        crate_dest = dest_root / crate_name
        _safe_extract_crate(crate_file, crate_dest)
        unpacked[crate_name] = crate_dest
        verified_lines.append(f"{got_sha}  {crate_file.name}")

    if checksum_out is not None:
        checksum_out.parent.mkdir(parents=True, exist_ok=True)
        checksum_out.write_text("\n".join(sorted(verified_lines)) + "\n", encoding="utf-8")

    if cargo_config_path is not None:
        cargo_config_path.parent.mkdir(parents=True, exist_ok=True)
        lines = ["[patch.crates-io]"]
        for crate_name in crates:
            patch_path = unpacked[crate_name].resolve().as_posix()
            lines.append(f'{crate_name} = {{ path = "{patch_path}" }}')
        cargo_config_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    return unpacked


def pack_sdks(
    sources: dict[str, Path],
    output_dir: Path,
    *,
    expected_license: Path | None = None,
    disclosure_script: Path | None = None,
    allow_dirty: bool = False,
) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    license_bytes = expected_license.read_bytes() if expected_license is not None else None
    checksums: list[str] = []

    with tempfile.TemporaryDirectory(prefix="ob-sdk-pack-") as tmp:
        tmp_path = Path(tmp)
        by_workspace: dict[Path, list[str]] = {}
        for crate_name, workspace_dir in sorted(sources.items()):
            by_workspace.setdefault(workspace_dir, []).append(crate_name)

        for idx, (workspace_dir, crate_names) in enumerate(sorted(by_workspace.items())):
            pkg_target = tmp_path / f"ws-{idx}"
            cmd = ["cargo", "package"]
            for crate_name in crate_names:
                cmd.extend(["-p", crate_name])
            cmd.extend(["--locked", "--offline", "--no-verify", "--target-dir", str(pkg_target)])
            if allow_dirty:
                cmd.append("--allow-dirty")
            subprocess.check_call(cmd, cwd=workspace_dir)
            for crate_name in crate_names:
                found = sorted((pkg_target / "package").glob(f"{crate_name}-*.crate"))
                if len(found) != 1:
                    raise RuntimeError(f"cargo package for {crate_name} produced {[p.name for p in found]}")
                crate_src = found[0]
                if license_bytes is not None:
                    with tarfile.open(crate_src, "r:gz") as tf:
                        lic_members = [m for m in tf.getmembers() if m.isfile() and Path(m.name).name == "LICENSE"]
                        if not lic_members:
                            raise AssertionError(f"{crate_src.name} is missing LICENSE")
                        fobj = tf.extractfile(lic_members[0])
                        if fobj is None or fobj.read() != license_bytes:
                            raise AssertionError(f"{crate_src.name} LICENSE does not match {expected_license}")
                dst = output_dir / crate_src.name
                shutil.copy2(crate_src, dst)
                checksums.append(f"{sha256_file(dst)}  {dst.name}")

    if disclosure_script is not None and disclosure_script.is_file():
        subprocess.check_call([sys.executable, "-B", str(disclosure_script), "--artifact", str(output_dir)])

    sums_path = output_dir / "SHA256SUMS"
    sums_path.write_text("\n".join(sorted(checksums)) + "\n", encoding="utf-8")
    return sums_path


def _parse_source_arg(spec: str) -> tuple[str, Path]:
    if "=" not in spec:
        raise argparse.ArgumentTypeError(f"Expected <crate_name>=<workspace_dir>, got {spec!r}")
    name, raw_dir = spec.split("=", 1)
    path = Path(raw_dir).resolve()
    if not path.is_dir():
        raise argparse.ArgumentTypeError(f"Workspace directory not found for {name}: {path}")
    return name.strip(), path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Package or verify/unpack locked Onboard SDK .crate archives")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_pack = sub.add_parser("pack", help="Package SDK crates and generate canonical SHA256SUMS")
    p_pack.add_argument("--output-dir", type=Path, required=True)
    p_pack.add_argument(
        "--source",
        action="append",
        required=True,
        type=_parse_source_arg,
        help="Mapping <crate_name>=<workspace_dir> (repeatable)",
    )
    p_pack.add_argument("--license", type=Path, default=Path(__file__).resolve().parents[1] / "LICENSE")
    p_pack.add_argument(
        "--disclosure-script",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "ci" / "check_disclosure.py",
    )
    p_pack.add_argument("--allow-dirty", action="store_true")

    p_unpack = sub.add_parser("unpack", help="Verify SHA256SUMS, unpack SDK crates, and write Cargo patch config")
    p_unpack.add_argument("--sdk-dir", type=Path, required=True)
    p_unpack.add_argument("--dest", type=Path, required=True)
    p_unpack.add_argument("--crate", action="append", default=[])
    p_unpack.add_argument("--write-cargo-config", type=Path, default=None)
    p_unpack.add_argument("--checksum-out", type=Path, default=None)

    args = parser.parse_args(argv)
    if args.cmd == "pack":
        sources = dict(args.source)
        sums = pack_sdks(
            sources,
            args.output_dir.resolve(),
            expected_license=args.license,
            disclosure_script=args.disclosure_script,
            allow_dirty=args.allow_dirty,
        )
        print(f"Packaged {len(sources)} SDK crate(s) -> {sums}")
        return 0

    crates = tuple(args.crate) if args.crate else REQUIRED_SDK_CRATES
    unpacked = verify_and_unpack_sdks(
        args.sdk_dir.resolve(),
        args.dest.resolve(),
        crates=crates,
        cargo_config_path=args.write_cargo_config,
        checksum_out=args.checksum_out,
    )
    print(f"Verified and unpacked {len(unpacked)} SDK crate(s) into {args.dest}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
