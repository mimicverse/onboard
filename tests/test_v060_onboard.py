# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Unit tests for Onboard v0.6.0 build, runtime packaging, and 5-layer zero-sim verification gate.

All simulation engine, launcher, bundle, topology, and HAL tests live natively in Rust
(`simulation/sim-mujoco-sys`, `sim-scenario`, `sim-engine`, `sim-hald`, `sim-mediad`, `sim-launch`).
"""

from __future__ import annotations

import struct
import tarfile
import tempfile
import unittest
from pathlib import Path

from build.package_runtime import (
    FORBIDDEN_RUNTIME_BINARIES,
    SIM_DAEMON_BINARIES,
    package_runtime_archive,
    resolve_workspace_version,
)
from build.package_sdks import REQUIRED_SDK_CRATES, verify_and_unpack_sdks
from build.verify_zero_sim import (
    FORBIDDEN_ARCHIVE_PATTERNS,
    FORBIDDEN_ELF_STRINGS,
    FORBIDDEN_TREE_PATTERNS,
    FORBIDDEN_WEB_ASSET_STRINGS,
    check_layer2_static_assets,
    check_layer4_stripped_elf_strings,
    check_layer5_release_archive,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


class OnboardBuildAndZeroSimTests(unittest.TestCase):
    def test_workspace_version_and_build_script_portable_shebangs(self) -> None:
        self.assertEqual(resolve_workspace_version(REPO_ROOT), "0.6.0")
        for script in ("build/package_runtime.py", "build/package_sdks.py", "build/verify_zero_sim.py"):
            first_line = (REPO_ROOT / script).read_text(encoding="utf-8").splitlines()[0]
            self.assertEqual(
                first_line,
                "#!/usr/bin/env python3",
                f"{script} must use portable #!/usr/bin/env python3 shebang",
            )

    def test_zero_sim_forbidden_lists_include_all_pure_rust_sim_artifacts(self) -> None:
        for sim_bin in ("sim-hald", "sim-mediad", "sim-launch"):
            self.assertIn(sim_bin, SIM_DAEMON_BINARIES)
            self.assertIn(sim_bin, FORBIDDEN_RUNTIME_BINARIES)
            self.assertIn(sim_bin, FORBIDDEN_ELF_STRINGS)
            self.assertIn(sim_bin, FORBIDDEN_ARCHIVE_PATTERNS)
        for sim_crate in (
            "onboard-sim-hald",
            "onboard-sim-mediad",
            "onboard-sim-launch",
            "onboard-sim-engine",
            "onboard-sim-mujoco",
            "onboard-sim-scenario",
        ):
            self.assertIn(sim_crate, FORBIDDEN_TREE_PATTERNS)

    def test_layer2_static_assets_and_layer4_layer5_zero_sim_gates(self) -> None:
        res = check_layer2_static_assets(REPO_ROOT)
        self.assertTrue(res["ok"])
        self.assertGreaterEqual(res["files_checked"], 10)
        self.assertIn("simulation", FORBIDDEN_WEB_ASSET_STRINGS)

        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            clean_elf = (
                b"\x7fELF\x02\x01\x01\x00"
                + b"\x00" * 8
                + struct.pack("<HH", 3, 183)
                + b"clean hardware neutral binary"
            )
            clean_bin = tdir / "robot-app"
            clean_bin.write_bytes(clean_elf)
            self.assertTrue(check_layer4_stripped_elf_strings(clean_bin, strip_binary=False)["ok"])

            with self.assertRaises(ValueError):
                package_runtime_archive(
                    tdir / "incomplete.tar.gz",
                    {"robot-app": clean_bin},
                    REPO_ROOT / "LICENSE",
                )

            all_four = {}
            for bname in ("robot-core", "robot-app", "onboard-realtime-relay", "onboard-deploy"):
                p = tdir / bname
                p.write_bytes(clean_elf)
                all_four[bname] = p

            with self.assertRaises(ValueError):
                package_runtime_archive(
                    tdir / "forbidden-sim-launch.tar.gz",
                    {**all_four, "sim-launch": clean_bin},
                    REPO_ROOT / "LICENSE",
                    systemd_dir=REPO_ROOT / "deploy" / "systemd",
                )

            archive = package_runtime_archive(
                tdir / "onboard-runtime-0.6.0.tar.gz",
                all_four,
                REPO_ROOT / "LICENSE",
                systemd_dir=REPO_ROOT / "deploy" / "systemd",
            )
            self.assertTrue(check_layer5_release_archive(archive, strip_binary=False)["ok"])
            with tarfile.open(archive, "r:gz") as tf:
                names = tf.getnames()
                self.assertIn("onboard-runtime-0.6.0/THIRD_PARTY_NOTICES", names)
                notice_body = tf.extractfile("onboard-runtime-0.6.0/THIRD_PARTY_NOTICES").read().decode("utf-8")
                self.assertIn("The MIT License", notice_body)
                self.assertIn("three.js authors", notice_body)

            dirty_bin = tdir / "dirty-robot-app"
            dirty_bin.write_bytes(clean_elf + b" world-view.js leaked suffix")
            with self.assertRaises(AssertionError):
                check_layer4_stripped_elf_strings(dirty_bin, strip_binary=False)

            dirty_tar = tdir / "dirty.tar.gz"
            with tarfile.open(dirty_tar, "w:gz") as tf:
                tf.add(dirty_bin, arcname="onboard-runtime-0.6.0/bin/robot-app")
            with self.assertRaises(AssertionError):
                check_layer5_release_archive(dirty_tar, strip_binary=False)

            # Layer 5 MUST also scan non-robot-app binaries (e.g. robot-core) for forbidden strings.
            dirty_core = tdir / "dirty-robot-core"
            dirty_core.write_bytes(clean_elf + b" sim-hald leaked suffix")
            dirty_core_archive = package_runtime_archive(
                tdir / "dirty-core-runtime.tar.gz",
                {**all_four, "robot-core": dirty_core},
                REPO_ROOT / "LICENSE",
                systemd_dir=REPO_ROOT / "deploy" / "systemd",
            )
            with self.assertRaises(AssertionError):
                check_layer5_release_archive(dirty_core_archive, strip_binary=False)

    def test_zero_python_files_remain_under_simulation(self) -> None:
        sim_py_files = sorted((REPO_ROOT / "simulation").rglob("*.py"))
        self.assertEqual(
            sim_py_files,
            [],
            f"Pure-Rust simulation stack forbids Python files under simulation/: {sim_py_files}",
        )

    def test_package_sdks_verify_and_unpack_roundtrip_and_tamper_rejection(self) -> None:
        import hashlib

        with tempfile.TemporaryDirectory() as tmp:
            tdir = Path(tmp)
            sdk_dir = tdir / "sdks"
            sdk_dir.mkdir()
            sums: list[str] = []
            for crate in REQUIRED_SDK_CRATES:
                src_dir = tdir / f"src-{crate}"
                src_dir.mkdir()
                (src_dir / "Cargo.toml").write_text(
                    f'[package]\nname = "{crate}"\nversion = "0.6.0"\n', encoding="utf-8"
                )
                crate_path = sdk_dir / f"{crate}-0.6.0.crate"
                with tarfile.open(crate_path, "w:gz") as tf:
                    tf.add(src_dir / "Cargo.toml", arcname=f"{crate}-0.6.0/Cargo.toml")
                digest = hashlib.sha256(crate_path.read_bytes()).hexdigest()
                sums.append(f"{digest}  {crate_path.name}")
            (sdk_dir / "SHA256SUMS").write_text("\n".join(sorted(sums)) + "\n", encoding="utf-8")

            dest = tdir / "inputs"
            cfg = tdir / ".cargo" / "config.toml"
            unpacked = verify_and_unpack_sdks(sdk_dir, dest, cargo_config_path=cfg)
            self.assertEqual(set(unpacked.keys()), set(REQUIRED_SDK_CRATES))
            cfg_text = cfg.read_text(encoding="utf-8")
            self.assertIn("[patch.crates-io]", cfg_text)
            for crate in REQUIRED_SDK_CRATES:
                self.assertTrue((dest / crate / "Cargo.toml").is_file())
                self.assertIn(f"{crate} = {{ path =", cfg_text)

            # Tampered checksum must fail closed.
            bad_sums = (sdk_dir / "SHA256SUMS").read_text(encoding="utf-8").replace("0", "f", 1)
            (sdk_dir / "SHA256SUMS").write_text(bad_sums, encoding="utf-8")
            with self.assertRaises(ValueError):
                verify_and_unpack_sdks(sdk_dir, dest)


if __name__ == "__main__":
    unittest.main()
