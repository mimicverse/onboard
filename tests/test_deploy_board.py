# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Offline unit tests for build/deploy_board.py (BSP discovery, URI parsing, manifest projection, script generation)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from build import deploy_board


class TestDeployBoard(unittest.TestCase):
    def _make_fake_bsp(self, root: Path) -> Path:
        bsp = root / "bsp"
        board = bsp / "boards" / "demo-board"
        (board / "systemd").mkdir(parents=True)
        (board / "config").mkdir(parents=True)
        (board / "demo-maint").mkdir(parents=True)
        (board / "demo-maint" / "Cargo.toml").write_text("[package]\nname='demo-maint'\n", encoding="utf-8")
        (board / "systemd" / "install-bsp-assets.sh").write_text("#!/usr/bin/env bash\n", encoding="utf-8")
        (board / "systemd" / "demo-hald.service").write_text(
            "[Service]\nUser=demo-hald\nExecStart=/usr/bin/demo-hald --config /etc/onboard/demo/hald.json\n"
            "[Install]\nAlias=onboard-hal.service\n",
            encoding="utf-8",
        )
        (board / "systemd" / "demo-mediad.service").write_text(
            "[Service]\nUser=demo-mediad\nExecStart=/usr/bin/demo-mediad --config /etc/onboard/demo/mediad.json\n"
            "[Install]\nAlias=onboard-media.service\n",
            encoding="utf-8",
        )
        (board / "config" / "hald.json").write_text(
            json.dumps(
                {
                    "topology_path": "/etc/onboard/demo/topology.json",
                    "limits_path": "/etc/onboard/demo/limits.json",
                }
            ),
            encoding="utf-8",
        )
        (board / "topology.json").write_text("{}", encoding="utf-8")
        return bsp

    def test_discover_bsp_board_reads_declarative_systemd_units(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            bsp = self._make_fake_bsp(Path(td))
            spec = deploy_board.discover_bsp_board(bsp)
            self.assertEqual(spec.board_name, "demo-board")
            self.assertEqual(spec.hal_bin, "demo-hald")
            self.assertEqual(spec.hal_user, "demo-hald")
            self.assertEqual(spec.hal_config_runtime, "/etc/onboard/demo/hald.json")
            self.assertEqual(spec.media_bin, "demo-mediad")
            self.assertEqual(spec.media_user, "demo-mediad")
            self.assertEqual(spec.topology_runtime, "/etc/onboard/demo/topology.json")
            self.assertEqual(spec.limits_runtime, "/etc/onboard/demo/limits.json")
            self.assertEqual(spec.extra_bins, ("demo-maint",))

    def test_parse_target_ssh_and_adb_and_reject_unknown(self) -> None:
        t_ssh = deploy_board.parse_target("ssh://ops@robot-host.example:2222")
        self.assertEqual(t_ssh.scheme, "ssh")
        self.assertEqual(t_ssh.user, "ops")
        self.assertEqual(t_ssh.host_or_serial, "robot-host.example")
        self.assertEqual(t_ssh.port, 2222)

        t_adb = deploy_board.parse_target("adb://DEMO_SERIAL")
        self.assertEqual(t_adb.scheme, "adb")
        self.assertEqual(t_adb.host_or_serial, "DEMO_SERIAL")

        with self.assertRaises(ValueError):
            deploy_board.parse_target("http://robot-host.example")

    def test_build_board_trial_manifest_excludes_reflex_and_relaxes_entry_gate(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            skills_dir = root / "skills"
            skills_dir.mkdir()
            manifest = {
                "approval_digest_sha256": "aa" * 32,
                "catalog_generation": 2,
                "policies": [
                    {
                        "policy_id": "walk_loco",
                        "board_motion_allowed": False,
                        "channels": [{"id": "vx"}],
                        "entry_gate": {
                            "max_joint_error_rad": 0.25,
                            "gravity_error_rad": 0.20,
                            "angular_speed_rad_per_s": 0.5,
                        },
                    },
                    {
                        "policy_id": "posture_recover",
                        "board_motion_allowed": False,
                        "entry_gate": {
                            "max_joint_error_rad": 0.60,
                            "gravity_error_rad": 0.35,
                            "angular_speed_rad_per_s": 0.5,
                        },
                    },
                    {
                        "policy_id": "reflex_guard",
                        "board_motion_allowed": False,
                        "safety_reflex": {"protocol": "demo.v1"},
                    },
                    {
                        "policy_id": "failed_eval_skill",
                        "board_motion_allowed": False,
                        "entry_gate": {
                            "max_joint_error_rad": 0.40,
                            "gravity_error_rad": 0.30,
                        },
                    },
                ],
            }
            (skills_dir / "control-manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
            (skills_dir / "library-release-v0.6.0.json").write_text(
                json.dumps(
                    {
                        "skills": [
                            {"skill_id": "walk_loco", "physical_effect_passed": True},
                            {"skill_id": "posture_recover", "physical_effect_passed": True},
                            {"skill_id": "reflex_guard", "physical_effect_passed": True},
                            {"skill_id": "failed_eval_skill", "physical_effect_passed": False},
                        ]
                    }
                ),
                encoding="utf-8",
            )
            out_path = root / "projected.json"
            projected = deploy_board.build_board_trial_manifest(skills_dir, out_path)
            ids = [p["policy_id"] for p in projected["policies"]]
            self.assertEqual(ids, ["walk_loco", "posture_recover"])
            walk = projected["policies"][0]
            self.assertTrue(walk["board_motion_allowed"])
            self.assertAlmostEqual(walk["entry_gate"]["max_joint_error_rad"], 0.35)
            self.assertAlmostEqual(walk["entry_gate"]["gravity_error_rad"], 0.35)
            self.assertNotIn("angular_speed_rad_per_s", walk["entry_gate"])
            recover = projected["policies"][1]
            self.assertTrue(recover["board_motion_allowed"])
            self.assertAlmostEqual(recover["entry_gate"]["max_joint_error_rad"], 0.60)

            opted = deploy_board.build_board_trial_manifest(
                skills_dir, out_path, allow_unverified_skills=("failed_eval_skill",)
            )
            self.assertEqual(
                [p["policy_id"] for p in opted["policies"]],
                ["walk_loco", "posture_recover", "failed_eval_skill"],
            )
            with self.assertRaises(ValueError):
                deploy_board.build_board_trial_manifest(
                    skills_dir, out_path, allow_unverified_skills=("nonexistent_skill",)
                )

    def test_build_remote_apply_script_uses_onboard_deploy_and_passes_bash_syntax(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            bsp = self._make_fake_bsp(Path(td))
            spec = deploy_board.discover_bsp_board(bsp)
            script = deploy_board.build_remote_apply_script(
                bsp_spec=spec,
                release_id="onboard-0.6.0-20261220T000000Z",
                bootstrap=True,
                dry_run=False,
                has_trial_manifest=True,
                has_description=False,
                ort_library_path="/opt/onboard/lib/libonnxruntime.so",
                disable_services=("legacy-demo.service",),
            )
            self.assertIn("umask 0022", script)
            self.assertIn("onboard-deploy", script)
            self.assertIn("seal-release", script)
            self.assertIn("--catalog-generation", script)
            self.assertIn("--calibration-sha256", script)
            self.assertIn("apply --release-dir", script)
            self.assertIn("demo-hald", script)
            self.assertIn("s/--expected-hal-user [^ ]*/--expected-hal-user $HAL_USER/", script)
            self.assertIn("s/--expected-media-user [^ ]*/--expected-media-user $MEDIA_USER/", script)
            self.assertIn("legacy-demo.service", script)
            self.assertIn("rm -f /etc/sysusers.d/onboard.conf", script)
            self.assertIn("/var/lib/onboard/recordings /var/lib/onboard/state", script)
            self.assertIn('[[ -x "$REL_DIR/agent-host/bin/node" && -f "$REL_DIR/agent-host/src/start.mjs" && -f /etc/onboard/credentials/llm-api-token ]]', script)
            self.assertIn("flock -n 9", script)
            self.assertIn('CURRENT_LIVE=$(readlink -f /opt/onboard/current 2>/dev/null || true)', script)
            self.assertIn("--no-rollback-restart", script)
            self.assertIn("ONNX Runtime library not found", script)
            pre_overlay_idx = script.index('for cfg in "$HAL_CFG" "$MEDIA_CFG" "$LIMITS_PATH"; do')
            pre_hal_idx = script.index('HAL_CHECK=$("$PRE_DIR/bin/$(basename "$HAL_BIN")" --config "$PRE_DIR/hal-check.json" --check-config)')
            pre_seal_idx = script.index('"$PRE_REL/bin/onboard-deploy" "${SEAL_ARGS[@]}"')
            pre_core_idx = script.index('"$PRE_REL/bin/robot-core" --config "$PRE_DIR/robot-core.json" --check-config')
            pre_app_idx = script.index('"$PRE_REL/bin/robot-app" --check-config')
            pre_apply_idx = script.index('"$PRE_REL/bin/onboard-deploy" apply --root "$PRE_ROOT" --release-dir "$PRE_REL" --dry-run')
            check_idx = script.index("robot-core --config /etc/onboard/robot-core.check.json --check-config")
            dry_run_idx = script.index('apply --release-dir "$REL_DIR" --dry-run')
            trap_idx = script.index("trap rollback_live_staging ERR")
            skills_backup_idx = script.index("mv /var/lib/onboard/skills /var/lib/onboard/skills.prev")
            live_skills_idx = script.index("mv /var/lib/onboard/skills.staging /var/lib/onboard/skills")
            live_bin_idx = script.index('mv -f "/usr/bin/${b}.new" "/usr/bin/$b"')
            commit_idx = script.index("mv -f /etc/onboard/robot-core.json.new /etc/onboard/robot-core.json")
            apply_idx = script.index('"$REL_DIR/bin/onboard-deploy" apply --release-dir "$REL_DIR" --no-rollback-restart\n')
            verify_idx = script.index('"$REL_DIR/bin/onboard-deploy" verify\n')
            active_idx = script.index("systemctl --no-pager --plain is-active")
            cleanup_prev_idx = script.index('rm -rf /var/lib/onboard/skills.prev /etc/onboard/robot-core.json.prev')
            self.assertLess(pre_overlay_idx, pre_hal_idx, "Phase 0 must overlay live configs before HAL check")
            self.assertLess(pre_hal_idx, pre_seal_idx)
            self.assertLess(pre_seal_idx, pre_core_idx)
            self.assertLess(pre_core_idx, pre_app_idx)
            self.assertLess(pre_app_idx, pre_apply_idx)
            self.assertLess(pre_apply_idx, check_idx)
            self.assertLess(check_idx, dry_run_idx)
            self.assertLess(dry_run_idx, trap_idx, "dry-run must gate live swap trap")
            self.assertLess(trap_idx, skills_backup_idx)
            self.assertLess(skills_backup_idx, live_skills_idx)
            self.assertLess(live_skills_idx, live_bin_idx)
            self.assertLess(live_bin_idx, commit_idx)
            self.assertLess(commit_idx, apply_idx)
            self.assertLess(apply_idx, verify_idx)
            self.assertLess(verify_idx, active_idx)
            self.assertLess(active_idx, cleanup_prev_idx, ".prev backups must only be removed after apply+verify+is-active")
            self.assertIn("mv /var/lib/onboard/skills.prev /var/lib/onboard/skills", script)
            self.assertIn("HAD_SKILLS=1 && SKILLS_SWAPPED=1", script)
            self.assertNotIn('d["skills_dir"]', script, "CoreConfig uses deny_unknown_fields and has no top-level skills_dir")
            self.assertIn('("model_path", "contract_path", "reference_path")', script)
            self.assertIn("mv -f /etc/onboard/robot-core.json.prev /etc/onboard/robot-core.json", script)
            self.assertIn("id -u \"$u\"", script)
            self.assertIn("PRE_SEAL_PEER=(--app-uid 0 --hal-uid 0)", script)
            for dr in (False, True):
                for bs in (False, True):
                    for tr in (False, True):
                        s = deploy_board.build_remote_apply_script(
                            bsp_spec=spec,
                            release_id="onboard-0.6.0-20261220T000000Z",
                            bootstrap=bs,
                            dry_run=dr,
                            has_trial_manifest=tr,
                            has_description=False,
                            ort_library_path="/opt/onboard/lib/libonnxruntime.so",
                            disable_services=("legacy-demo.service",),
                        )
                        subprocess.run(["bash", "-n"], input=s, text=True, check=True)

    def test_parse_adb_exit_code_fails_closed_on_missing_or_nonzero(self) -> None:
        self.assertEqual(deploy_board._parse_adb_exit_code("ok\n__ONBOARD_ADB_RC__=0\r\n"), 0)
        self.assertEqual(deploy_board._parse_adb_exit_code("err\n__ONBOARD_ADB_RC__=1\n"), 1)
        self.assertIsNone(deploy_board._parse_adb_exit_code("truncated output without sentinel"))


if __name__ == "__main__":
    unittest.main()
