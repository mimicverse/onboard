// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use super::*;
use tempfile::TempDir;

fn write_test_release(dir: &Path, release: &ActiveRelease) {
    let bin_dir = dir.join("bin");
    fs::create_dir_all(&bin_dir).expect("mkdir bin");
    let mut sums = String::new();
    for name in [
        "robot-core",
        "robot-app",
        "onboard-realtime-relay",
        "onboard-deploy",
    ] {
        let bytes = format!("bin-{name}-rev-{}", release.revision).into_bytes();
        fs::write(bin_dir.join(name), &bytes).expect("write bin");
        let d: [u8; 32] = Sha256::digest(&bytes).into();
        sums.push_str(&format!("{}  bin/{name}\n", format_hex_32(&d)));
    }
    persist_active_release(&dir.join("active-release.bin"), release).expect("write obar");
    let d: [u8; 32] =
        Sha256::digest(fs::read(dir.join("active-release.bin")).expect("read")).into();
    sums.push_str(&format!("{}  active-release.bin\n", format_hex_32(&d)));
    fs::write(dir.join("SHA256SUMS"), sums).expect("write SHA256SUMS");
}

#[test]
fn p0_09_symlink_sync_dir_failure_after_rename_rolls_back_and_verifies_before_restart() {
    let tmp = TempDir::new().expect("tmp");
    let cfg = DeployConfig::with_root(tmp.path().join("root"), false);
    let rel1_dir = tmp.path().join("rel-1");
    let rel2_dir = tmp.path().join("rel-2");
    let empty_cat = compute_catalog_digest(&[]);
    let rel1 = ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: empty_cat,
        approval_digest: [0x33; 32],
        catalog_generation: 1,
    };
    let rel2 = ActiveRelease {
        revision: 2,
        platform_digest: [0x44; 32],
        catalog_digest: empty_cat,
        approval_digest: [0x66; 32],
        catalog_generation: 2,
    };
    write_test_release(&rel1_dir, &rel1);
    write_test_release(&rel2_dir, &rel2);
    deploy_offline_release(&cfg, &rel1_dir, false, |_| Ok(())).expect("seed rel1");

    let rel1_canon = fs::canonicalize(&rel1_dir).expect("canon1");
    let rel2_canon = fs::canonicalize(&rel2_dir).expect("canon2");
    let mut saw_rel2_at_sync = false;
    let mut restarted_after_restore = Vec::new();
    let mut symlink_at_first_restart = None;

    let err = deploy_offline_release_with_sync(
        &cfg,
        &rel2_dir,
        false,
        true,
        |args| {
            if args.first() == Some(&"start") {
                if symlink_at_first_restart.is_none() {
                    symlink_at_first_restart = fs::read_link(cfg.current_link()).ok();
                }
                restarted_after_restore.push(args[1].to_owned());
            }
            Ok(())
        },
        |_parent| {
            // Rename already swapped `current` -> `rel2`; inject post-rename dir_fsync error!
            saw_rel2_at_sync = fs::read_link(cfg.current_link()).ok() == Some(rel2_canon.clone());
            anyhow::bail!("injected post-rename dir_fsync I/O failure")
        },
    )
    .expect_err("sync_dir failure after rename must fail closed and roll back");

    assert!(
        saw_rel2_at_sync,
        "test must trigger after rename flipped current -> rel2"
    );
    assert!(format!("{err:#}").contains("rolled back symlink"));
    assert_eq!(fs::read_link(cfg.current_link()).expect("link"), rel1_canon);
    assert_eq!(
        load_active_release(&cfg.active_release_path()).expect("obar"),
        rel1
    );
    assert_eq!(symlink_at_first_restart, Some(rel1_canon));
    assert!(
        restarted_after_restore
            .iter()
            .any(|s| s == "robot-core.service")
    );
    verify_offline_deploy(&cfg).expect("restored rel1 must pass verify");
}

#[test]
fn verify_rejects_missing_default_skills_dir_for_non_empty_catalog_and_deferred_rollback_skips_restart()
 {
    let tmp = TempDir::new().expect("tmp");
    let cfg = DeployConfig::with_root(tmp.path().join("root"), false);
    let empty_cat = compute_catalog_digest(&[]);
    let rel1_dir = tmp.path().join("rel-1");
    let rel2_dir = tmp.path().join("rel-2");
    let rel1 = ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: empty_cat,
        approval_digest: [0x33; 32],
        catalog_generation: 1,
    };
    let rel2 = ActiveRelease {
        revision: 2,
        platform_digest: [0x44; 32],
        catalog_digest: [0x99; 32], // non-empty digest with missing skills dir
        approval_digest: [0x66; 32],
        catalog_generation: 2,
    };
    write_test_release(&rel1_dir, &rel1);
    write_test_release(&rel2_dir, &rel2);
    deploy_offline_release(&cfg, &rel1_dir, false, |_| Ok(())).expect("seed rel1");

    // Deferred rollback (`restart_on_rollback = false`) restores symlink & OBAR without restarting
    // previous services before the outer orchestrator restores companion skills/BSP files.
    let mut failed = false;
    let mut post_fail_starts = Vec::new();
    let err = deploy_offline_release_with_options(&cfg, &rel2_dir, false, false, |args| {
        if args == ["start", "robot-app.service"] && !failed {
            failed = true;
            anyhow::bail!("simulated rel2 startup crash");
        }
        if failed && args.first() == Some(&"start") {
            post_fail_starts.push(args[1].to_owned());
        }
        Ok(())
    })
    .expect_err("failed start must error");
    assert!(failed && format!("{err:#}").contains("mandatory service restart failed"));
    assert!(
        post_fail_starts.is_empty(),
        "deferred rollback must NOT restart prior services prematurely: {post_fail_starts:?}"
    );
    assert_eq!(
        load_active_release(&cfg.active_release_path()).expect("obar"),
        rel1
    );

    // Apply rel2 (non-empty catalog_digest) with no skills dir -> verify MUST fail closed!
    deploy_offline_release(&cfg, &rel2_dir, false, |_| Ok(())).expect("apply rel2");
    assert!(
        verify_offline_deploy(&cfg).is_err(),
        "verify must fail closed when default skills dir is missing for a non-empty catalog_digest"
    );
}
