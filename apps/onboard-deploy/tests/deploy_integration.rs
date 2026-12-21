// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Integration tests for minimal honest offline `onboard-deploy`.

use std::{fs, path::Path, process::Command};

use onboard_deploy::{
    DeployConfig, DeployLock, DeploymentLayout, atomic_symlink_flip, deploy_offline_release,
    seal::{SealReleaseConfig, seal_board_release},
    validate_release_dir, verify_offline_deploy, verify_offline_deploy_with_skills,
};
use onboard_hardware_sdk::{
    hex::format_hex_32,
    release::{
        ActiveRelease, encode_platform_digest_preimage, load_active_release, persist_active_release,
    },
};
use onboard_robot_control_sdk::{CoreConfig, TargetDomain, compute_approval_digest_v1};
use onboard_skill_sdk::{
    ArtifactRef, DeclarativePolicy, EntryMetadata, EntryPoseRef, EvidenceContract,
    PhysicalEvidenceFamily, PolicyIoContractRef, SCOPE_DECLARATIVE_POLICY, SkillBundle,
    SkillContract, SkillEntry, SkillIdentity, VerificationReport, WorldIdentity, WorldMode,
    canonical_digest_bytes, canonical_encode_and_digest, compute_catalog_digest,
    load_skill_catalog,
};
use sha2::{Digest, Sha256};
use tempfile::TempDir;

fn write_verified_release_dir(dir: &Path, release: &ActiveRelease) {
    let bin_dir = dir.join("bin");
    fs::create_dir_all(&bin_dir).expect("mkdir bin");
    let binaries = [
        ("robot-core", b"\x7fELF robot-core test binary".as_slice()),
        ("robot-app", b"\x7fELF robot-app test binary".as_slice()),
        (
            "onboard-realtime-relay",
            b"\x7fELF onboard-realtime-relay test binary".as_slice(),
        ),
        (
            "onboard-deploy",
            b"\x7fELF onboard-deploy test binary".as_slice(),
        ),
    ];
    let mut sums = String::new();
    for (name, bytes) in binaries {
        fs::write(bin_dir.join(name), bytes).expect("write bin");
        let digest: [u8; 32] = Sha256::digest(bytes).into();
        sums.push_str(&format!("{}  bin/{name}\n", format_hex_32(&digest)));
    }
    persist_active_release(&dir.join("active-release.bin"), release).expect("write obar");
    let h_rel: [u8; 32] = Sha256::digest(fs::read(dir.join("active-release.bin")).unwrap()).into();
    sums.push_str(&format!("{}  active-release.bin\n", format_hex_32(&h_rel)));
    fs::write(dir.join("SHA256SUMS"), sums).expect("write SHA256SUMS");
}

#[test]
fn offline_apply_dry_run_monotonic_and_honest_rollback() {
    let tmp = TempDir::new().expect("tmp");
    let root = tmp.path().join("root");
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
    write_verified_release_dir(&rel1_dir, &rel1);
    write_verified_release_dir(&rel2_dir, &rel2);

    // Dry-run performs ZERO mutations and ZERO systemctl calls.
    let dry_cfg = DeployConfig::with_root(root.clone(), true);
    let mut dry_calls: Vec<Vec<String>> = Vec::new();
    let dry_out = deploy_offline_release(&dry_cfg, &rel1_dir, false, |args| {
        dry_calls.push(args.iter().map(|s| (*s).to_owned()).collect());
        Ok(())
    })
    .expect("dry run");
    assert!(dry_out.dry_run);
    assert!(dry_calls.is_empty());
    assert!(!dry_cfg.current_link().exists());
    assert!(!dry_cfg.active_release_path().exists());

    // Live apply rev 1 stops services, flips symlink, writes OBAR, restarts services.
    let live_cfg = DeployConfig::with_root(root.clone(), false);
    let mut calls: Vec<Vec<String>> = Vec::new();
    let out1 = deploy_offline_release(&live_cfg, &rel1_dir, false, |args| {
        calls.push(args.iter().map(|s| (*s).to_owned()).collect());
        Ok(())
    })
    .expect("apply rev 1");
    assert_eq!(out1.revision, 1);
    assert_eq!(fs::read_link(live_cfg.current_link()).unwrap(), rel1_dir);
    assert_eq!(
        load_active_release(&live_cfg.active_release_path()).unwrap(),
        rel1
    );
    assert!(calls.iter().any(|c| c == &["stop", "robot-app.service"]));
    assert!(calls.iter().any(|c| c == &["daemon-reload"]));
    let core_start_idx = calls
        .iter()
        .position(|c| c == &["start", "robot-core.service"])
        .expect("start core");
    let app_start_idx = calls
        .iter()
        .position(|c| c == &["start", "robot-app.service"])
        .expect("start app");
    assert!(
        core_start_idx < app_start_idx,
        "robot-core must start before robot-app"
    );
    assert!(
        calls
            .iter()
            .any(|c| c == &["start", "onboard-realtime-relay.service"]),
        "optional relay should restart when active/enabled"
    );
    assert!(
        calls
            .iter()
            .any(|c| c == &["is-active", "--quiet", "robot-core.service"])
    );

    // Missing any required binary or omitting its SHA256SUMS entry fails closed.
    let incomplete_dir = tmp.path().join("rel-incomplete");
    write_verified_release_dir(&incomplete_dir, &rel1);
    fs::remove_file(incomplete_dir.join("bin/onboard-realtime-relay")).unwrap();
    assert!(validate_release_dir(&incomplete_dir).is_err());

    let uncovered_dir = tmp.path().join("rel-uncovered");
    write_verified_release_dir(&uncovered_dir, &rel1);
    let filtered_sums: String = fs::read_to_string(uncovered_dir.join("SHA256SUMS"))
        .unwrap()
        .lines()
        .filter(|l| !l.contains("bin/onboard-deploy"))
        .map(|l| format!("{l}\n"))
        .collect();
    fs::write(uncovered_dir.join("SHA256SUMS"), filtered_sums).unwrap();
    assert!(validate_release_dir(&uncovered_dir).is_err());

    // Upgrade rev 1 -> rev 2 succeeds; re-applying rev 1 without rollback flag fails closed.
    deploy_offline_release(&live_cfg, &rel2_dir, false, |_| Ok(())).expect("apply rev 2");
    assert_eq!(
        load_active_release(&live_cfg.active_release_path()).unwrap(),
        rel2
    );
    assert!(deploy_offline_release(&live_cfg, &rel1_dir, false, |_| Ok(())).is_err());

    // Idempotent re-apply of identical rev 2 succeeds (recovers interrupted applies cleanly).
    deploy_offline_release(&live_cfg, &rel2_dir, false, |_| Ok(())).expect("idempotent re-apply");

    // Explicit rollback back to verified rev 1 succeeds.
    deploy_offline_release(&live_cfg, &rel1_dir, true, |_| Ok(())).expect("rollback rev 1");
    assert_eq!(fs::read_link(live_cfg.current_link()).unwrap(), rel1_dir);
    assert_eq!(
        load_active_release(&live_cfg.active_release_path()).unwrap(),
        rel1
    );

    // Tampered release directory MUST be rejected fail-closed.
    fs::write(rel2_dir.join("bin/robot-app"), b"tampered").unwrap();
    assert!(validate_release_dir(&rel2_dir).is_err());
    assert!(deploy_offline_release(&live_cfg, &rel2_dir, true, |_| Ok(())).is_err());
}

#[test]
fn canonical_symlink_lock_and_read_only_verify_gate() {
    let tmp = TempDir::new().expect("tmp");
    let root = tmp.path().join("root");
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
    write_verified_release_dir(&rel1_dir, &rel1);
    write_verified_release_dir(&rel2_dir, &rel2);

    let cfg = DeployConfig::with_root(root.clone(), false);

    // Uninitialized host: verify fails closed.
    assert!(verify_offline_deploy(&cfg).is_err());

    // atomic_symlink_flip rejects relative target paths fail-closed.
    assert!(
        atomic_symlink_flip(Path::new("relative/release"), &cfg.current_link()).is_err(),
        "atomic_symlink_flip MUST reject non-absolute targets"
    );

    // Non-canonical path containing `..` canonicalizes to an absolute symlink.
    let non_canonical_rel1 = rel2_dir.join("..").join("rel-1");
    deploy_offline_release(&cfg, &non_canonical_rel1, false, |_| Ok(()))
        .expect("deploy via canonicalized path");
    let link_target = fs::read_link(cfg.current_link()).expect("read link");
    assert!(link_target.is_absolute());
    assert_eq!(link_target, fs::canonicalize(&rel1_dir).unwrap());

    let verified = verify_offline_deploy(&cfg).expect("verify clean rel1");
    assert!(verified.ok);
    assert_eq!(verified.revision, 1);
    assert_eq!(verified.catalog_generation, 1);
    assert_eq!(
        verified.platform_digest,
        format_hex_32(&rel1.platform_digest)
    );

    // Exclusive OS DeployLock blocks concurrent apply fail-fast.
    let held_lock = DeployLock::acquire(&cfg.lock_path()).expect("acquire lock");
    let busy_err = deploy_offline_release(&cfg, &rel2_dir, false, |_| Ok(()))
        .expect_err("concurrent deploy must fail while lock is held");
    assert!(
        busy_err.to_string().contains("deploy lock busy"),
        "unexpected lock err: {busy_err}"
    );
    drop(held_lock);

    // Apply rel2 cleanly, then test one-sided and mismatched failures in verify_offline_deploy.
    deploy_offline_release(&cfg, &rel2_dir, false, |_| Ok(())).expect("deploy rel2");
    assert_eq!(
        verify_offline_deploy(&cfg).expect("verify rel2").revision,
        2
    );

    // Case A: current symlink points to rel1 while active-release.bin holds rel2 -> mismatch!
    atomic_symlink_flip(&fs::canonicalize(&rel1_dir).unwrap(), &cfg.current_link()).unwrap();
    assert!(verify_offline_deploy(&cfg).is_err());

    // Case B: missing active-release.bin -> fail closed!
    atomic_symlink_flip(&fs::canonicalize(&rel2_dir).unwrap(), &cfg.current_link()).unwrap();
    fs::remove_file(cfg.active_release_path()).unwrap();
    assert!(verify_offline_deploy(&cfg).is_err());

    // Case C: missing current symlink -> fail closed in both lib and CLI!
    persist_active_release(&cfg.active_release_path(), &rel2).unwrap();
    fs::remove_file(cfg.current_link()).unwrap();
    assert!(verify_offline_deploy(&cfg).is_err());

    let bin = env!("CARGO_BIN_EXE_onboard-deploy");
    let bad_cli = Command::new(bin)
        .args(["verify", "--root", root.to_str().expect("utf8 root")])
        .output()
        .expect("run onboard-deploy verify (broken)");
    assert!(!bad_cli.status.success());

    // Idempotent re-apply of rel2 cleanly restores symlink + active-release.bin -> CLI verify passes!
    deploy_offline_release(&cfg, &rel2_dir, false, |_| Ok(())).expect("idempotent re-apply rel2");
    let ok_cli = Command::new(bin)
        .args(["verify", "--root", root.to_str().expect("utf8 root")])
        .output()
        .expect("run onboard-deploy verify (valid)");
    assert!(
        ok_cli.status.success(),
        "CLI verify must succeed on consistent state: {}",
        String::from_utf8_lossy(&ok_cli.stderr)
    );
    let stdout = String::from_utf8_lossy(&ok_cli.stdout);
    assert!(
        stdout.contains("\"revision\": 2"),
        "unexpected stdout: {stdout}"
    );
}

#[test]
fn optional_agent_host_service_failure_never_blocks_s0_s1_deploy() {
    let dir = TempDir::new().expect("tempdir");
    let root = dir.path().join("deploy-root");
    let cfg = DeployConfig::with_root(root, false);

    let rel_dir = dir.path().join("rel-opt-1");
    let rel = ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: compute_catalog_digest(&[]),
        approval_digest: [0x33; 32],
        catalog_generation: 1,
    };
    write_verified_release_dir(&rel_dir, &rel);

    let mut calls: Vec<Vec<String>> = Vec::new();
    let outcome = deploy_offline_release(&cfg, &rel_dir, false, |args| {
        calls.push(args.iter().map(|s| (*s).to_owned()).collect());
        if args.contains(&"onboard-agent-host.service")
            || args.contains(&"onboard-realtime-relay.service")
        {
            match args[0] {
                "is-enabled" => Ok(()),
                "is-active" => anyhow::bail!("not active"),
                // Simulate optional S2 agent-host / cloud relay stop/start failing.
                _ => anyhow::bail!("simulated optional service failure"),
            }
        } else {
            Ok(())
        }
    })
    .expect("optional S2/relay service failure must never block S0/S1 deploy");

    assert_eq!(outcome.revision, 1);
    assert_eq!(outcome.platform_digest, format_hex_32(&rel.platform_digest));
    // Verify optional services were attempted best-effort both before stop and after S0/S1 start.
    for opt in [
        "onboard-agent-host.service",
        "onboard-realtime-relay.service",
    ] {
        assert!(
            calls.iter().any(|c| c == &["stop", opt]),
            "expected best-effort stop of optional {opt}"
        );
        assert!(
            calls.iter().any(|c| c == &["start", opt]),
            "expected best-effort start of enabled optional {opt}"
        );
    }
    assert!(
        calls
            .iter()
            .any(|c| c == &["is-active", "--quiet", "robot-app.service"]),
        "expected mandatory robot-app service verification"
    );
    assert!(verify_offline_deploy(&cfg).expect("verify ok").ok);
}

#[test]
fn r3_24_custom_deployment_layout_is_validated_and_used() {
    let dir = TempDir::new().expect("tempdir");
    let root = dir.path().join("custom-root");
    let bad_layout = DeploymentLayout {
        current_link_rel: "../escape/current".into(),
        ..DeploymentLayout::default()
    };
    assert!(DeployConfig::with_layout(root.clone(), bad_layout, false).is_err());

    let custom_layout = DeploymentLayout {
        current_link_rel: "srv/robot/current".into(),
        active_release_rel: "var/state/robot/release.bin".into(),
        lock_rel: "var/state/robot/deploy.lock".into(),
        skills_dir_rel: "var/state/robot/skills".into(),
    };
    let cfg = DeployConfig::with_layout(root.clone(), custom_layout, false).expect("valid layout");
    assert_eq!(cfg.current_link(), root.join("srv/robot/current"));
    assert_eq!(
        cfg.active_release_path(),
        root.join("var/state/robot/release.bin")
    );
    assert_eq!(cfg.lock_path(), root.join("var/state/robot/deploy.lock"));

    let rel_dir = dir.path().join("rel-custom-1");
    let rel = ActiveRelease {
        revision: 1,
        platform_digest: [0x51; 32],
        catalog_digest: compute_catalog_digest(&[]),
        approval_digest: [0x53; 32],
        catalog_generation: 1,
    };
    write_verified_release_dir(&rel_dir, &rel);
    deploy_offline_release(&cfg, &rel_dir, false, |_| Ok(())).expect("deploy custom layout");
    assert!(
        verify_offline_deploy(&cfg)
            .expect("verify custom layout")
            .ok
    );
}

#[test]
fn p0_3_atomic_rollback_on_restart_failure_and_verify_skills_catalog() {
    let dir = TempDir::new().expect("tmp");
    let root = dir.path().join("root");
    let cfg = DeployConfig::with_root(root.clone(), false);

    // Prepare a real empty skills directory and match its real catalog_digest.
    let skills_dir = cfg.skills_dir();
    fs::create_dir_all(&skills_dir).expect("mkdir skills");
    let empty_cat = load_skill_catalog(&skills_dir).expect("load empty catalog");

    let rel1_dir = dir.path().join("rel-1");
    let rel2_dir = dir.path().join("rel-2");
    let rel1 = ActiveRelease {
        revision: 1,
        platform_digest: [0x11; 32],
        catalog_digest: empty_cat.catalog_digest(),
        approval_digest: [0x33; 32],
        catalog_generation: 1,
    };
    let rel2 = ActiveRelease {
        revision: 2,
        platform_digest: [0x44; 32],
        catalog_digest: [0x99; 32], // deliberately mismatched with installed skills_dir
        approval_digest: [0x66; 32],
        catalog_generation: 2,
    };
    write_verified_release_dir(&rel1_dir, &rel1);
    write_verified_release_dir(&rel2_dir, &rel2);

    // Apply rev 1 cleanly; verify succeeds including skills catalog digest verification.
    deploy_offline_release(&cfg, &rel1_dir, false, |_| Ok(())).expect("apply rev 1");
    assert!(
        verify_offline_deploy(&cfg)
            .expect("verify rev 1 with skills")
            .ok
    );

    // Attempt upgrade rev 1 -> rev 2 where robot-app.service fails to start -> MUST roll back!
    // P0-09: Verify candidate services are stopped BEFORE `current` symlink flips back to rev 1.
    let mut failed_once = false;
    let mut rollback_calls: Vec<Vec<String>> = Vec::new();
    let canonical_rel2 = fs::canonicalize(&rel2_dir).unwrap();
    let err = deploy_offline_release(&cfg, &rel2_dir, false, |args| {
        rollback_calls.push(args.iter().map(|s| (*s).to_owned()).collect());
        if args == ["start", "robot-app.service"] && !failed_once {
            failed_once = true;
            anyhow::bail!("simulated robot-app crash on rev 2");
        }
        if failed_once && args[0] == "stop" {
            assert_eq!(
                fs::read_link(cfg.current_link()).unwrap(),
                canonical_rel2,
                "candidate services must be stopped BEFORE flipping current symlink back"
            );
        }
        Ok(())
    })
    .expect_err("failed mandatory service start must return error");
    assert!(
        err.to_string().contains("rolled back"),
        "expected rollback diagnostic, got: {err:#}"
    );
    let fail_idx = rollback_calls
        .iter()
        .position(|c| c == &["start", "robot-app.service"])
        .expect("initial start failure");
    let post_fail_stops: Vec<_> = rollback_calls[fail_idx + 1..]
        .iter()
        .filter(|c| c.first().map(String::as_str) == Some("stop"))
        .collect();
    assert!(
        post_fail_stops
            .iter()
            .any(|c| c.as_slice() == ["stop", "robot-core.service"]),
        "rollback must stop candidate robot-core.service before symlink flip"
    );
    assert_eq!(
        fs::read_link(cfg.current_link()).unwrap(),
        fs::canonicalize(&rel1_dir).unwrap(),
        "current symlink must be atomically rolled back to rev 1"
    );
    assert_eq!(
        load_active_release(&cfg.active_release_path()).unwrap(),
        rel1,
        "active-release.bin must be atomically rolled back to rev 1"
    );
    assert!(
        verify_offline_deploy(&cfg)
            .expect("verify restored rev 1")
            .ok
    );

    // Apply rev 2 without start failure, then verify MUST fail closed due to skills_dir digest mismatch!
    deploy_offline_release(&cfg, &rel2_dir, false, |_| Ok(())).expect("apply rev 2");
    assert!(
        verify_offline_deploy(&cfg).is_err(),
        "verify must reject mismatched skills catalog digest"
    );
    assert!(
        verify_offline_deploy_with_skills(&cfg, Some(&skills_dir)).is_err(),
        "explicit skills_dir verification must fail closed on digest mismatch"
    );

    // P0-09a: If stopping candidate mandatory service fails during rollback, MUST fail closed
    // WITHOUT flipping current symlink back while candidate process may still be alive!
    deploy_offline_release(&cfg, &rel1_dir, true, |_| Ok(())).expect("reset to rev 1");
    let mut started_fail = false;
    let stop_fail_err = deploy_offline_release(&cfg, &rel2_dir, false, |args| {
        if args == ["start", "robot-app.service"] && !started_fail {
            started_fail = true;
            anyhow::bail!("simulated rev 2 start failure");
        }
        if started_fail && args == ["stop", "robot-core.service"] {
            anyhow::bail!("simulated candidate stop hang");
        }
        Ok(())
    })
    .expect_err("candidate stop failure during rollback MUST fail closed");
    assert!(
        stop_fail_err
            .to_string()
            .contains("before flipping current symlink"),
        "expected fail-closed symlink-guard error, got: {stop_fail_err:#}"
    );
    assert_eq!(
        fs::read_link(cfg.current_link()).unwrap(),
        canonical_rel2,
        "P0-09: current symlink MUST NOT flip when candidate service stop failed"
    );

    // P0-09b: Rollback MUST run verify_offline_deploy AFTER restoring symlink/active-release and
    // BEFORE restarting previous services (if restored release fails verify, previous services MUST NOT restart).
    let broken_rel1_dir = dir.path().join("rel-1-broken");
    write_verified_release_dir(&broken_rel1_dir, &rel1);
    deploy_offline_release(&cfg, &broken_rel1_dir, true, |_| Ok(())).expect("deploy rel1");
    // Corrupt previous release binary after deploy so rollback verify_offline_deploy will fail.
    fs::write(broken_rel1_dir.join("bin/robot-core"), b"corrupted").unwrap();
    let mut post_fail_starts: Vec<Vec<String>> = Vec::new();
    let mut failed_rel2 = false;
    let verify_gate_err = deploy_offline_release(&cfg, &rel2_dir, false, |args| {
        if args == ["start", "robot-app.service"] && !failed_rel2 {
            failed_rel2 = true;
            anyhow::bail!("simulated rev 2 crash");
        }
        if failed_rel2 && args[0] == "start" {
            post_fail_starts.push(args.iter().map(|s| (*s).to_owned()).collect());
        }
        Ok(())
    })
    .expect_err("rollback must report verify failure");
    assert!(
        verify_gate_err
            .to_string()
            .contains("pre-restart rollback verify failed"),
        "expected pre-restart rollback verify error, got: {verify_gate_err:#}"
    );
    assert!(
        post_fail_starts.is_empty(),
        "P0-09: previous services MUST NOT restart when pre-restart rollback verify fails: {post_fail_starts:?}"
    );

    // P0-09c: Failure in create_dir_all/persist AFTER atomic_symlink_flip MUST roll back symlink!
    let custom_layout = DeploymentLayout {
        current_link_rel: "opt/onboard/current".into(),
        active_release_rel: "blocked_parent/active-release.bin".into(),
        lock_rel: "var/lib/onboard/deploy.lock".into(),
        skills_dir_rel: "var/lib/onboard/skills".into(),
    };
    let parent_file_root = dir.path().join("parent-file-root");
    let pf_cfg =
        DeployConfig::with_layout(parent_file_root.clone(), custom_layout, false).expect("layout");
    fs::create_dir_all(parent_file_root.join("opt/onboard")).unwrap();
    let blocker_path = parent_file_root.join("blocked_parent");
    let pf_err = deploy_offline_release(&pf_cfg, &rel1_dir, false, |args| {
        if args == ["stop", "robot-core.service"] && !blocker_path.exists() {
            fs::write(&blocker_path, b"not a directory").unwrap();
        }
        Ok(())
    })
    .expect_err("create_dir_all failure after symlink flip must error");
    assert!(
        pf_err.to_string().contains("rolled back")
            || pf_err.to_string().contains("persist active release"),
        "expected persist rollback context, got: {pf_err:#}"
    );
    assert!(
        fs::symlink_metadata(pf_cfg.current_link()).is_err(),
        "P0-09: current symlink MUST be rolled back when create_dir_all fails after flip"
    );
}

fn write_test_skill_bundle(
    skills_dir: &Path,
    skill_id: &str,
    model_bytes: &[u8],
    contract_bytes: &[u8],
    profile_bytes: &[u8],
    physical_effect_passed: bool,
    board_motion_allowed: bool,
) -> [u8; 32] {
    let model_sha = canonical_digest_bytes(model_bytes);
    let contract_sha = canonical_digest_bytes(contract_bytes);
    let profile_sha = canonical_digest_bytes(profile_bytes);
    let entry = SkillEntry {
        identity: Some(SkillIdentity {
            publisher: "mimicverse.ai".into(),
            skill_id: skill_id.into(),
            version: "0.6.0".into(),
            operating_scope: SCOPE_DECLARATIVE_POLICY.into(),
        }),
        contract: Some(SkillContract {
            id: format!("{skill_id}.contract.v1"),
            version: "0.6.0".into(),
            max_sample_age_ms: 200,
            max_runtime_ms: 10_000,
            ..SkillContract::default()
        }),
        metadata: Some(EntryMetadata {
            display_name: skill_id.into(),
            description: format!("Test skill {skill_id}"),
            maturity: "stable".into(),
            experimental: false,
            voice_visible: true,
            required_warnings: vec![],
            provenance: "test-v0.6.0".into(),
        }),
        evidence_contract: Some(EvidenceContract {
            family: PhysicalEvidenceFamily::TerminalPostureV1 as i32,
            min_body_height_m: Some(0.4),
            max_body_height_m: Some(0.7),
            ..EvidenceContract::default()
        }),
        policy: Some(DeclarativePolicy {
            policy_io_contract: Some(PolicyIoContractRef {
                contract_id: format!("{skill_id}_io"),
                canonical_sha256: contract_sha.to_vec(),
                period_ms: 20,
                action_dim: 2,
                observation_dim: 8,
            }),
            entry_pose: Some(EntryPoseRef {
                pose_id: "home".into(),
                pose_sha256: vec![0x22; 32],
                joint_positions_rad: vec![0.0, 0.0],
            }),
            receiver_skill_id: None,
            control_profile_digest: profile_sha.to_vec(),
            model_artifact_ref: Some(ArtifactRef {
                role: "model_onnx".into(),
                path: "model.onnx".into(),
                media_type: "application/onnx".into(),
                sha256: model_sha.to_vec(),
                size_bytes: model_bytes.len() as u64,
            }),
            reference_artifact_ref: None,
            phase_ramp_duration_ms: 0,
            history_reset_slots: None,
            inference_latency_slots: None,
        }),
        artifacts: vec![ArtifactRef {
            role: "control_profile".into(),
            path: "control_profile.json".into(),
            media_type: "application/json".into(),
            sha256: profile_sha.to_vec(),
            size_bytes: profile_bytes.len() as u64,
        }],
    };
    let (_, entry_digest) = canonical_encode_and_digest(&entry);
    let verification = VerificationReport {
        entry_digest: entry_digest.to_vec(),
        board_motion_allowed,
        test_evidence_sha256: vec![0x99; 32],
        passed: physical_effect_passed,
        verifier_id: "test-verifier".into(),
        verified_at_utc_ms: 1_700_000_000_000,
        verified_world: Some(WorldIdentity {
            mode: WorldMode::CanonicalSim as i32,
            effective_world_sha256: vec![0x44; 32],
        }),
        physical_effect_passed,
    };
    let mut artifacts = std::collections::BTreeMap::new();
    artifacts.insert("model.onnx".into(), model_bytes.to_vec());
    artifacts.insert("control_profile.json".into(), profile_bytes.to_vec());
    let bundle = SkillBundle::build(entry, verification, artifacts).expect("build test bundle");
    let tar_bytes = bundle.to_tar_bytes().expect("encode skill bundle tar");
    fs::write(skills_dir.join(format!("{skill_id}.skill")), tar_bytes).expect("write .skill");
    entry_digest
}

#[test]
fn p0_3_seal_board_release_generates_verified_active_release_and_core_config() {
    let dir = TempDir::new().expect("tmp");
    let topo_path = dir.path().join("topology.json");
    let limits_path = dir.path().join("limits.json");
    let cal_path = dir.path().join("calibration.json");
    let skills_dir = dir.path().join("skills");
    let skill_sub = skills_dir.join("walk");
    fs::create_dir_all(&skill_sub).expect("mkdir skill");

    let topo_json = serde_json::json!({
        "schema_version": 1,
        "control_hz": 50,
        "body_joints_count": 2,
        "joints": [
            { "name": "hip_l", "domain": "body", "assembly_index": 0, "min_rad": -1.5, "max_rad": 1.5 },
            { "name": "hip_r", "domain": "body", "assembly_index": 1, "min_rad": -1.5, "max_rad": 1.5 },
            { "name": "head_yaw", "domain": "gimbal", "assembly_index": 2, "role": "yaw", "min_deg": -60.0, "max_deg": 60.0 }
        ]
    });
    let limits_json = serde_json::json!({
        "body_joints": [
            { "joint": "hip_l", "assembly_index": 0, "min_rad": -1.2, "max_rad": 1.2 },
            { "joint": "hip_r", "assembly_index": 1, "min_rad": -1.2, "max_rad": 1.2 }
        ],
        "actuation": {
            "kp_gain": 40.0,
            "kd_gain": 4.0
        }
    });
    fs::write(&topo_path, serde_json::to_vec_pretty(&topo_json).unwrap()).unwrap();
    fs::write(
        &limits_path,
        serde_json::to_vec_pretty(&limits_json).unwrap(),
    )
    .unwrap();
    fs::write(&cal_path, br#"{"offsets":[0.0,0.0]}"#).unwrap();

    let model_bytes = b"fake-onnx-model-bytes";
    let contract_bytes = br#"{"schema_version":1}"#;
    let profile_bytes = serde_json::to_vec_pretty(&serde_json::json!({
        "actuation": { "kp_gain": 20.0, "kd_gain": 2.0 },
        "protection": {
            "stop_settling_velocity_rad_per_s": 0.04,
            "settled_confirm_ms": 1200
        }
    }))
    .unwrap();
    fs::write(skill_sub.join("policy.onnx"), model_bytes).unwrap();
    fs::write(skill_sub.join("io_contract.json"), contract_bytes).unwrap();
    fs::write(skill_sub.join("control_profile.json"), &profile_bytes).unwrap();

    let model_sha: [u8; 32] = Sha256::digest(model_bytes).into();
    let contract_sha: [u8; 32] = Sha256::digest(contract_bytes).into();
    let approval_hex = "aa".repeat(32);
    let entry_digest = write_test_skill_bundle(
        &skills_dir,
        "walk",
        model_bytes,
        contract_bytes,
        &profile_bytes,
        true,
        true,
    );
    let entry_hex = format_hex_32(&entry_digest);
    fs::write(
        skills_dir.join("control-manifest.json"),
        serde_json::to_vec_pretty(&serde_json::json!({
            "approval_digest_sha256": approval_hex,
            "catalog_generation": 3,
            "policies": [{
                "policy_id": "walk",
                "model_path": "walk/policy.onnx",
                "contract_path": "walk/io_contract.json",
                "entry_digest_sha256": entry_hex,
                "model_sha256": format_hex_32(&model_sha),
                "contract_sha256": format_hex_32(&contract_sha),
                "board_motion_allowed": true
            }]
        }))
        .unwrap(),
    )
    .unwrap();

    let out_release = dir.path().join("out/active-release.bin");
    let out_core = dir.path().join("out/robot-core.json");
    let cfg = SealReleaseConfig::board_defaults(
        topo_path.clone(),
        limits_path.clone(),
        cal_path.clone(),
        skills_dir.clone(),
        7,
        out_release.clone(),
        out_core.clone(),
    );
    let outcome = seal_board_release(&cfg).expect("seal board release");
    assert!(outcome.ok);
    assert_eq!(outcome.revision, 7);
    assert_eq!(outcome.catalog_generation, 3);
    assert_eq!(outcome.joint_count, 2);
    assert!(outcome.enable_gimbal);
    assert_eq!(outcome.policy_count, 1);
    assert!(!outcome.trial_override);
    assert_eq!(
        outcome.manifest_approval_digest.as_deref(),
        Some(approval_hex.as_str())
    );

    let loaded_rel = load_active_release(&out_release).expect("load active-release.bin");
    assert_eq!(loaded_rel.revision, 7);
    assert_eq!(loaded_rel.catalog_generation, 3);
    let expected_preimage = encode_platform_digest_preimage(
        &Sha256::digest(fs::read(&topo_path).unwrap()).into(),
        &Sha256::digest(fs::read(&cal_path).unwrap()).into(),
        &Sha256::digest(fs::read(&limits_path).unwrap()).into(),
        20_000_000,
    );
    let expected_plat: [u8; 32] = Sha256::digest(expected_preimage).into();
    assert_eq!(loaded_rel.platform_digest, expected_plat);

    let core_cfg: CoreConfig =
        serde_json::from_slice(&fs::read(&out_core).unwrap()).expect("parse CoreConfig");
    assert_eq!(core_cfg.target_domain, TargetDomain::Board);
    assert!(!core_cfg.trial_override);
    let expected_verified_approval = compute_approval_digest_v1(
        &loaded_rel.platform_digest,
        &loaded_rel.catalog_digest,
        &core_cfg.timing,
        &core_cfg.policies,
        false,
    )
    .expect("compute v1 approval");
    assert_eq!(loaded_rel.approval_digest, expected_verified_approval);
    assert_eq!(
        core_cfg.approval_digest_sha256,
        format_hex_32(&loaded_rel.approval_digest)
    );
    assert!(core_cfg.require_rt_scheduling);
    assert!(core_cfg.enable_gimbal);
    assert_eq!(core_cfg.joint_names, vec!["hip_l", "hip_r"]);
    assert_eq!(core_cfg.timing.settle_timeout_ms, 1200);
    assert_eq!(core_cfg.policies.len(), 1);
    let act = core_cfg.policies[0]
        .default_actuation
        .expect("projected default_actuation");
    assert!((act.kp_scale.unwrap() - 0.5).abs() < 1e-6);
    assert!((act.kd_scale.unwrap() - 0.5).abs() < 1e-6);

    // Verify CLI --calibration-sha256, body_joints[].base_kp/base_kd fallback, and --control-manifest.
    let per_joint_limits_path = dir.path().join("limits-per-joint.json");
    let per_joint_limits = serde_json::json!({
        "body_joints": [
            { "joint": "hip_l", "assembly_index": 0, "min_rad": -1.2, "max_rad": 1.2, "base_kp": 8.0, "base_kd": 5.0 },
            { "joint": "hip_r", "assembly_index": 1, "min_rad": -1.2, "max_rad": 1.2, "base_kp": 8.0, "base_kd": 5.0 }
        ]
    });
    fs::write(
        &per_joint_limits_path,
        serde_json::to_vec_pretty(&per_joint_limits).unwrap(),
    )
    .unwrap();
    let alt_manifest = dir.path().join("alt-control-manifest.json");
    fs::copy(skills_dir.join("control-manifest.json"), &alt_manifest).unwrap();
    let out_release_2 = dir.path().join("out2/active-release.bin");
    let out_core_2 = dir.path().join("out2/robot-core.json");
    let cal_hex = "cc".repeat(32);

    let bin = env!("CARGO_BIN_EXE_onboard-deploy");
    let cli = Command::new(bin)
        .args([
            "seal-release",
            "--topology",
            topo_path.to_str().unwrap(),
            "--limits",
            per_joint_limits_path.to_str().unwrap(),
            "--calibration-sha256",
            &cal_hex,
            "--skills-dir",
            skills_dir.to_str().unwrap(),
            "--control-manifest",
            alt_manifest.to_str().unwrap(),
            "--revision",
            "8",
            "--output-release",
            out_release_2.to_str().unwrap(),
            "--output-core-config",
            out_core_2.to_str().unwrap(),
        ])
        .output()
        .expect("run onboard-deploy seal-release with --calibration-sha256");
    assert!(
        cli.status.success(),
        "seal-release CLI failed: {}",
        String::from_utf8_lossy(&cli.stderr)
    );
    let core2: CoreConfig =
        serde_json::from_slice(&fs::read(&out_core_2).unwrap()).expect("parse CoreConfig 2");
    assert_eq!(core2.calibration_sha256, cal_hex);
    let act2 = core2.policies[0].default_actuation.expect("act2");
    assert!((act2.kp_scale.unwrap() - 2.5).abs() < 1e-6); // 20.0 / 8.0
    assert!((act2.kd_scale.unwrap() - 0.4).abs() < 1e-6); // 2.0 / 5.0

    // P0-04: Unverified .skill (board_motion_allowed=false in verification.pb) MUST fail closed
    // without --allow-board-trial, and succeed with distinct domain-separated approval_digest
    // when --allow-board-trial is explicitly passed.
    let trial_skills = dir.path().join("trial-skills");
    fs::create_dir_all(trial_skills.join("walk")).unwrap();
    fs::write(trial_skills.join("walk/policy.onnx"), model_bytes).unwrap();
    fs::write(trial_skills.join("walk/io_contract.json"), contract_bytes).unwrap();
    fs::copy(
        skill_sub.join("control_profile.json"),
        trial_skills.join("walk/control_profile.json"),
    )
    .unwrap();
    let unverified_entry = write_test_skill_bundle(
        &trial_skills,
        "walk",
        model_bytes,
        contract_bytes,
        &profile_bytes,
        true,
        false,
    );
    fs::write(
        trial_skills.join("control-manifest.json"),
        serde_json::to_vec_pretty(&serde_json::json!({
            "approval_digest_sha256": approval_hex,
            "catalog_generation": 4,
            "policies": [{
                "policy_id": "walk",
                "model_path": "walk/policy.onnx",
                "contract_path": "walk/io_contract.json",
                "entry_digest_sha256": format_hex_32(&unverified_entry),
                "model_sha256": format_hex_32(&model_sha),
                "contract_sha256": format_hex_32(&contract_sha),
                "board_motion_allowed": true
            }]
        }))
        .unwrap(),
    )
    .unwrap();
    let out_trial_rel = dir.path().join("out-trial/active-release.bin");
    let out_trial_core = dir.path().join("out-trial/robot-core.json");
    let mut trial_cfg = SealReleaseConfig::board_defaults(
        topo_path.clone(),
        limits_path.clone(),
        cal_path.clone(),
        trial_skills.clone(),
        9,
        out_trial_rel.clone(),
        out_trial_core.clone(),
    );
    let rej = seal_board_release(&trial_cfg)
        .expect_err("unverified skill MUST fail closed without allow_board_trial");
    assert!(rej.to_string().contains("--allow-board-trial"), "err={rej}");

    trial_cfg.allow_board_trial = true;
    let trial_out = seal_board_release(&trial_cfg).expect("explicit trial override succeeds");
    assert!(trial_out.trial_override);
    let trial_rel = load_active_release(&out_trial_rel).unwrap();
    let trial_core: CoreConfig =
        serde_json::from_slice(&fs::read(&out_trial_core).unwrap()).unwrap();
    assert!(trial_core.trial_override);
    let expected_trial_approval = compute_approval_digest_v1(
        &trial_rel.platform_digest,
        &trial_rel.catalog_digest,
        &trial_core.timing,
        &trial_core.policies,
        true,
    )
    .expect("compute v1 trial approval");
    let expected_non_trial_approval = compute_approval_digest_v1(
        &trial_rel.platform_digest,
        &trial_rel.catalog_digest,
        &trial_core.timing,
        &trial_core.policies,
        false,
    )
    .expect("compute v1 non-trial approval");
    assert_eq!(trial_rel.approval_digest, expected_trial_approval);
    assert_ne!(
        expected_trial_approval, expected_non_trial_approval,
        "trial approval_digest MUST be domain-separated from verified digest"
    );
    assert_eq!(trial_core.approval_digest_sha256, trial_out.approval_digest);
    assert_eq!(
        format_hex_32(&trial_rel.approval_digest),
        trial_out.approval_digest
    );

    // P0-03: Tampering unpacked control_profile.json relative to .skill archive MUST fail closed.
    fs::write(
        trial_skills.join("walk/control_profile.json"),
        br#"{"actuation":{"kp_gain":20.0,"kd_gain":2.0},"protection":{"stop_settling_velocity_rad_per_s":9.9,"settled_confirm_ms":9999}}"#,
    )
    .unwrap();
    let tamper_err = seal_board_release(&trial_cfg)
        .expect_err("tampered unpacked control_profile.json must fail closed");
    assert!(
        tamper_err
            .to_string()
            .contains("disagrees with verified .skill archive"),
        "unexpected err: {tamper_err:#}"
    );
    fs::write(
        trial_skills.join("walk/control_profile.json"),
        &profile_bytes,
    )
    .unwrap();

    // P0-01: Formal evaluation failure (`physical_effect_passed=false`) MUST be rejected even under
    // `--allow-board-trial` unless explicitly opted in via `allow_unverified_skills`.
    let fail_skills = dir.path().join("failed-eval-skills");
    fs::create_dir_all(fail_skills.join("prone_recover")).unwrap();
    fs::write(fail_skills.join("prone_recover/policy.onnx"), model_bytes).unwrap();
    fs::write(
        fail_skills.join("prone_recover/io_contract.json"),
        contract_bytes,
    )
    .unwrap();
    fs::write(
        fail_skills.join("prone_recover/control_profile.json"),
        &profile_bytes,
    )
    .unwrap();
    let failed_entry = write_test_skill_bundle(
        &fail_skills,
        "prone_recover",
        model_bytes,
        contract_bytes,
        &profile_bytes,
        false,
        false,
    );
    fs::write(
        fail_skills.join("control-manifest.json"),
        serde_json::to_vec_pretty(&serde_json::json!({
            "approval_digest_sha256": approval_hex,
            "catalog_generation": 5,
            "policies": [{
                "policy_id": "prone_recover",
                "model_path": "prone_recover/policy.onnx",
                "contract_path": "prone_recover/io_contract.json",
                "entry_digest_sha256": format_hex_32(&failed_entry),
                "model_sha256": format_hex_32(&model_sha),
                "contract_sha256": format_hex_32(&contract_sha),
                "board_motion_allowed": true
            }]
        }))
        .unwrap(),
    )
    .unwrap();
    let mut fail_cfg = SealReleaseConfig::board_defaults(
        topo_path.clone(),
        limits_path.clone(),
        cal_path.clone(),
        fail_skills,
        10,
        dir.path().join("out-fail/active-release.bin"),
        dir.path().join("out-fail/robot-core.json"),
    );
    fail_cfg.allow_board_trial = true;
    let eval_rej = seal_board_release(&fail_cfg)
        .expect_err("generic --allow-board-trial must reject formal-eval failed skill");
    assert!(
        eval_rej.to_string().contains("--allow-unverified-skill"),
        "unexpected err: {eval_rej:#}"
    );
    fail_cfg
        .allow_unverified_skills
        .insert("prone_recover".into());
    assert!(
        seal_board_release(&fail_cfg)
            .expect("explicit per-skill opt-in succeeds")
            .ok
    );
}
