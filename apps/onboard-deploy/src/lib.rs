// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Offline atomic release deployer and verifier for Onboard `v0.6.0`.
//!
//! Offline upgrade flow (fully idempotent — re-running `apply` cleanly completes any interruption):
//! 1. Canonicalize `release_dir` and verify `SHA256SUMS`, required binaries, and `active-release.bin`.
//! 2. Acquire exclusive OS flock (`deploy.lock`) and enforce monotonic revision (unless `rollback`).
//! 3. Stop services in reverse dependency order, atomically flip the `current` symlink,
//!    persist `active-release.bin` (`tmp -> fsync -> rename -> dir_fsync`), and start/verify services.

#![forbid(unsafe_code)]

pub mod seal;
mod seal_policy;

use std::{
    collections::BTreeSet,
    fs::{self, File, OpenOptions, TryLockError},
    io::{self, Read},
    os::unix::fs::symlink,
    path::{Component, Path, PathBuf},
    process::Command,
    sync::atomic::{AtomicU64, Ordering},
};

use anyhow::{Context, Result, bail, ensure};
use onboard_hardware_sdk::{
    hex::format_hex_32,
    release::{
        ActiveRelease, load_active_release, persist_active_release, verify_monotonic_revision,
    },
};
use onboard_skill_sdk::{compute_catalog_digest, load_skill_catalog_verified};
use serde::Serialize;
use sha2::{Digest, Sha256};

static SYMLINK_SEQ: AtomicU64 = AtomicU64::new(0);

/// Resident mandatory S0/S1 Onboard services in startup dependency order (stopped in reverse).
pub const DEFAULT_SERVICES: &[&str] = &[
    "onboard-hal.service",
    "onboard-media.service",
    "robot-core.service",
    "robot-app.service",
];

/// Optional S2/cloud services managed best-effort: only restarted when active or enabled, and
/// startup failure NEVER blocks S0/S1 local control.
pub const OPTIONAL_SERVICES: &[&str] = &[
    "onboard-realtime-relay.service",
    "onboard-agent-host.service",
];

/// Required files in an assembled real-robot release directory.
pub const REQUIRED_RELEASE_FILES: &[&str] = &[
    "bin/robot-core",
    "bin/robot-app",
    "bin/onboard-realtime-relay",
    "bin/onboard-deploy",
    "active-release.bin",
];

/// Exclusive OS-enforced lock guard spanning live `apply` and `rollback` mutations.
pub struct DeployLock {
    file: File,
}

impl Drop for DeployLock {
    fn drop(&mut self) {
        let _ = self.file.unlock();
    }
}

impl DeployLock {
    /// Acquires an exclusive non-blocking OS flock on `lock_path`, failing fast if busy.
    pub fn acquire(lock_path: &Path) -> Result<Self> {
        if let Some(parent) = lock_path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)
                .with_context(|| format!("create deploy lock dir {}", parent.display()))?;
        }
        let file = OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .truncate(false)
            .open(lock_path)
            .with_context(|| format!("open deploy lock {}", lock_path.display()))?;
        match file.try_lock() {
            Ok(()) => Ok(Self { file }),
            Err(TryLockError::WouldBlock) => {
                bail!(
                    "deploy lock busy: another onboard-deploy operation holds {}",
                    lock_path.display()
                );
            }
            Err(TryLockError::Error(e)) => {
                Err(e).with_context(|| format!("acquire deploy lock {}", lock_path.display()))
            }
        }
    }
}

/// Relative deployment filesystem layout beneath `DeployConfig::root`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DeploymentLayout {
    pub current_link_rel: PathBuf,
    pub active_release_rel: PathBuf,
    pub lock_rel: PathBuf,
    pub skills_dir_rel: PathBuf,
}

impl Default for DeploymentLayout {
    fn default() -> Self {
        Self {
            current_link_rel: PathBuf::from("opt/onboard/current"),
            active_release_rel: PathBuf::from("var/lib/onboard/active-release.bin"),
            lock_rel: PathBuf::from("var/lib/onboard/deploy.lock"),
            skills_dir_rel: PathBuf::from("var/lib/onboard/skills"),
        }
    }
}

impl DeploymentLayout {
    /// Validates that every configured layout path is a clean non-empty relative path without `..`.
    pub fn validate(&self) -> Result<()> {
        for (label, path) in [
            ("current_link_rel", &self.current_link_rel),
            ("active_release_rel", &self.active_release_rel),
            ("lock_rel", &self.lock_rel),
            ("skills_dir_rel", &self.skills_dir_rel),
        ] {
            ensure!(
                !path.as_os_str().is_empty()
                    && !path.is_absolute()
                    && path.components().all(|c| matches!(c, Component::Normal(_))),
                "deployment layout {label} must be a clean relative path: {}",
                path.display()
            );
        }
        Ok(())
    }
}

#[derive(Clone, Debug)]
pub struct DeployConfig {
    pub root: PathBuf,
    pub layout: DeploymentLayout,
    pub dry_run: bool,
}

impl DeployConfig {
    pub fn with_root(root: PathBuf, dry_run: bool) -> Self {
        Self {
            root,
            layout: DeploymentLayout::default(),
            dry_run,
        }
    }

    pub fn with_layout(root: PathBuf, layout: DeploymentLayout, dry_run: bool) -> Result<Self> {
        layout.validate()?;
        Ok(Self {
            root,
            layout,
            dry_run,
        })
    }

    pub fn current_link(&self) -> PathBuf {
        self.root.join(&self.layout.current_link_rel)
    }

    pub fn active_release_path(&self) -> PathBuf {
        self.root.join(&self.layout.active_release_rel)
    }

    pub fn lock_path(&self) -> PathBuf {
        self.root.join(&self.layout.lock_rel)
    }

    pub fn skills_dir(&self) -> PathBuf {
        self.root.join(&self.layout.skills_dir_rel)
    }
}

/// Verified release summary returned by `apply`, `rollback`, and `verify`.
#[derive(Clone, Debug, Eq, PartialEq, Serialize)]
pub struct DeployOutcome {
    pub ok: bool,
    pub dry_run: bool,
    pub release_dir: String,
    pub revision: u64,
    pub catalog_generation: u64,
    pub platform_digest: String,
    pub catalog_digest: String,
    pub approval_digest: String,
}

impl DeployOutcome {
    pub fn from_release(release_dir: &Path, dry_run: bool, rel: &ActiveRelease) -> Self {
        Self {
            ok: true,
            dry_run,
            release_dir: release_dir.display().to_string(),
            revision: rel.revision,
            catalog_generation: rel.catalog_generation,
            platform_digest: format_hex_32(&rel.platform_digest),
            catalog_digest: format_hex_32(&rel.catalog_digest),
            approval_digest: format_hex_32(&rel.approval_digest),
        }
    }
}

/// Runs a real `systemctl` command, failing closed on non-zero exit.
pub fn run_systemctl_bin(systemctl_bin: &Path, args: &[&str]) -> Result<()> {
    let joined = args.join(" ");
    let status = Command::new(systemctl_bin)
        .args(args)
        .status()
        .with_context(|| format!("failed to start {} {joined}", systemctl_bin.display()))?;
    ensure!(
        status.success(),
        "systemctl {joined} failed with status {status}"
    );
    Ok(())
}

/// Fsyncs a directory descriptor (fail-closed on I/O error).
pub fn sync_dir(dir: &Path) -> Result<()> {
    File::open(dir)
        .with_context(|| format!("failed to open directory {}", dir.display()))?
        .sync_all()
        .with_context(|| format!("failed to sync directory {}", dir.display()))
}

/// Atomically flips `link_path` to an absolute canonical `target` via temp symlink + `rename`
/// + parent `dir_fsync`.
pub fn atomic_symlink_flip(target: &Path, link_path: &Path) -> Result<()> {
    atomic_symlink_flip_with_sync(target, link_path, sync_dir)
}

fn atomic_symlink_flip_with_sync<S>(target: &Path, link_path: &Path, mut sync_fn: S) -> Result<()>
where
    S: FnMut(&Path) -> Result<()>,
{
    ensure!(
        target.is_absolute(),
        "symlink target must be an absolute canonical path: {}",
        target.display()
    );
    let parent = link_path
        .parent()
        .ok_or_else(|| anyhow::anyhow!("symlink path has no parent directory"))?;
    fs::create_dir_all(parent)
        .with_context(|| format!("failed to create directory {}", parent.display()))?;
    let seq = SYMLINK_SEQ.fetch_add(1, Ordering::Relaxed);
    let base = link_path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("current");
    let tmp = parent.join(format!(".{base}.tmp.{}.{seq}", std::process::id()));
    if fs::symlink_metadata(&tmp).is_ok() {
        let _ = fs::remove_file(&tmp);
    }
    symlink(target, &tmp).with_context(|| {
        format!(
            "failed to create symlink {} -> {}",
            tmp.display(),
            target.display()
        )
    })?;
    if let Err(e) = fs::rename(&tmp, link_path) {
        let _ = fs::remove_file(&tmp);
        return Err(e).with_context(|| {
            format!(
                "failed to replace release symlink at {}",
                link_path.display()
            )
        });
    }
    sync_fn(parent)
}

fn sha256_file_hex(path: &Path) -> Result<String> {
    let meta = fs::symlink_metadata(path)
        .with_context(|| format!("failed to inspect file {}", path.display()))?;
    ensure!(
        meta.file_type().is_file(),
        "expected regular file (symlinks forbidden): {}",
        path.display()
    );
    let mut file =
        File::open(path).with_context(|| format!("failed to open file {}", path.display()))?;
    let mut hasher = Sha256::new();
    let mut buf = [0u8; 16 * 1024];
    loop {
        let n = file.read(&mut buf)?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
    }
    let out: [u8; 32] = hasher.finalize().into();
    Ok(format_hex_32(&out))
}

/// Verifies `SHA256SUMS`, required runtime binaries, and `active-release.bin` inside `release_dir`.
pub fn validate_release_dir(release_dir: &Path) -> Result<ActiveRelease> {
    ensure!(
        release_dir.is_dir(),
        "release directory does not exist: {}",
        release_dir.display()
    );
    let sums_path = release_dir.join("SHA256SUMS");
    let raw =
        fs::read_to_string(&sums_path).with_context(|| format!("read {}", sums_path.display()))?;
    let mut verified_files: BTreeSet<String> = BTreeSet::new();
    for (idx, line) in raw.lines().enumerate() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let mut parts = trimmed.split_whitespace();
        let Some(expected) = parts.next() else {
            bail!("SHA256SUMS line {} missing digest", idx + 1);
        };
        let Some(rel) = parts.next() else {
            bail!("SHA256SUMS line {} missing path", idx + 1);
        };
        let rel_path = Path::new(rel);
        ensure!(
            !rel_path.is_absolute()
                && rel_path
                    .components()
                    .all(|c| matches!(c, Component::Normal(_))),
            "SHA256SUMS line {} has unsafe path '{rel}'",
            idx + 1
        );
        let actual = sha256_file_hex(&release_dir.join(rel_path))?;
        ensure!(
            actual.eq_ignore_ascii_case(expected),
            "SHA256SUMS mismatch for '{rel}' (expected {expected}, got {actual})"
        );
        verified_files.insert(rel.to_owned());
    }
    ensure!(
        !verified_files.is_empty(),
        "SHA256SUMS contains no file entries"
    );
    for req_file in REQUIRED_RELEASE_FILES {
        ensure!(
            verified_files.contains(*req_file),
            "SHA256SUMS missing digest entry for required artifact {req_file}"
        );
    }
    let rel_path = release_dir.join("active-release.bin");
    load_active_release(&rel_path)
        .with_context(|| format!("invalid active-release.bin at {}", rel_path.display()))
}

/// Applies (`allow_rollback = false`) or rolls back (`allow_rollback = true`) a verified offline release.
///
/// Every mutation step (`stop`, atomic symlink swap, atomic `active-release.bin` persistence, `start`)
/// is idempotent, so re-running `apply` cleanly recovers from any interruption.
pub fn deploy_offline_release<F>(
    cfg: &DeployConfig,
    release_dir: &Path,
    allow_rollback: bool,
    run_systemctl: F,
) -> Result<DeployOutcome>
where
    F: FnMut(&[&str]) -> Result<()>,
{
    deploy_offline_release_with_options(cfg, release_dir, allow_rollback, true, run_systemctl)
}

/// Like [`deploy_offline_release`], allowing outer orchestrators (`build/deploy_board.py`) to
/// defer restarting the previous release on rollback (`restart_on_rollback = false`) until staged
/// companion assets (`skills`, `robot-core.json`, BSP daemons) have also been restored.
pub fn deploy_offline_release_with_options<F>(
    cfg: &DeployConfig,
    release_dir: &Path,
    allow_rollback: bool,
    restart_on_rollback: bool,
    run_systemctl: F,
) -> Result<DeployOutcome>
where
    F: FnMut(&[&str]) -> Result<()>,
{
    deploy_offline_release_with_sync(
        cfg,
        release_dir,
        allow_rollback,
        restart_on_rollback,
        run_systemctl,
        sync_dir,
    )
}

fn deploy_offline_release_with_sync<F, S>(
    cfg: &DeployConfig,
    release_dir: &Path,
    allow_rollback: bool,
    restart_on_rollback: bool,
    mut run_systemctl: F,
    mut sync_fn: S,
) -> Result<DeployOutcome>
where
    F: FnMut(&[&str]) -> Result<()>,
    S: FnMut(&Path) -> Result<()>,
{
    let canonical_dir = fs::canonicalize(release_dir).with_context(|| {
        format!(
            "failed to resolve release directory {}",
            release_dir.display()
        )
    })?;
    let candidate = validate_release_dir(&canonical_dir)?;

    let _lock = (!cfg.dry_run)
        .then(|| DeployLock::acquire(&cfg.lock_path()))
        .transpose()?;

    let active_path = cfg.active_release_path();
    let current = match load_active_release(&active_path) {
        Ok(rel) => Some(rel),
        Err(e) if e.kind() == io::ErrorKind::NotFound => None,
        Err(e) => return Err(e).context("corrupt current active-release.bin"),
    };
    if !allow_rollback && let Some(cur) = current.as_ref() {
        verify_monotonic_revision(Some(cur), &candidate)
            .map_err(|e| anyhow::anyhow!("non-monotonic upgrade rejected: {e}"))?;
    }

    if cfg.dry_run {
        return Ok(DeployOutcome::from_release(
            &canonical_dir,
            true,
            &candidate,
        ));
    }

    let prev_link_target = fs::read_link(cfg.current_link()).ok();
    let prev_active_optional: Vec<&str> = OPTIONAL_SERVICES
        .iter()
        .copied()
        .filter(|svc| run_systemctl(&["is-active", "--quiet", svc]).is_ok())
        .collect();

    for opt_svc in OPTIONAL_SERVICES {
        if prev_active_optional.contains(opt_svc)
            || run_systemctl(&["is-enabled", "--quiet", opt_svc]).is_ok()
        {
            let _ = run_systemctl(&["stop", opt_svc]);
        }
    }
    let mut stopped_default: Vec<&str> = Vec::new();
    for svc in DEFAULT_SERVICES.iter().rev() {
        if let Err(stop_err) = run_systemctl(&["stop", svc]) {
            for prev_svc in stopped_default.iter().rev() {
                let _ = run_systemctl(&["start", prev_svc]);
            }
            for opt_svc in &prev_active_optional {
                let _ = run_systemctl(&["start", opt_svc]);
            }
            return Err(stop_err.context(format!("failed to stop mandatory service {svc}")));
        }
        stopped_default.push(svc);
    }
    // P0-09: Treat ANY error from `atomic_symlink_flip` (including `sync_dir` failing AFTER
    // `fs::rename` already replaced `current`) or `persist_active_release` as post-mutation
    // so rollback always restores symlink + active-release.bin and verifies BEFORE restart.
    let mutate_res: Result<()> = (|| {
        atomic_symlink_flip_with_sync(&canonical_dir, &cfg.current_link(), &mut sync_fn)
            .context("failed to flip current symlink")?;
        if let Some(parent) = active_path.parent() {
            fs::create_dir_all(parent)
                .with_context(|| format!("failed to create directory {}", parent.display()))?;
        }
        persist_active_release(&active_path, &candidate).with_context(|| {
            format!(
                "failed to write active release at {}",
                active_path.display()
            )
        })
    })();
    if let Err(err) = mutate_res {
        let mut recovery_issues: Vec<String> = Vec::new();
        // P0-09: Re-read disk state in case atomic rename succeeded before dir_fsync failed.
        match load_active_release(&active_path) {
            Ok(on_disk) if on_disk == candidate => {
                if let Some(ref prev_rel) = current {
                    if let Err(e) = persist_active_release(&active_path, prev_rel) {
                        recovery_issues.push(format!("restore active-release.bin: {e}"));
                    }
                } else if let Err(e) = fs::remove_file(&active_path)
                    && e.kind() != io::ErrorKind::NotFound
                {
                    recovery_issues.push(format!("remove active-release.bin: {e}"));
                }
            }
            Ok(_) => {}
            Err(e) if e.kind() == io::ErrorKind::NotFound => {
                if let Some(ref prev_rel) = current
                    && let Err(re) = persist_active_release(&active_path, prev_rel)
                {
                    recovery_issues.push(format!("re-create previous active-release.bin: {re}"));
                }
            }
            Err(e) => {
                recovery_issues.push(format!("re-read active-release.bin after failure: {e}"));
            }
        }
        if let Some(ref prev_target) = prev_link_target {
            if let Err(e) = atomic_symlink_flip(prev_target, &cfg.current_link()) {
                recovery_issues.push(format!("restore current symlink: {e}"));
            }
        } else if let Err(e) = fs::remove_file(cfg.current_link())
            && e.kind() != io::ErrorKind::NotFound
        {
            recovery_issues.push(format!("remove current symlink: {e}"));
        }
        if restart_on_rollback && prev_link_target.is_some() {
            if let Err(e) = verify_offline_deploy(cfg) {
                recovery_issues.push(format!("pre-restart rollback verify failed: {e}"));
            } else if recovery_issues.is_empty() {
                for svc in DEFAULT_SERVICES {
                    if let Err(e) = run_systemctl(&["start", svc]) {
                        recovery_issues.push(format!("restart previous {svc}: {e}"));
                    }
                }
                for svc in DEFAULT_SERVICES {
                    if let Err(e) = run_systemctl(&["is-active", "--quiet", svc]) {
                        recovery_issues.push(format!("verify previous {svc} active: {e}"));
                    }
                }
                for opt_svc in &prev_active_optional {
                    let _ = run_systemctl(&["start", opt_svc]);
                }
            }
        }
        return Err(err).with_context(|| {
            if recovery_issues.is_empty() {
                format!(
                    "failed to commit/persist active release at {}; rolled back symlink and active-release.bin, verified disk state, and restarted previous services",
                    active_path.display()
                )
            } else {
                format!(
                    "failed to commit/persist active release at {}; recovery encountered errors: {}",
                    active_path.display(),
                    recovery_issues.join("; ")
                )
            }
        });
    }

    let restart_res: Result<()> = (|| {
        run_systemctl(&["daemon-reload"])?;
        for svc in DEFAULT_SERVICES {
            run_systemctl(&["start", svc])?;
        }
        for svc in DEFAULT_SERVICES {
            run_systemctl(&["is-active", "--quiet", svc])?;
        }
        Ok(())
    })();

    if let Err(restart_err) = restart_res {
        // P0-09: Stop ALL candidate optional and mandatory services BEFORE flipping `current`
        // symlink or restoring `active-release.bin`. Fail closed if any mandatory candidate
        // service fails to stop so symlink/release are never flipped under live candidate processes.
        let mut stop_failures: Vec<String> = Vec::new();
        for opt_svc in OPTIONAL_SERVICES {
            let _ = run_systemctl(&["stop", opt_svc]);
        }
        for svc in DEFAULT_SERVICES.iter().rev() {
            if let Err(e) = run_systemctl(&["stop", svc]) {
                stop_failures.push(format!("stop candidate {svc}: {e}"));
            }
        }
        if !stop_failures.is_empty() {
            return Err(restart_err.context(format!(
                "mandatory service restart failed; rollback aborted fail-closed before flipping current symlink because candidate services could not be stopped: {}",
                stop_failures.join("; ")
            )));
        }
        let mut rollback_issues: Vec<String> = Vec::new();
        if let Some(ref prev_target) = prev_link_target {
            if let Err(e) = atomic_symlink_flip(prev_target, &cfg.current_link()) {
                rollback_issues.push(format!("restore current symlink: {e}"));
            }
        } else if let Err(e) = fs::remove_file(cfg.current_link())
            && e.kind() != io::ErrorKind::NotFound
        {
            rollback_issues.push(format!("remove current symlink: {e}"));
        }
        if let Some(ref prev_rel) = current {
            if let Err(e) = persist_active_release(&active_path, prev_rel) {
                rollback_issues.push(format!("restore active-release.bin: {e}"));
            }
        } else if let Err(e) = fs::remove_file(&active_path)
            && e.kind() != io::ErrorKind::NotFound
        {
            rollback_issues.push(format!("remove active-release.bin: {e}"));
        }
        if let Err(e) = run_systemctl(&["daemon-reload"]) {
            rollback_issues.push(format!("rollback daemon-reload: {e}"));
        }
        if restart_on_rollback && prev_link_target.is_some() {
            // P0-09: Verify restored symlink + active-release.bin BEFORE restarting previous services.
            if let Err(e) = verify_offline_deploy(cfg) {
                rollback_issues.push(format!("pre-restart rollback verify failed: {e}"));
            } else if rollback_issues.is_empty() {
                for svc in DEFAULT_SERVICES {
                    if let Err(e) = run_systemctl(&["start", svc]) {
                        rollback_issues.push(format!("restart previous {svc}: {e}"));
                    }
                }
                for svc in DEFAULT_SERVICES {
                    if let Err(e) = run_systemctl(&["is-active", "--quiet", svc]) {
                        rollback_issues.push(format!("verify previous {svc} active: {e}"));
                    }
                }
                for opt_svc in &prev_active_optional {
                    let _ = run_systemctl(&["start", opt_svc]);
                }
            }
        }
        if rollback_issues.is_empty() {
            return Err(restart_err.context(
                "mandatory service restart failed; stopped candidate services, atomically rolled back current symlink and active-release.bin, verified restored release, and restarted previous services",
            ));
        }
        return Err(restart_err.context(format!(
            "mandatory service restart failed; rollback encountered errors: {}",
            rollback_issues.join("; ")
        )));
    }

    for opt_svc in OPTIONAL_SERVICES {
        if prev_active_optional.contains(opt_svc)
            || run_systemctl(&["is-enabled", "--quiet", opt_svc]).is_ok()
        {
            let _ = run_systemctl(&["start", opt_svc]);
        }
    }

    Ok(DeployOutcome::from_release(
        &canonical_dir,
        false,
        &candidate,
    ))
}

/// Pure read-only boot/runtime verification gate (`onboard-deploy-verify.service`):
/// fails closed if either `current` symlink or `active-release.bin` is missing/invalid,
/// if their validated release revision and cryptographic digests disagree, or if the installed
/// skill catalog disagrees with `active_release.catalog_digest`.
pub fn verify_offline_deploy(cfg: &DeployConfig) -> Result<DeployOutcome> {
    verify_offline_deploy_with_skills(cfg, None)
}

/// Like [`verify_offline_deploy`], optionally verifying an explicit `skills_dir` override
/// (always required to exist when `Some`, or verified whenever `cfg.skills_dir()` exists on disk).
pub fn verify_offline_deploy_with_skills(
    cfg: &DeployConfig,
    explicit_skills_dir: Option<&Path>,
) -> Result<DeployOutcome> {
    let link_path = cfg.current_link();
    let meta = fs::symlink_metadata(&link_path)
        .with_context(|| format!("current release symlink missing: {}", link_path.display()))?;
    ensure!(
        meta.file_type().is_symlink(),
        "current link path is not a symlink: {}",
        link_path.display()
    );
    let target = fs::read_link(&link_path)
        .with_context(|| format!("failed to read current symlink {}", link_path.display()))?;
    ensure!(
        target.is_absolute(),
        "current symlink target must be absolute: {}",
        target.display()
    );
    let active_path = cfg.active_release_path();
    let active_rel = load_active_release(&active_path).with_context(|| {
        format!(
            "missing or corrupt active-release.bin at {}",
            active_path.display()
        )
    })?;
    let canonical = fs::canonicalize(&target).with_context(|| {
        format!(
            "failed to resolve current symlink target {}",
            target.display()
        )
    })?;
    let linked_rel = validate_release_dir(&canonical)?;
    ensure!(
        linked_rel == active_rel,
        "current symlink release (rev={}, gen={}) disagrees with active-release.bin (rev={}, gen={})",
        linked_rel.revision,
        linked_rel.catalog_generation,
        active_rel.revision,
        active_rel.catalog_generation
    );
    let skills_dir = explicit_skills_dir
        .map(Path::to_path_buf)
        .unwrap_or_else(|| cfg.skills_dir());
    let empty_catalog_digest = compute_catalog_digest(&[]);
    if explicit_skills_dir.is_some()
        || fs::symlink_metadata(&skills_dir).is_ok()
        || active_rel.catalog_digest != empty_catalog_digest
    {
        load_skill_catalog_verified(
            &skills_dir,
            &active_rel.catalog_digest,
            active_rel.catalog_generation,
        )
        .with_context(|| {
            format!(
                "skill catalog verification failed at {}",
                skills_dir.display()
            )
        })?;
    }
    Ok(DeployOutcome::from_release(&canonical, true, &linked_rel))
}

#[cfg(test)]
mod lib_tests;
