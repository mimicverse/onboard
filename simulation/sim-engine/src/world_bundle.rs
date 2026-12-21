// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Strict hermetic world-bundle reader for interactive sandbox overlays (`world.json`).
//!
//! Enforces zero symlinks (`O_NOFOLLOW`), 1-to-1 file closure (ignoring `*.license` SPDX
//! sidecars), byte caps, and SHA-256 verification of every file.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs::{self, OpenOptions},
    os::unix::fs::OpenOptionsExt,
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, bail, ensure};
use serde::Deserialize;
use sha2::{Digest, Sha256};

use crate::contracts::{is_hex64, read_regular_nofollow, sha256_hex};

pub const MANIFEST_NAME: &str = "world.json";
pub const MAX_MANIFEST_BYTES: u64 = 1024 * 1024;
pub const MAX_XML_BYTES: u64 = 8 * 1024 * 1024;
pub const MAX_BUNDLE_TOTAL_BYTES: u64 = 64 * 1024 * 1024;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct WorldBundleManifestDto {
    schema_version: u64,
    id: String,
    mjcf: String,
    mjcf_sha256: String,
    assets: BTreeMap<String, String>,
    #[serde(default)]
    floor_material: Option<String>,
}

/// Cryptographically verified interactive world overlay bundle.
#[derive(Clone, Debug)]
pub struct WorldBundle {
    pub bundle_id: String,
    pub root_dir: PathBuf,
    pub mjcf_relpath: String,
    pub mjcf_xml: String,
    pub floor_material: Option<String>,
    pub assets: BTreeMap<String, Vec<u8>>,
    pub asset_digests: BTreeMap<String, String>,
    pub bundle_sha256: String,
}

fn is_valid_bundle_id(s: &str) -> bool {
    let bytes = s.as_bytes();
    if bytes.is_empty() || bytes.len() > 64 {
        return false;
    }
    matches!(bytes[0], b'a'..=b'z' | b'0'..=b'9')
        && bytes
            .iter()
            .all(|&b| matches!(b, b'a'..=b'z' | b'0'..=b'9' | b'_' | b'-'))
}

/// Validates a canonical relative POSIX path that cannot escape its bundle root.
pub fn validate_posix_relpath(raw: &str) -> Result<String> {
    ensure!(
        !raw.is_empty() && !raw.contains('\\') && !raw.contains('\0') && !raw.starts_with('/'),
        "Invalid relative bundle path: {raw:?}"
    );
    let parts: Vec<&str> = raw.split('/').collect();
    for part in &parts {
        ensure!(
            !part.is_empty() && *part != "." && *part != "..",
            "Relative path escapes bundle root or is non-canonical: {raw:?}"
        );
    }
    let normalized = parts.join("/");
    ensure!(normalized == raw, "Non-canonical bundle path: {raw:?}");
    Ok(normalized)
}

fn verify_dir_nofollow(dir: &Path) -> Result<()> {
    let meta =
        fs::symlink_metadata(dir).with_context(|| format!("stat bundle dir {}", dir.display()))?;
    ensure!(
        !meta.file_type().is_symlink() && meta.file_type().is_dir(),
        "World bundle directory must be a real directory: {}",
        dir.display()
    );
    let _guard = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_DIRECTORY | libc::O_NOFOLLOW)
        .open(dir)
        .with_context(|| format!("open O_DIRECTORY|O_NOFOLLOW {}", dir.display()))?;
    Ok(())
}

fn scan_bundle_tree_nofollow(
    dir: &Path,
    prefix: &str,
    files: &mut BTreeSet<String>,
    dirs: &mut BTreeSet<String>,
) -> Result<()> {
    verify_dir_nofollow(dir)?;
    for entry in fs::read_dir(dir).with_context(|| format!("read_dir {}", dir.display()))? {
        let entry = entry?;
        let name_os = entry.file_name();
        let name = name_os
            .to_str()
            .context("world bundle filename must be valid UTF-8")?;
        let rel = if prefix.is_empty() {
            name.to_owned()
        } else {
            format!("{prefix}/{name}")
        };
        let path = entry.path();
        let meta = fs::symlink_metadata(&path)
            .with_context(|| format!("lstat world bundle entry {rel}"))?;
        let ft = meta.file_type();
        ensure!(
            !ft.is_symlink(),
            "Symlink forbidden inside world bundle: {rel}"
        );
        if ft.is_dir() {
            dirs.insert(rel.clone());
            scan_bundle_tree_nofollow(&path, &rel, files, dirs)?;
        } else if ft.is_file() {
            files.insert(rel);
        } else {
            bail!("Unsupported special file inside world bundle: {rel}");
        }
    }
    Ok(())
}

fn read_bundle_member_nofollow(root: &Path, rel: &str, max_bytes: u64) -> Result<Vec<u8>> {
    let mut cur = root.to_path_buf();
    let parts: Vec<&str> = rel.split('/').collect();
    for seg in &parts[..parts.len().saturating_sub(1)] {
        cur.push(seg);
        verify_dir_nofollow(&cur)?;
    }
    cur.push(parts[parts.len() - 1]);
    read_regular_nofollow(&cur, max_bytes)
}

/// Loads and cryptographically verifies a world overlay directory containing `world.json`.
pub fn load_world_bundle(
    bundle_dir: impl AsRef<Path>,
    expected_sha256: Option<&str>,
) -> Result<WorldBundle> {
    let root = bundle_dir.as_ref();
    verify_dir_nofollow(root)?;

    let manifest_bytes = read_bundle_member_nofollow(root, MANIFEST_NAME, MAX_MANIFEST_BYTES)?;
    let manifest: WorldBundleManifestDto =
        serde_json::from_slice(&manifest_bytes).context("parse world.json manifest")?;
    ensure!(
        manifest.schema_version == 1,
        "Unsupported world.json schema_version"
    );
    ensure!(
        is_valid_bundle_id(&manifest.id),
        "Invalid world.json id: {:?}",
        manifest.id
    );
    let mjcf_path = validate_posix_relpath(&manifest.mjcf)?;
    ensure!(
        mjcf_path != MANIFEST_NAME,
        "world.json mjcf cannot alias world.json"
    );
    ensure!(
        is_hex64(&manifest.mjcf_sha256),
        "Invalid world.json mjcf_sha256"
    );
    if let Some(ref fm) = manifest.floor_material {
        ensure!(
            !fm.trim().is_empty(),
            "world.json floor_material must be a nonempty string or null"
        );
    }

    let mut asset_digests = BTreeMap::new();
    for (rel_key, digest_str) in &manifest.assets {
        let norm_rel = validate_posix_relpath(rel_key)?;
        ensure!(
            is_hex64(digest_str),
            "Invalid SHA-256 digest for asset {norm_rel}"
        );
        ensure!(
            norm_rel != MANIFEST_NAME && norm_rel != mjcf_path,
            "world.json assets cannot duplicate world.json or mjcf"
        );
        asset_digests.insert(norm_rel, digest_str.clone());
    }

    let mut raw_files = BTreeSet::new();
    let mut actual_dirs = BTreeSet::new();
    scan_bundle_tree_nofollow(root, "", &mut raw_files, &mut actual_dirs)?;
    let actual_files: BTreeSet<String> = raw_files
        .into_iter()
        .filter(|p| !p.ends_with(".license"))
        .collect();
    let mut expected_files = BTreeSet::new();
    expected_files.insert(MANIFEST_NAME.to_owned());
    expected_files.insert(mjcf_path.clone());
    expected_files.extend(asset_digests.keys().cloned());
    ensure!(
        actual_files == expected_files,
        "World bundle directory closure mismatch (actual={actual_files:?}, expected={expected_files:?})"
    );

    let mut expected_dirs = BTreeSet::new();
    for rel in &expected_files {
        let mut cur = rel.as_str();
        while let Some((parent, _)) = cur.rsplit_once('/') {
            expected_dirs.insert(parent.to_owned());
            cur = parent;
        }
    }
    ensure!(
        actual_dirs == expected_dirs,
        "World bundle contains undeclared extraneous directories"
    );

    let mut total_bytes = manifest_bytes.len() as u64;
    let mjcf_bytes = read_bundle_member_nofollow(root, &mjcf_path, MAX_XML_BYTES)?;
    total_bytes = total_bytes.saturating_add(mjcf_bytes.len() as u64);
    ensure!(
        total_bytes <= MAX_BUNDLE_TOTAL_BYTES,
        "World bundle exceeds total byte cap"
    );
    ensure!(
        sha256_hex(&mjcf_bytes) == manifest.mjcf_sha256,
        "World bundle MJCF SHA-256 mismatch"
    );

    let mut assets = BTreeMap::new();
    for (rel, exp_dig) in &asset_digests {
        let rem = MAX_BUNDLE_TOTAL_BYTES.saturating_sub(total_bytes);
        let raw = read_bundle_member_nofollow(root, rel, rem)?;
        total_bytes = total_bytes.saturating_add(raw.len() as u64);
        ensure!(
            sha256_hex(&raw) == *exp_dig,
            "World bundle asset SHA-256 mismatch: {rel}"
        );
        assets.insert(rel.clone(), raw);
    }

    let mut canonical = Sha256::new();
    canonical.update(b"world-bundle:v1\0");
    canonical.update(&manifest_bytes);
    canonical.update(&mjcf_bytes);
    for (rel, bytes) in &assets {
        canonical.update(rel.as_bytes());
        canonical.update(b"\0");
        canonical.update(bytes);
    }
    let digest = canonical.finalize();
    let mut bundle_sha256 = String::with_capacity(64);
    for b in digest {
        use std::fmt::Write as _;
        let _ = write!(&mut bundle_sha256, "{b:02x}");
    }
    if let Some(exp) = expected_sha256 {
        ensure!(
            bundle_sha256 == exp,
            "World bundle SHA-256 mismatch ({bundle_sha256} != {exp})"
        );
    }

    let mjcf_xml =
        String::from_utf8(mjcf_bytes).context("world bundle MJCF must be valid UTF-8")?;
    Ok(WorldBundle {
        bundle_id: manifest.id,
        root_dir: fs::canonicalize(root).unwrap_or_else(|_| root.to_path_buf()),
        mjcf_relpath: mjcf_path,
        mjcf_xml,
        floor_material: manifest.floor_material,
        assets,
        asset_digests,
        bundle_sha256,
    })
}
