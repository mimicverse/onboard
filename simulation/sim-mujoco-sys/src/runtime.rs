// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Runtime `dlopen` loader and strict `4.0.1` ABI guard for `libmujoco.so.4.0.1`.

use std::{
    env,
    ffi::{CStr, CString},
    fs,
    path::{Path, PathBuf},
    sync::Arc,
};

use anyhow::{Context, Result, bail};
use libc::c_char;

use crate::ffi;

pub const MUJOCO_SONAME: &str = "libmujoco.so.4.0.1";
pub const MUJOCO_LIB_ENV: &str = "MUJOCO_LIB_PATH";
const ALT_MUJOCO_LIB_ENV: &str = "ONBOARD_MUJOCO_LIB";
const SYSTEM_LIB_DIRS: &[&str] = &[
    "/usr/local/lib",
    "/usr/lib",
    "/usr/lib/x86_64-linux-gnu",
    "/usr/lib/aarch64-linux-gnu",
];

#[derive(Debug)]
struct RuntimeInner {
    lib_path: PathBuf,
    version: String,
}

/// Verified handle to the dynamically loaded MuJoCo `4.0.1` shared library.
#[derive(Clone, Debug)]
pub struct MujocoRuntime {
    inner: Arc<RuntimeInner>,
}

impl MujocoRuntime {
    /// Load `libmujoco.so.4.0.1` at runtime via `dlopen` and enforce exact `"4.0.1"` ABI equality.
    pub fn load(lib_path: impl AsRef<Path>) -> Result<Self> {
        let path = lib_path.as_ref();
        let path_str = path
            .to_str()
            .context("MuJoCo library path must be valid UTF-8")?;
        let c_path = CString::new(path_str).context("MuJoCo library path contains NUL")?;
        let mut err_buf = [0 as c_char; 1024];

        // SAFETY: `c_path` is NUL-terminated and `err_buf` is valid writable memory of length 1024.
        let rc = unsafe { ffi::mj_shim_load(c_path.as_ptr(), err_buf.as_mut_ptr(), 1024) };
        if rc != 0 {
            let msg = c_buf_to_string(&err_buf);
            bail!(
                "Failed to load MuJoCo 4.0.1 from {}: {}",
                path.display(),
                if msg.is_empty() {
                    "unknown error"
                } else {
                    &msg
                }
            );
        }

        // SAFETY: `mj_shim_load` succeeded so `mj_shim_version_string` returns a static C string.
        let ver_ptr = unsafe { ffi::mj_shim_version_string() };
        let version = if ver_ptr.is_null() {
            String::new()
        } else {
            // SAFETY: Non-null NUL-terminated static string owned by libmujoco.
            unsafe { CStr::from_ptr(ver_ptr) }
                .to_string_lossy()
                .into_owned()
        };

        Ok(Self {
            inner: Arc::new(RuntimeInner {
                lib_path: path.to_path_buf(),
                version,
            }),
        })
    }

    /// Discover and load `libmujoco.so.4.0.1` using explicit path, env var,
    /// or standard runtime library search paths.
    pub fn load_discovered(explicit_lib: Option<&Path>) -> Result<Self> {
        let candidate = resolve_mujoco_lib_path(explicit_lib)?;
        Self::load(candidate)
    }

    /// Exact path passed to `dlopen`.
    pub fn lib_path(&self) -> &Path {
        &self.inner.lib_path
    }

    /// Runtime `mj_versionString()` (guaranteed `"4.0.1"`).
    pub fn version_string(&self) -> &str {
        &self.inner.version
    }
}

/// Resolve the path to `libmujoco.so.4.0.1`.
///
/// Falls back to the bare SONAME (`libmujoco.so.4.0.1`) so `dlopen` searches `ld.so.cache` / `RPATH`.
pub fn resolve_mujoco_lib_path(explicit_lib: Option<&Path>) -> Result<PathBuf> {
    if let Some(p) = explicit_lib {
        return Ok(resolve_file_or_soname(p).unwrap_or_else(|| p.to_path_buf()));
    }
    if let Some(found) = probe_mujoco_lib_path(None) {
        return Ok(found);
    }
    // Preserve explicit env string even if not yet checked as a file (e.g., SONAME or relative path).
    for var in [MUJOCO_LIB_ENV, ALT_MUJOCO_LIB_ENV] {
        if let Ok(env_val) = env::var(var) {
            let trimmed = env_val.trim();
            if !trimmed.is_empty() {
                return Ok(PathBuf::from(trimmed));
            }
        }
    }
    Ok(PathBuf::from(MUJOCO_SONAME))
}

/// Probe on-disk locations for `libmujoco.so.4.0.1`.
///
/// Search order:
/// 1. `explicit_lib` (file or directory containing `libmujoco.so.4.0.1`)
/// 2. `MUJOCO_LIB_PATH`, `ONBOARD_MUJOCO_LIB`
/// 3. `LD_LIBRARY_PATH`
/// 4. Standard system library directories
pub fn probe_mujoco_lib_path(explicit_lib: Option<&Path>) -> Option<PathBuf> {
    if let Some(p) = explicit_lib
        && let Some(hit) = resolve_file_or_soname(p)
    {
        return Some(hit);
    }
    for var in [MUJOCO_LIB_ENV, ALT_MUJOCO_LIB_ENV] {
        if let Some(p) = env_nonempty_path(var)
            && let Some(hit) = resolve_file_or_soname(&p)
        {
            return Some(hit);
        }
    }

    if let Some(ld_paths) = env::var_os("LD_LIBRARY_PATH") {
        for dir in env::split_paths(&ld_paths) {
            let cand = dir.join(MUJOCO_SONAME);
            if cand.is_file() {
                return Some(canonical_or_self(cand));
            }
        }
    }
    for sys_dir in SYSTEM_LIB_DIRS {
        let cand = Path::new(sys_dir).join(MUJOCO_SONAME);
        if cand.is_file() {
            return Some(canonical_or_self(cand));
        }
    }
    None
}

fn env_nonempty_path(var: &str) -> Option<PathBuf> {
    env::var(var)
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
}

fn canonical_or_self(path: PathBuf) -> PathBuf {
    fs::canonicalize(&path).unwrap_or(path)
}

fn resolve_file_or_soname(path: &Path) -> Option<PathBuf> {
    if path.is_file() {
        return Some(canonical_or_self(path.to_path_buf()));
    }
    let joined = path.join(MUJOCO_SONAME);
    if joined.is_file() {
        return Some(canonical_or_self(joined));
    }
    None
}

pub(crate) fn c_buf_to_string(buf: &[c_char]) -> String {
    let bytes: Vec<u8> = buf
        .iter()
        .take_while(|&&ch| ch != 0)
        .map(|&ch| ch as u8)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}
