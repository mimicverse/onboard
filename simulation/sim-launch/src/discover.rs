// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-2b portable auto-discovery of binaries, shared libraries (`libmujoco.so.4.0.1`,
//! `libonnxruntime.so*`), skills directories, scene assets, relay settings, and stale sockets.

use std::{
    collections::BTreeSet,
    env, fs,
    os::unix::fs::{FileTypeExt, PermissionsExt},
    path::{Path, PathBuf},
};

use anyhow::Result;
use onboard_sim_engine::{
    WorldBundle,
    contracts::{DEFAULT_CONTROL_PERIOD_NS, sha256_hex},
    world_bundle::load_world_bundle,
};
use onboard_sim_mujoco::probe_mujoco_lib_path;
use serde_json::{Map, Value, json};

use crate::{
    contracts::{
        FALLBACK_INITIAL_POSE_FILENAMES, default_head_camera_mount, default_sandbox_actuator,
        is_symlink_path, resolve_declared_initial_pose,
    },
    scene_topology::{
        SceneContext, load_default_head_actuators, load_scene_context, resolve_effective_period_ns,
        resolve_existing_or_abs,
    },
};

const SYSTEM_LIB_DIRS: &[&str] = &[
    "/usr/local/lib",
    "/usr/lib",
    "/usr/lib/x86_64-linux-gnu",
    "/usr/lib/aarch64-linux-gnu",
];

/// Either an on-disk MuJoCo config path or an in-memory synthesized default config document.
pub type DiscoveredMujocoConfig = (Option<PathBuf>, Option<Map<String, Value>>);

/// Discovery result carrying pre-loaded [`SceneContext`] and verified [`WorldBundle`] to eliminate
/// redundant disk reads and SHA-256 re-hashing during materialization.
pub(crate) struct DiscoveredMujocoWithCache {
    pub config_path: Option<PathBuf>,
    pub config_doc: Option<Map<String, Value>>,
    pub scene_ctx: Option<SceneContext>,
    pub world_bundle: Option<WorldBundle>,
}

pub fn is_executable_file(path: &Path) -> bool {
    fs::metadata(path)
        .map(|m| m.is_file() && (m.permissions().mode() & 0o111) != 0)
        .unwrap_or(false)
}

fn env_path(var: &str) -> Option<PathBuf> {
    env::var(var)
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
}

fn which_executable(name: &str) -> Option<PathBuf> {
    let path_var = env::var_os("PATH")?;
    for dir in env::split_paths(&path_var) {
        let cand = dir.join(name);
        if is_executable_file(&cand) {
            return Some(fs::canonicalize(&cand).unwrap_or(cand));
        }
    }
    None
}

fn first_executable(
    candidates: impl IntoIterator<Item = PathBuf>,
    which_name: &str,
) -> Option<PathBuf> {
    for cand in candidates {
        if is_executable_file(&cand) {
            return Some(fs::canonicalize(&cand).unwrap_or(cand));
        }
    }
    which_executable(which_name)
}

/// Discovers the default `onboard` repository root portably without embedding build paths.
pub fn default_repo_root() -> PathBuf {
    if let Some(p) = env_path("ONBOARD_REPO_ROOT")
        && p.is_dir()
    {
        return fs::canonicalize(&p).unwrap_or(p);
    }
    let is_onboard_root = |dir: &Path| -> bool {
        dir.join("simulation").join("inputs").is_dir()
            || (dir.join("Cargo.toml").is_file()
                && dir.join("simulation").join("sim-hald").is_dir())
    };
    if let Ok(exe) = env::current_exe() {
        for anc in exe.ancestors() {
            if is_onboard_root(anc) {
                return anc.to_path_buf();
            }
        }
    }
    if let Ok(cwd) = env::current_dir() {
        for anc in cwd.ancestors() {
            if is_onboard_root(anc) {
                return anc.to_path_buf();
            }
        }
        return cwd;
    }
    PathBuf::from(".")
}

fn discover_cargo_binary(
    name: &str,
    target_subdir: &str,
    fallback_target_dir: PathBuf,
    profiles: &[&str],
    extra_first_dirs: &[PathBuf],
) -> Option<PathBuf> {
    let mut candidates = Vec::new();
    for dir in extra_first_dirs {
        candidates.push(dir.join(name));
    }
    let mut roots = Vec::new();
    if let Some(cargo_dir) = env_path("CARGO_TARGET_DIR") {
        roots.push(cargo_dir);
    }
    if let Some(targets_dir) = env_path("ONBOARD_TARGETS_DIR") {
        roots.push(targets_dir.join(target_subdir));
        roots.push(targets_dir);
    }
    roots.push(fallback_target_dir);
    for root in roots {
        for prof in profiles {
            candidates.push(root.join(prof).join(name));
        }
    }
    first_executable(candidates, name)
}

/// Auto-discovers an Onboard binary (`sim-hald`, `sim-mediad`, `robot-app`, `onboard-realtime-relay`).
pub fn discover_onboard_binary(
    name: &str,
    repo_root: &Path,
    prefer_exe_sibling: bool,
) -> Option<PathBuf> {
    let mut extra = Vec::new();
    if prefer_exe_sibling
        && let Ok(exe) = env::current_exe()
        && let Some(dir) = exe.parent()
        && dir.file_name().and_then(|n| n.to_str()) != Some("deps")
    {
        extra.push(dir.to_path_buf());
    }
    discover_cargo_binary(
        name,
        "ob",
        repo_root.join("target"),
        &["release", "debug"],
        &extra,
    )
}

/// Auto-discovers `robot-core` across Cargo targets, `ONBOARD_TARGETS_DIR`, sibling RC checkout, and `PATH`.
pub fn discover_robot_core(repo_root: &Path) -> Option<PathBuf> {
    let rc_target = repo_root
        .parent()
        .map(|p| p.join("onboard-robot-control").join("target"))
        .unwrap_or_else(|| repo_root.join("target"));
    discover_cargo_binary("robot-core", "rc", rc_target, &["release", "debug"], &[])
}

/// Auto-discovers `libmujoco.so.4.0.1` via shared `onboard_sim_mujoco::probe_mujoco_lib_path`.
pub fn discover_mujoco_lib() -> Option<PathBuf> {
    probe_mujoco_lib_path(None)
}

fn pick_ort_so(directory: &Path) -> Option<PathBuf> {
    if !directory.is_dir() {
        return None;
    }
    let mut matches: Vec<PathBuf> = fs::read_dir(directory)
        .ok()?
        .filter_map(|e| e.ok().map(|de| de.path()))
        .filter(|p| {
            p.is_file()
                && p.file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| n.starts_with("libonnxruntime.so"))
        })
        .collect();
    matches.sort_by(|a, b| {
        let a_sym = is_symlink_path(a);
        let b_sym = is_symlink_path(b);
        (a_sym, a.file_name()).cmp(&(b_sym, b.file_name()))
    });
    matches
        .into_iter()
        .next()
        .map(|p| fs::canonicalize(&p).unwrap_or(p))
}

/// Auto-discovers `libonnxruntime.so*` from `ONBOARD_ORT_LIB`, co-located MuJoCo lib dir,
/// linker search paths, standard system lib dirs, or `run_dir/robot-core.json`.
pub fn discover_ort_lib(run_dir: Option<&Path>, mujoco_lib: Option<&Path>) -> Option<PathBuf> {
    if let Some(env_p) = env_path("ONBOARD_ORT_LIB") {
        if env_p.is_file() {
            return Some(fs::canonicalize(&env_p).unwrap_or(env_p));
        }
        if let Some(hit) = pick_ort_so(&env_p) {
            return Some(hit);
        }
    }

    if let Some(mj) = mujoco_lib
        && let Some(mj_dir) = mj.parent()
        && let Some(hit) = pick_ort_so(mj_dir)
    {
        return Some(hit);
    }

    if let Some(ld) = env::var_os("LD_LIBRARY_PATH") {
        for dir in env::split_paths(&ld) {
            if let Some(hit) = pick_ort_so(&dir) {
                return Some(hit);
            }
        }
    }
    for sys_dir in SYSTEM_LIB_DIRS {
        if let Some(hit) = pick_ort_so(Path::new(sys_dir)) {
            return Some(hit);
        }
    }

    if let Some(rdir) = run_dir {
        let core_cfg = rdir.join("robot-core.json");
        if core_cfg.is_file()
            && let Ok(raw) = fs::read(&core_cfg)
            && let Ok(Value::Object(doc)) = serde_json::from_slice::<Value>(&raw)
            && let Some(raw_ort) = doc
                .get("ort_library_path")
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
        {
            let p = PathBuf::from(raw_ort);
            if p.is_file() {
                return Some(fs::canonicalize(&p).unwrap_or(p));
            }
        }
    }
    None
}

fn is_unpacked_skills_dir(path: &Path) -> bool {
    if !path.is_dir() {
        return false;
    }
    if path.join("control-manifest.json").is_file() || path.join("library.pb").is_file() {
        return true;
    }
    let bundles = if path.join("skills").is_dir() {
        path.join("skills")
    } else {
        path.to_path_buf()
    };
    let Ok(rd) = fs::read_dir(&bundles) else {
        return false;
    };
    rd.flatten().any(|e| {
        let d = e.path();
        d.is_dir() && (d.join("model.onnx").is_file() || d.join("manifest.pb").is_file())
    })
}

/// Auto-discovers an unpacked skills bundle directory from `ONBOARD_SKILLS_DIR` or `run_dir/skills`.
pub fn discover_skills_dir(run_dir: &Path) -> Option<PathBuf> {
    if let Some(env_dir) = env_path("ONBOARD_SKILLS_DIR")
        && env_dir.is_dir()
    {
        return Some(fs::canonicalize(&env_dir).unwrap_or(env_dir));
    }
    let cand = run_dir.join("skills");
    if is_unpacked_skills_dir(&cand) || cand.is_dir() {
        return Some(fs::canonicalize(&cand).unwrap_or(cand));
    }
    None
}

fn discover_scene_and_pose() -> Result<Option<(PathBuf, PathBuf)>> {
    let mut roots = Vec::new();
    if let Some(env_scene) = env_path("ONBOARD_SCENE_DIR") {
        roots.push(env_scene);
    }
    let xdg_base =
        env_path("XDG_CACHE_HOME").or_else(|| env_path("HOME").map(|h| h.join(".cache")));
    if let Some(base) = xdg_base {
        let xdg_assets = base.join("onboard-skill").join("assets");
        if xdg_assets.is_dir()
            && let Ok(rd) = fs::read_dir(&xdg_assets)
        {
            let mut dirs: Vec<PathBuf> = rd
                .flatten()
                .map(|e| e.path())
                .filter(|p| p.is_dir())
                .collect();
            dirs.sort();
            dirs.reverse();
            roots.extend(dirs);
        }
    }

    let env_pose = env_path("ONBOARD_POSE_PATH");
    for root in roots {
        let scene_p = [
            root.join("scene").join("scene.json"),
            root.join("scene.json"),
        ]
        .into_iter()
        .find(|p| p.is_file());
        let Some(sp) = scene_p else {
            continue;
        };
        if let Some(declared) = resolve_declared_initial_pose(&root, &sp, env_pose.as_deref())? {
            return Ok(Some((resolve_existing_or_abs(&sp), declared)));
        }
        let sp_parent = sp.parent().unwrap_or(&root);
        let mut pose_p = None;
        'outer: for fname in FALLBACK_INITIAL_POSE_FILENAMES {
            for base in [root.join("poses"), root.clone(), sp_parent.to_path_buf()] {
                let cand = base.join(fname);
                if cand.is_file() {
                    pose_p = Some(cand);
                    break 'outer;
                }
            }
        }
        if pose_p.is_none()
            && root.join("poses").is_dir()
            && let Ok(rd) = fs::read_dir(root.join("poses"))
        {
            let mut jsons: Vec<PathBuf> = rd
                .flatten()
                .map(|e| e.path())
                .filter(|p| p.is_file() && p.extension().and_then(|e| e.to_str()) == Some("json"))
                .collect();
            jsons.sort();
            if jsons.len() == 1 {
                pose_p = jsons.into_iter().next();
            }
        }
        if let Some(pp) = pose_p {
            return Ok(Some((
                resolve_existing_or_abs(&sp),
                resolve_existing_or_abs(&pp),
            )));
        }
    }
    Ok(None)
}

/// Synthesizes a clean SSOT MuJoCo config from discovered scene assets.
pub fn synthesize_default_mujoco_config(
    repo_root: &Path,
    world_mode: &str,
) -> Result<Option<Map<String, Value>>> {
    Ok(synthesize_default_mujoco_config_with_cache(repo_root, world_mode)?.map(|(doc, _, _)| doc))
}

pub(crate) type SynthesizedMujocoConfig = (Map<String, Value>, SceneContext, Option<WorldBundle>);

pub(crate) fn synthesize_default_mujoco_config_with_cache(
    repo_root: &Path,
    world_mode: &str,
) -> Result<Option<SynthesizedMujocoConfig>> {
    let Some((scene_path, pose_path)) = discover_scene_and_pose()? else {
        return Ok(None);
    };
    let Ok(pose_bytes) = fs::read(&pose_path) else {
        return Ok(None);
    };
    let mut tmp_doc = Map::new();
    tmp_doc.insert(
        "scene_path".to_owned(),
        Value::String(scene_path.to_string_lossy().into_owned()),
    );
    let ctx = load_scene_context(Some(&tmp_doc), None)?;
    let (Some(scene_doc), Some(scene_sha)) = (&ctx.doc, &ctx.sha256_hex) else {
        return Ok(None);
    };
    let sim_meta = scene_doc.get("simulation").and_then(Value::as_object);
    let period_ns = resolve_effective_period_ns(Some(&Map::new()), None, Some(scene_doc))?
        .unwrap_or(DEFAULT_CONTROL_PERIOD_NS);

    let declared_support = scene_doc
        .get("support_geoms")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
        .or_else(|| {
            sim_meta
                .and_then(|s| s.get("support_geoms"))
                .and_then(Value::as_array)
                .filter(|a| !a.is_empty())
        });
    let support_geoms: Vec<String> = match declared_support {
        Some(arr) => arr
            .iter()
            .filter_map(Value::as_str)
            .map(str::to_owned)
            .collect(),
        None => {
            let all_cols: Vec<String> = ctx
                .geom_names
                .iter()
                .filter(|n| {
                    let lower = n.to_ascii_lowercase();
                    n.as_str() != "floor" && (lower.ends_with("_col") || lower.contains("_col_"))
                })
                .cloned()
                .collect();
            let preferred: Vec<String> = all_cols
                .iter()
                .filter(|n| {
                    let lower = n.to_ascii_lowercase();
                    ["ankle", "foot", "wrist", "hand"]
                        .iter()
                        .any(|tok| lower.contains(tok))
                })
                .cloned()
                .collect();
            let chosen = if preferred.is_empty() {
                all_cols
            } else {
                preferred
            };
            let mut seen = BTreeSet::new();
            chosen
                .into_iter()
                .filter(|g| seen.insert(g.clone()))
                .collect()
        }
    };

    let actuator_cfg = sim_meta
        .and_then(|s| s.get("default_actuator"))
        .filter(|v| v.is_object())
        .cloned()
        .unwrap_or_else(default_sandbox_actuator);

    let mut doc = Map::new();
    doc.insert(
        "scene_path".to_owned(),
        Value::String(scene_path.to_string_lossy().into_owned()),
    );
    doc.insert("scene_sha256".to_owned(), json!(scene_sha));
    doc.insert(
        "pose_path".to_owned(),
        Value::String(pose_path.to_string_lossy().into_owned()),
    );
    doc.insert("pose_sha256".to_owned(), json!(sha256_hex(&pose_bytes)));
    doc.insert("period_ns".to_owned(), json!(period_ns));
    doc.insert(
        "scenario".to_owned(),
        json!({
            "actuation_delay_steps": sim_meta
                .and_then(|s| s.get("default_actuation_delay_steps"))
                .and_then(Value::as_u64)
                .unwrap_or(0),
            "actuator": actuator_cfg,
            "self_collision": sim_meta
                .and_then(|s| s.get("default_self_collision"))
                .and_then(Value::as_bool)
                .unwrap_or(true),
            "support_geoms": support_geoms,
        }),
    );
    doc.insert(
        "canonical_policy_binding_sha256".to_owned(),
        json!("0".repeat(64)),
    );

    let has_gimbal = sim_meta
        .and_then(|s| s.get("gimbal_joints"))
        .and_then(Value::as_array)
        .is_some_and(|a| !a.is_empty());
    if has_gimbal && let Some(default_head) = load_default_head_actuators(repo_root)? {
        doc.insert("head".to_owned(), Value::Object(default_head));
    }

    let declared_cam = scene_doc
        .get("camera_mount")
        .filter(|v| v.is_object())
        .or_else(|| {
            sim_meta
                .and_then(|s| s.get("camera_mount"))
                .filter(|v| v.is_object())
        });
    if let Some(cam) = declared_cam {
        doc.insert("camera_mount".to_owned(), cam.clone());
    } else if ctx.has_head_roll && !ctx.has_head_camera {
        doc.insert("camera_mount".to_owned(), default_head_camera_mount());
    }

    let mut cached_world_bundle = None;
    if world_mode == "interactive_sandbox" {
        let bundle_dir = repo_root
            .join("simulation")
            .join("worlds")
            .join("studio-interactive");
        if bundle_dir.join("world.json").is_file() {
            let bundle = load_world_bundle(&bundle_dir, None)?;
            doc.insert(
                "world_overlay".to_owned(),
                json!({
                    "bundle_dir": bundle.root_dir.to_string_lossy(),
                    "manifest_sha256": bundle.bundle_sha256,
                }),
            );
            cached_world_bundle = Some(bundle);
        }
    }
    Ok(Some((doc, ctx, cached_world_bundle)))
}

/// Resolves explicit/env/run-dir MuJoCo config file, or synthesizes a default config in-memory.
pub fn discover_mujoco_config(
    run_dir: &Path,
    repo_root: &Path,
    world_mode: &str,
) -> Result<DiscoveredMujocoConfig> {
    let discovered = discover_mujoco_config_with_cache(run_dir, repo_root, world_mode)?;
    Ok((discovered.config_path, discovered.config_doc))
}

pub(crate) fn discover_mujoco_config_with_cache(
    run_dir: &Path,
    repo_root: &Path,
    world_mode: &str,
) -> Result<DiscoveredMujocoWithCache> {
    if let Some(env_cfg) = env_path("ONBOARD_MUJOCO_CONFIG")
        && env_cfg.is_file()
    {
        return Ok(DiscoveredMujocoWithCache {
            config_path: Some(resolve_existing_or_abs(&env_cfg)),
            config_doc: None,
            scene_ctx: None,
            world_bundle: None,
        });
    }
    let run_cfg = run_dir.join("input-mujoco-config.json");
    if run_cfg.is_file() {
        return Ok(DiscoveredMujocoWithCache {
            config_path: Some(resolve_existing_or_abs(&run_cfg)),
            config_doc: None,
            scene_ctx: None,
            world_bundle: None,
        });
    }
    match synthesize_default_mujoco_config_with_cache(repo_root, world_mode)? {
        Some((doc, ctx, world_bundle)) => Ok(DiscoveredMujocoWithCache {
            config_path: None,
            config_doc: Some(doc),
            scene_ctx: Some(ctx),
            world_bundle,
        }),
        None => Ok(DiscoveredMujocoWithCache {
            config_path: None,
            config_doc: None,
            scene_ctx: None,
            world_bundle: None,
        }),
    }
}

/// Removes stale `*.sock` files inside `run_dir` before launching daemons (never called on `--print-plan`).
pub fn cleanup_stale_sockets(run_dir: &Path) -> Vec<PathBuf> {
    let mut removed = Vec::new();
    if !run_dir.is_dir() {
        return removed;
    }
    let Ok(rd) = fs::read_dir(run_dir) else {
        return removed;
    };
    let mut socks: Vec<PathBuf> = rd
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().and_then(|e| e.to_str()) == Some("sock"))
        .collect();
    socks.sort();
    for sock in socks {
        if let Ok(meta) = fs::symlink_metadata(&sock) {
            let ft = meta.file_type();
            if (ft.is_socket() || ft.is_symlink() || ft.is_file()) && fs::remove_file(&sock).is_ok()
            {
                removed.push(sock);
            }
        }
    }
    removed
}

/// Auto-discovers existing relay endpoint and credentials directory from `run_dir` (never synthesizes tokens).
pub fn discover_relay_settings(run_dir: &Path) -> (Option<String>, Option<PathBuf>) {
    let mut endpoint = None;
    let cfg_path = run_dir.join("relay-config.json");
    if cfg_path.is_file()
        && let Ok(raw) = fs::read(&cfg_path)
        && let Ok(Value::Object(doc)) = serde_json::from_slice::<Value>(&raw)
        && let Some(raw_ep) = doc.get("endpoint").and_then(Value::as_str)
    {
        let trimmed = raw_ep.trim();
        if trimmed.starts_with("wss://") || trimmed.starts_with("ws://") {
            endpoint = Some(trimmed.to_owned());
        }
    }
    let creds = run_dir.join("relay-creds");
    let creds_dir = (creds.is_dir() && creds.join("realtime-api-token").is_file())
        .then(|| resolve_existing_or_abs(&creds));
    (endpoint, creds_dir)
}

/// Locates `node` executable on `PATH`.
pub fn discover_node_bin() -> Option<PathBuf> {
    which_executable("node")
}
