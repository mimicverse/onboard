// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-3a `SimDesktopStack` configuration, auto-discovery binding, argv planning,
//! and `--print-plan` JSON formatting.

use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};

use anyhow::{Result, ensure};
use onboard_sim_engine::{WorldBundle, contracts::DEFAULT_CONTROL_PERIOD_NS};
use serde_json::{Map, Value, json};

use crate::{
    args::LaunchArgs,
    bundle_archive::extract_skill_period_ns,
    contracts::{
        SOCKET_AGENT, SOCKET_CONTROL, SOCKET_HAL_MEDIA, SOCKET_HAL_RT, SOCKET_POSE, SOCKET_RELAY,
        SOCKET_SIM_WORLD, current_uid, resolve_camera_mount_name,
    },
    discover::{
        default_repo_root, discover_mujoco_config_with_cache, discover_mujoco_lib,
        discover_node_bin, discover_onboard_binary, discover_ort_lib, discover_relay_settings,
        discover_robot_core, discover_skills_dir,
    },
    scene_topology::{
        SceneContext, load_scene_context, resolve_effective_period_ns, resolve_existing_or_abs,
    },
};

/// Paths produced by [`crate::materialize::materialize_runtime_bundle`].
#[derive(Clone, Debug)]
pub struct MaterializedFiles {
    pub active_release: PathBuf,
    pub robot_core_config: PathBuf,
    pub resolved_topology: Option<PathBuf>,
    pub resolved_limits: Option<PathBuf>,
    pub mujoco_worker_config: Option<PathBuf>,
    pub relay_config: Option<PathBuf>,
    pub relay_creds_dir: Option<PathBuf>,
    pub camera_name: String,
}

/// Resolved launch specification for an optional S2 `agent-host` sidecar.
#[derive(Clone, Debug)]
pub struct AgentHostLaunch {
    pub node_bin: PathBuf,
    pub entry_script: PathBuf,
    pub config_path: PathBuf,
    pub credentials_dir: Option<PathBuf>,
}

/// Complete resolved desktop simulation stack configuration.
#[derive(Clone, Debug)]
pub struct SimDesktopStack {
    pub run_dir: PathBuf,
    pub world_mode: String,
    pub world_artifact_dir: Option<PathBuf>,
    pub http_bind: String,
    pub sim_hald: PathBuf,
    pub sim_mediad: PathBuf,
    pub robot_core: PathBuf,
    pub robot_app: PathBuf,
    pub cloud_relay: Option<PathBuf>,
    pub skills_dir: Option<PathBuf>,
    pub active_release: Option<PathBuf>,
    pub ort_lib: Option<PathBuf>,
    pub mujoco_lib: Option<PathBuf>,
    pub mujoco_config: Option<PathBuf>,
    pub mujoco_config_doc: Option<Map<String, Value>>,
    pub cached_scene_ctx: Option<SceneContext>,
    pub cached_world_bundle: Option<WorldBundle>,
    pub repo_root: Option<PathBuf>,
    pub uid: Option<u32>,
    pub relay_console_uid: Option<u32>,
    pub realtime_endpoint: Option<String>,
    pub realtime_credentials_dir: Option<PathBuf>,
    pub topology_sha256: Option<String>,
    pub calibration_sha256: Option<String>,
    pub resolved_limits_sha256: Option<String>,
    pub agent_host_config: Option<PathBuf>,
    pub agent_host_dir: Option<PathBuf>,
    pub agent_host_credentials_dir: Option<PathBuf>,
    pub node_bin: Option<PathBuf>,
    pub world_overlay: Option<PathBuf>,
    pub multi_robot_count: Option<usize>,
    pub read_only: bool,
}

pub(crate) fn path_str(p: &Path) -> String {
    p.to_string_lossy().into_owned()
}

impl SimDesktopStack {
    /// Resolves CLI options with portable auto-discovery for every omitted runtime path.
    ///
    /// All `ONBOARD_REALTIME_*` and `ONBOARD_AGENT_*` env defaults are resolved ONCE inside
    /// [`LaunchArgs::parse_from_iter_with_env`] so `parse_from_iter` never leaks ambient env vars.
    pub fn from_launch_args(args: &LaunchArgs, default_root: &Path) -> Result<Self> {
        let run_dir = resolve_existing_or_abs(&args.run_dir);
        let repo_root_override = args.repo_root.as_deref().map(resolve_existing_or_abs);
        let repo_root = repo_root_override
            .clone()
            .unwrap_or_else(|| default_root.to_path_buf());
        let prefer_exe_sibling = repo_root_override.is_none();

        let sim_hald = args.sim_hald.clone().unwrap_or_else(|| {
            discover_onboard_binary("sim-hald", &repo_root, prefer_exe_sibling)
                .unwrap_or_else(|| PathBuf::from("sim-hald"))
        });
        let sim_mediad = args.sim_mediad.clone().unwrap_or_else(|| {
            discover_onboard_binary("sim-mediad", &repo_root, prefer_exe_sibling)
                .unwrap_or_else(|| PathBuf::from("sim-mediad"))
        });
        let robot_core = args.robot_core.clone().unwrap_or_else(|| {
            discover_robot_core(&repo_root).unwrap_or_else(|| PathBuf::from("robot-core"))
        });
        let robot_app = args.robot_app.clone().unwrap_or_else(|| {
            discover_onboard_binary("robot-app", &repo_root, prefer_exe_sibling)
                .unwrap_or_else(|| PathBuf::from("robot-app"))
        });

        let (run_endpoint, run_creds) = discover_relay_settings(&run_dir);
        let endpoint = args
            .realtime_endpoint
            .clone()
            .or(run_endpoint)
            .map(|s| s.trim().to_owned())
            .filter(|s| !s.is_empty());
        let creds_dir = args
            .realtime_credentials_dir
            .clone()
            .or(run_creds)
            .map(|p| resolve_existing_or_abs(&p));
        let cloud_relay = args.cloud_relay.clone().or_else(|| {
            if endpoint.is_some() && creds_dir.is_some() {
                discover_onboard_binary("onboard-realtime-relay", &repo_root, prefer_exe_sibling)
            } else {
                None
            }
        });

        let mujoco_lib = match &args.mujoco_lib {
            Some(p) => Some(resolve_existing_or_abs(p)),
            None => discover_mujoco_lib(),
        };
        let ort_lib = match &args.ort_lib {
            Some(p) => Some(resolve_existing_or_abs(p)),
            None => discover_ort_lib(Some(&run_dir), mujoco_lib.as_deref()),
        };
        let skills_dir = match &args.skills_dir {
            Some(p) => Some(resolve_existing_or_abs(p)),
            None => discover_skills_dir(&run_dir),
        };
        let (mujoco_config, mujoco_config_doc, cached_scene_ctx, cached_world_bundle) =
            match &args.mujoco_config {
                Some(p) => (Some(resolve_existing_or_abs(p)), None, None, None),
                None => {
                    let disc =
                        discover_mujoco_config_with_cache(&run_dir, &repo_root, &args.world_mode)?;
                    (
                        disc.config_path,
                        disc.config_doc,
                        disc.scene_ctx,
                        disc.world_bundle,
                    )
                }
            };

        Ok(Self {
            run_dir,
            world_mode: args.world_mode.clone(),
            world_artifact_dir: args
                .world_artifact_dir
                .as_deref()
                .map(resolve_existing_or_abs),
            http_bind: args.bind.clone(),
            sim_hald,
            sim_mediad,
            robot_core,
            robot_app,
            cloud_relay,
            skills_dir,
            active_release: args.active_release.as_deref().map(resolve_existing_or_abs),
            ort_lib,
            mujoco_lib,
            mujoco_config,
            mujoco_config_doc,
            cached_scene_ctx,
            cached_world_bundle,
            repo_root: repo_root_override,
            uid: None,
            relay_console_uid: args.relay_console_uid,
            realtime_endpoint: endpoint,
            realtime_credentials_dir: creds_dir,
            topology_sha256: args.topology_sha256.clone(),
            calibration_sha256: args.calibration_sha256.clone(),
            resolved_limits_sha256: args.resolved_limits_sha256.clone(),
            agent_host_config: args
                .agent_host_config
                .as_deref()
                .map(resolve_existing_or_abs),
            agent_host_dir: args.agent_host_dir.as_deref().map(resolve_existing_or_abs),
            agent_host_credentials_dir: args
                .agent_host_credentials_dir
                .as_deref()
                .map(resolve_existing_or_abs),
            node_bin: args.node_bin.as_deref().map(resolve_existing_or_abs),
            world_overlay: args.world_overlay.as_deref().map(resolve_existing_or_abs),
            multi_robot_count: args.multi_robot_count,
            read_only: args.read_only,
        })
    }

    pub fn socket_path(&self, name: &str) -> PathBuf {
        self.run_dir.join(name)
    }

    pub fn resolved_active_release(&self) -> PathBuf {
        self.active_release
            .clone()
            .unwrap_or_else(|| self.run_dir.join("active-release.bin"))
    }

    pub fn resolved_skills_dir(&self) -> PathBuf {
        self.skills_dir
            .clone()
            .unwrap_or_else(|| self.run_dir.join("skills"))
    }

    pub fn has_mujoco_config(&self) -> bool {
        self.mujoco_config.is_some() || self.mujoco_config_doc.is_some()
    }

    pub fn resolved_world_artifact_dir(&self) -> Option<PathBuf> {
        if let Some(ref p) = self.world_artifact_dir {
            return Some(p.clone());
        }
        self.has_mujoco_config()
            .then(|| self.run_dir.join("world-artifact"))
    }

    pub fn resolved_mujoco_config(&self) -> Option<PathBuf> {
        self.has_mujoco_config()
            .then(|| self.run_dir.join("mujoco-worker.json"))
    }

    pub fn resolved_repo_root(&self) -> PathBuf {
        self.repo_root.clone().unwrap_or_else(default_repo_root)
    }

    pub fn effective_uid(&self) -> Result<u32> {
        match self.uid {
            Some(u) => Ok(u),
            None => current_uid(),
        }
    }

    pub(crate) fn load_mujoco_doc(&self) -> Option<Map<String, Value>> {
        if let Some(ref doc) = self.mujoco_config_doc {
            return Some(doc.clone());
        }
        let path = self.mujoco_config.as_ref()?;
        if !path.is_file() {
            return None;
        }
        let raw = fs::read(path).ok()?;
        let val: Value = serde_json::from_slice(&raw).ok()?;
        val.as_object().cloned()
    }

    pub(crate) fn resolved_relay_settings(&self) -> Option<(String, PathBuf)> {
        self.cloud_relay.as_ref()?;
        let endpoint = self
            .realtime_endpoint
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())?
            .to_owned();
        let creds_dir = self.realtime_credentials_dir.clone()?;
        Some((endpoint, creds_dir))
    }

    pub fn relay_enabled(&self) -> bool {
        self.resolved_relay_settings().is_some()
    }

    pub fn resolved_agent_host_launch(&self) -> Option<AgentHostLaunch> {
        let cfg_path = self.agent_host_config.clone()?;
        if !cfg_path.is_file() {
            return None;
        }
        let host_dir = self
            .agent_host_dir
            .clone()
            .unwrap_or_else(|| self.resolved_repo_root().join("apps").join("agent-host"));
        let entry = host_dir.join("src").join("start.mjs");
        if !entry.is_file() {
            return None;
        }
        let node = self.node_bin.clone().or_else(discover_node_bin)?;
        if !node.is_file() {
            return None;
        }
        Some(AgentHostLaunch {
            node_bin: node,
            entry_script: entry,
            config_path: cfg_path,
            credentials_dir: self.agent_host_credentials_dir.clone(),
        })
    }

    pub fn agent_host_enabled(&self) -> bool {
        self.resolved_agent_host_launch().is_some()
    }

    pub(crate) fn resolve_launch_period_ns(
        &self,
        mj_doc: Option<&Map<String, Value>>,
        skills_dir: Option<&Path>,
        policy_ids: Option<&BTreeSet<String>>,
        scene_doc: Option<&Map<String, Value>>,
        profiles: Option<&BTreeMap<String, Map<String, Value>>>,
    ) -> Result<u64> {
        let mj_base = self.mujoco_config.as_deref().and_then(Path::parent);
        let mj_period = resolve_effective_period_ns(mj_doc, mj_base, scene_doc)?;
        let skill_period = extract_skill_period_ns(skills_dir, policy_ids, profiles)?;
        if let (Some(mp), Some(sp)) = (mj_period, skill_period) {
            ensure!(
                mp == sp,
                "simulation period mismatch: mujoco/scene={mp}ns vs skill control_profile={sp}ns"
            );
        }
        Ok(mj_period
            .or(skill_period)
            .unwrap_or(DEFAULT_CONTROL_PERIOD_NS))
    }

    /// Computes the ordered list of `(process_name, argv)` pairs for launching or `--print-plan`.
    pub fn process_specs(&self, period_ns: Option<u64>) -> Result<Vec<(String, Vec<String>)>> {
        self.process_specs_with_materialized(period_ns, None)
    }

    /// Computes ordered `(process_name, argv)` pairs reusing already-materialized metadata
    /// without re-reading config files from disk and gating `--topology`/`--limits` strictly on
    /// actual materialized file presence.
    pub fn process_specs_with_materialized(
        &self,
        period_ns: Option<u64>,
        materialized: Option<&MaterializedFiles>,
    ) -> Result<Vec<(String, Vec<String>)>> {
        let active_rel = materialized
            .map(|m| m.active_release.clone())
            .unwrap_or_else(|| self.resolved_active_release());
        let artifact_dir = self.resolved_world_artifact_dir();
        let mj_cfg = materialized
            .and_then(|m| m.mujoco_worker_config.clone())
            .or_else(|| self.resolved_mujoco_config());
        let uid_str = self.effective_uid()?.to_string();

        let (eff_period_ns, camera_name) = match (period_ns, materialized) {
            (Some(p), Some(mat)) => (p, mat.camera_name.clone()),
            _ => {
                let mj_doc = self.load_mujoco_doc();
                let cam = materialized
                    .map(|m| m.camera_name.clone())
                    .unwrap_or_else(|| resolve_camera_mount_name(mj_doc.as_ref()));
                let p = match period_ns {
                    Some(p) => p,
                    None => {
                        let mj_base = self.mujoco_config.as_deref().and_then(Path::parent);
                        let owned_ctx;
                        let scene_doc = match self.cached_scene_ctx.as_ref() {
                            Some(ctx) => ctx.doc.as_ref(),
                            None => {
                                owned_ctx = load_scene_context(mj_doc.as_ref(), mj_base)?;
                                owned_ctx.doc.as_ref()
                            }
                        };
                        self.resolve_launch_period_ns(
                            mj_doc.as_ref(),
                            self.skills_dir.as_deref(),
                            None,
                            scene_doc,
                            None,
                        )?
                    }
                };
                (p, cam)
            }
        };

        let mut sim_hald_argv = vec![
            path_str(&self.sim_hald),
            "--hal-socket".to_owned(),
            path_str(&self.socket_path(SOCKET_HAL_RT)),
            "--world-socket".to_owned(),
            path_str(&self.socket_path(SOCKET_SIM_WORLD)),
            "--world-mode".to_owned(),
            self.world_mode.clone(),
            "--active-release".to_owned(),
            path_str(&active_rel),
            "--period-ns".to_owned(),
            eff_period_ns.to_string(),
            "--allowed-core-uid".to_owned(),
            uid_str.clone(),
            "--allowed-emergency-uid".to_owned(),
            uid_str.clone(),
        ];
        if let Some(ref art) = artifact_dir {
            sim_hald_argv.push("--world-artifact-dir".to_owned());
            sim_hald_argv.push(path_str(art));
        }
        if let Some(ref lib) = self.mujoco_lib {
            sim_hald_argv.push("--mujoco-lib".to_owned());
            sim_hald_argv.push(path_str(lib));
        }
        if let Some(ref cfg) = mj_cfg {
            sim_hald_argv.push("--mujoco-config".to_owned());
            sim_hald_argv.push(path_str(cfg));
        }

        let mut sim_mediad_argv = vec![
            path_str(&self.sim_mediad),
            "--media-socket".to_owned(),
            path_str(&self.socket_path(SOCKET_HAL_MEDIA)),
            "--active-release".to_owned(),
            path_str(&active_rel),
            "--allowed-uid".to_owned(),
            uid_str.clone(),
        ];
        if let Some(ref lib) = self.mujoco_lib {
            sim_mediad_argv.push("--mujoco-lib".to_owned());
            sim_mediad_argv.push(path_str(lib));
        }
        if let Some(ref art) = artifact_dir {
            sim_mediad_argv.push("--world-artifact-dir".to_owned());
            sim_mediad_argv.push(path_str(art));
            sim_mediad_argv.push("--camera-name".to_owned());
            sim_mediad_argv.push(camera_name);
        }
        if mj_cfg.is_some() {
            sim_mediad_argv.push("--pose-socket".to_owned());
            sim_mediad_argv.push(path_str(&self.socket_path(SOCKET_POSE)));
        }

        let mut robot_app_argv = vec![
            path_str(&self.robot_app),
            "--bind".to_owned(),
            self.http_bind.clone(),
            "--hal-socket".to_owned(),
            path_str(&self.socket_path(SOCKET_HAL_RT)),
            "--media-socket".to_owned(),
            path_str(&self.socket_path(SOCKET_HAL_MEDIA)),
            "--control-socket".to_owned(),
            path_str(&self.socket_path(SOCKET_CONTROL)),
            "--agent-socket".to_owned(),
            path_str(&self.socket_path(SOCKET_AGENT)),
            "--sim-world-socket".to_owned(),
            path_str(&self.socket_path(SOCKET_SIM_WORLD)),
            "--active-release".to_owned(),
            path_str(&active_rel),
            "--skills-dir".to_owned(),
            path_str(&self.resolved_skills_dir()),
            "--recordings-dir".to_owned(),
            path_str(&self.run_dir.join("recordings")),
            "--state-dir".to_owned(),
            path_str(&self.run_dir.join("state")),
            "--expected-hal-uid".to_owned(),
            uid_str.clone(),
            "--expected-media-uid".to_owned(),
            uid_str.clone(),
            "--expected-core-uid".to_owned(),
            uid_str,
        ];
        if self.read_only {
            robot_app_argv.push("--read-only".to_owned());
        }

        // Gate --topology / --limits strictly on actual materialized file presence on disk.
        let topo_path = materialized
            .and_then(|m| m.resolved_topology.clone())
            .filter(|p| p.is_file())
            .or_else(|| {
                let p = self.run_dir.join("resolved-topology.json");
                p.is_file().then_some(p)
            });
        if let Some(ref p) = topo_path {
            robot_app_argv.push("--topology".to_owned());
            robot_app_argv.push(path_str(p));
        }
        let limits_path = materialized
            .and_then(|m| m.resolved_limits.clone())
            .filter(|p| p.is_file())
            .or_else(|| {
                let p = self.run_dir.join("resolved-limits.json");
                p.is_file().then_some(p)
            });
        if let Some(ref p) = limits_path {
            robot_app_argv.push("--limits".to_owned());
            robot_app_argv.push(path_str(p));
        }
        if self.relay_enabled() {
            robot_app_argv.push("--relay-socket".to_owned());
            robot_app_argv.push(path_str(&self.socket_path(SOCKET_RELAY)));
        }

        let mut specs = vec![
            ("sim-hald".to_owned(), sim_hald_argv),
            ("sim-mediad".to_owned(), sim_mediad_argv),
            (
                "robot-core".to_owned(),
                vec![
                    path_str(&self.robot_core),
                    "--config".to_owned(),
                    path_str(&self.run_dir.join("robot-core.json")),
                ],
            ),
            ("robot-app".to_owned(), robot_app_argv),
        ];

        if self.relay_enabled()
            && let Some(ref relay_bin) = self.cloud_relay
        {
            specs.push((
                "cloud-relay".to_owned(),
                vec![
                    path_str(relay_bin),
                    "serve".to_owned(),
                    "--config".to_owned(),
                    path_str(&self.run_dir.join("relay-config.json")),
                ],
            ));
        }
        if let Some(agent) = self.resolved_agent_host_launch() {
            specs.push((
                "agent-host".to_owned(),
                vec![path_str(&agent.node_bin), path_str(&agent.entry_script)],
            ));
        }
        Ok(specs)
    }

    /// Formats the `--print-plan` JSON document without creating or deleting runtime files.
    pub fn build_plan_json(&self) -> Result<Value> {
        let specs = self.process_specs(None)?;
        let procs: Vec<Value> = specs
            .into_iter()
            .map(|(name, argv)| json!({ "name": name, "argv": argv }))
            .collect();
        Ok(json!({
            "schema_version": 1,
            "release": env!("CARGO_PKG_VERSION"),
            "world_mode": self.world_mode,
            "run_dir": path_str(&self.run_dir),
            "active_release": path_str(&self.resolved_active_release()),
            "processes": procs,
        }))
    }
}
