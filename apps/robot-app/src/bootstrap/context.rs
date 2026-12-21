// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Cohesive domain composition root (`AppContext`) wiring in-process skill catalog and runtime ports.
//!
//! Owns all Layer 0..3.5 domains with embedded in-process `onboard-skill-sdk` catalog loading and
//! constructs narrow dependency bundles ([`AgentServerDeps`], [`VoiceSessionDeps`]) so Layer-3.5
//! domains stay strictly acyclic from Layer-4 `bootstrap`.

use std::{
    path::PathBuf,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
};

use onboard_robot_control_sdk::{ControlRequest, ControlResponse, MAX_BODY_JOINTS};
use onboard_skill_sdk::RuntimeSkillCatalog;
use serde_json::{Value, json};
use tokio::sync::watch;

use crate::{
    agent::{AgentServerDeps, AgentSessionHub},
    http_common::control_error_code_str,
    media::{MediaService, RobotPreview},
    motion::{SseBroadcastHub, TelemetrySampler},
    ports::{CorePort, JointLimit, MediaPort, RobotTopology},
    recording::{RECORDER_CHANNELS, RecorderHandle, format_recorder_track_detail},
    safety::{
        authority::{AuthorityGate, MotionDomain, MotionWritePermit},
        estop::DirectEStopClient,
    },
    simulation::SceneGateway,
    tasks::TaskExecutor,
    voice::{VoiceSessionConfig, VoiceSessionDeps},
};

/// Precomputed topology & static recorder descriptors invariant across SSE ticks.
pub struct StaticSnapshotMeta {
    pub topology_json: Value,
    pub body_joints: Vec<(String, Option<JointLimit>)>,
    pub recorder_track_details: Vec<String>,
}

impl StaticSnapshotMeta {
    fn from_topology(topology: &RobotTopology) -> Self {
        let body_count = topology.body_joint_names.len().min(MAX_BODY_JOINTS);
        let body_joints = (0..body_count)
            .map(|i| (topology.body_joint_name(i), topology.body_joint_limit(i)))
            .collect();
        let gimbal_axis_names = topology.gimbal_axis_names();
        let topology_json = json!({
            "trusted": topology.trusted,
            "body_joints": topology.body_joint_names,
            "gimbal_axis_joints": gimbal_axis_names,
            "gimbal_axes": topology.gimbal_axes_present(),
            "control_hz": topology.control_hz,
        });
        let recorder_track_details = RECORDER_CHANNELS
            .iter()
            .map(|spec| {
                format_recorder_track_detail(
                    spec.id,
                    topology.body_joint_names.len(),
                    topology.gimbal_axis_count(),
                )
            })
            .collect();
        Self {
            topology_json,
            body_joints,
            recorder_track_details,
        }
    }
}

/// Configuration bundle used to construct [`AppContext`].
pub struct AppContextConfig {
    pub instance_id: String,
    pub estop: DirectEStopClient,
    pub control_socket: Option<PathBuf>,
    pub expected_core_uid: Option<u32>,
    pub media_socket: Option<PathBuf>,
    pub expected_media_uid: Option<u32>,
    pub relay_socket: Option<PathBuf>,
    pub active_release_path: Option<PathBuf>,
    pub skill_catalog: Option<RuntimeSkillCatalog>,
    pub topology: RobotTopology,
    pub robot_preview: Option<Arc<RobotPreview>>,
    pub recordings_dir: PathBuf,
    pub voice_config: VoiceSessionConfig,
    pub scene: SceneGateway,
    pub read_only: bool,
}

/// Cohesive domain composition root for `robot-app`.
pub struct AppContext {
    pub instance_id: String,
    pub read_only: bool,
    pub estop: Arc<DirectEStopClient>,
    pub authority: Arc<AuthorityGate>,
    pub agent_hub: Arc<AgentSessionHub>,
    pub topology: Arc<RobotTopology>,
    pub snapshot_meta: StaticSnapshotMeta,
    pub core: CorePort,
    pub safety_core: CorePort,
    pub active_release_path: Option<PathBuf>,
    pub relay_socket: Option<PathBuf>,
    pub recordings_dir: PathBuf,
    pub recorder: Arc<RecorderHandle>,
    pub sampler: Arc<TelemetrySampler>,
    pub sse_hub: Arc<SseBroadcastHub>,
    pub tasks: Arc<TaskExecutor>,
    pub media: Arc<MediaService>,
    pub robot_preview: Option<Arc<RobotPreview>>,
    pub voice_config: VoiceSessionConfig,
    pub scene: Arc<SceneGateway>,
    agent_deps: Arc<AgentServerDeps>,
    pub event_seq: AtomicU64,
    shutdown_tx: watch::Sender<bool>,
}

impl AppContext {
    pub fn build(cfg: AppContextConfig) -> Arc<Self> {
        let estop = Arc::new(cfg.estop);
        let authority = Arc::new(AuthorityGate::new());
        let agent_hub = AgentSessionHub::new(Arc::clone(&authority));
        let core = CorePort::new(cfg.control_socket.clone(), cfg.expected_core_uid);
        let safety_core = CorePort::new(cfg.control_socket, cfg.expected_core_uid);
        let media_port = MediaPort::new(cfg.media_socket, cfg.expected_media_uid);
        let recorder = Arc::new(RecorderHandle::new());
        let sampler = Arc::new(TelemetrySampler::with_release_and_authority(
            core.clone(),
            Arc::clone(&recorder),
            cfg.active_release_path.clone(),
            Some(Arc::clone(&authority)),
        ));
        let sse_hub = Arc::new(SseBroadcastHub::new());
        let scene = Arc::new(cfg.scene);
        let topology = Arc::new(cfg.topology);
        let snapshot_meta = StaticSnapshotMeta::from_topology(&topology);
        let tasks = Arc::new(TaskExecutor::new(
            core.clone(),
            safety_core.clone(),
            Arc::clone(&sampler),
            Arc::clone(&estop),
            Arc::clone(&authority),
            Arc::clone(&topology),
            Arc::clone(&scene),
            cfg.skill_catalog.map(Arc::new),
            cfg.read_only,
        ));
        let media = Arc::new(MediaService::new(media_port, Arc::clone(&recorder)));
        let weak_media = Arc::downgrade(&media);
        sampler.set_platform_digest_hook(Arc::new(move || {
            if let Some(m) = weak_media.upgrade() {
                m.wake();
            }
        }));
        let agent_deps = Arc::new(AgentServerDeps::new(
            cfg.instance_id.clone(),
            cfg.read_only,
            Arc::clone(&estop),
            Arc::clone(&authority),
            Arc::clone(&agent_hub),
            Arc::clone(&topology),
            Arc::clone(&sampler),
            Arc::clone(&tasks),
            Arc::clone(&media),
            cfg.robot_preview.as_ref().map(Arc::clone),
        ));
        let (shutdown_tx, _shutdown_rx) = watch::channel(false);

        Arc::new(Self {
            instance_id: cfg.instance_id,
            read_only: cfg.read_only,
            estop,
            authority,
            agent_hub,
            topology,
            snapshot_meta,
            core,
            safety_core,
            active_release_path: cfg.active_release_path,
            relay_socket: cfg.relay_socket,
            recordings_dir: cfg.recordings_dir,
            recorder,
            sampler,
            sse_hub,
            tasks,
            media,
            robot_preview: cfg.robot_preview,
            voice_config: cfg.voice_config,
            scene,
            agent_deps,
            event_seq: AtomicU64::new(0),
            shutdown_tx,
        })
    }

    /// Subscribes to the dedicated shutdown watch signal strictly owned by [`AppContext`].
    pub fn subscribe_shutdown(&self) -> watch::Receiver<bool> {
        self.shutdown_tx.subscribe()
    }

    pub fn next_event_seq(&self) -> u64 {
        self.event_seq.fetch_add(1, Ordering::AcqRel) + 1
    }

    pub fn resolved_platform_digest(&self) -> [u8; 32] {
        self.sampler.resolved_platform_digest()
    }

    fn invoke_core_take_authority(&self) -> Result<u64, String> {
        if !self.core.is_configured() {
            return Err("robot-core socket is not configured for TakeAuthority".into());
        }
        let boot_id = self
            .sampler
            .cached()
            .or_else(|| self.sampler.refresh())
            .map_or(0, |s| s.boot_id);
        if boot_id == 0 {
            return Err("robot-core snapshot unavailable for TakeAuthority".into());
        }
        match self.core.call(&ControlRequest::TakeAuthority {
            expected_boot_id: boot_id,
        }) {
            Ok(ControlResponse::AuthorityTaken {
                authority_epoch, ..
            }) => {
                self.authority.fence_body_launch();
                let _ = self.sampler.refresh();
                Ok(authority_epoch)
            }
            Ok(ControlResponse::Rejected { code, message, .. }) => {
                let slug = control_error_code_str(code);
                if message.trim().is_empty() {
                    Err(format!("robot-core rejected TakeAuthority ({slug})"))
                } else {
                    Err(format!(
                        "robot-core rejected TakeAuthority ({slug}): {message}"
                    ))
                }
            }
            Ok(_) => Err("unexpected response from robot-core for TakeAuthority".into()),
            Err(e) => Err(format!("robot-core TakeAuthority request failed: {e}")),
        }
    }

    /// Unified operator physical authority takeover: fails closed if Core `TakeAuthority` fails,
    /// preserving `OperatorPending` and existing freezes so ordinary writes cannot bypass
    /// Core authority fencing.
    pub fn claim_operator_authority(&self) -> Result<u64, (&'static str, String)> {
        self.authority
            .claim_operator(|| self.invoke_core_take_authority())
    }

    /// Claims operator physical authority and issues a typed [`MotionWritePermit`] for `domain`
    /// verified uniformly inside `TaskExecutor`'s Core send lock.
    pub fn claim_operator_permit(
        &self,
        domain: MotionDomain,
    ) -> Result<MotionWritePermit, (&'static str, String)> {
        self.authority
            .claim_operator_permit(domain, || self.invoke_core_take_authority())
    }

    /// Builds a narrow Layer 0..3.5 dependency bundle for a voice WebSocket session.
    pub fn voice_session_deps(&self) -> VoiceSessionDeps {
        VoiceSessionDeps {
            relay_socket: self.relay_socket.clone(),
            estop: Arc::clone(&self.estop),
            authority: Arc::clone(&self.authority),
            agent_hub: Arc::clone(&self.agent_hub),
            sampler: Arc::clone(&self.sampler),
            tasks: Arc::clone(&self.tasks),
            media: Arc::clone(&self.media),
            topology: Arc::clone(&self.topology),
            config: self.voice_config.clone(),
        }
    }

    /// Returns the shared narrow Layer 0..3.5 dependency bundle for the Agent UDS server.
    pub fn agent_server_deps(&self) -> Arc<AgentServerDeps> {
        Arc::clone(&self.agent_deps)
    }

    pub fn spawn_background_loops(&self) {
        self.sampler.spawn_recorder_sampler_loop(
            self.topology.control_hz,
            Arc::clone(&self.sse_hub),
            self.subscribe_shutdown(),
        );
        let weak_sampler = Arc::downgrade(&self.sampler);
        self.media.spawn_background_media_loop(
            Arc::clone(&self.sse_hub),
            self.subscribe_shutdown(),
            move || {
                weak_sampler
                    .upgrade()
                    .map_or([0u8; 32], |s| s.resolved_platform_digest())
            },
        );
        let weak_sse_hub = Arc::downgrade(&self.sse_hub);
        let scene_wake = self.sse_hub.subscribe_wake();
        self.scene.spawn_pose_cache_loop(
            self.topology.control_hz,
            scene_wake,
            self.subscribe_shutdown(),
            move || {
                weak_sse_hub
                    .upgrade()
                    .is_some_and(|h| h.subscriber_count() > 0)
            },
        );
    }
}

impl Drop for AppContext {
    fn drop(&mut self) {
        // Broadcast shutdown first so every background loop exits deterministically even if
        // sibling Arcs remain alive, then wake parked hubs.
        let _ = self.shutdown_tx.send(true);
        self.sse_hub.wake();
        self.sampler.wake_recorder();
        self.media.wake();
        self.recorder.wake();
    }
}
