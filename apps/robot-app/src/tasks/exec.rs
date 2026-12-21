// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Layer-3 unified skill catalog & motion execution orchestrator (`TaskExecutor`) shared by
//! HTTP, Agent, Voice, and (under `feature = "simulation"`) scenario testing.
//!
//! Centralizes:
//! - ONE guarded Core write path (`call_guarded_ordinary`) resolving live Core fences inside the
//!   send lock and uniformly freezing indeterminate domains on `Indeterminate`.
//! - ONE body-start preparation pipeline (`prepare_body_start_context`) used by `StartPolicy`,
//!   `StartManual`, `StartPlayback`, `PreparePose`, and simulation episodes.
//! - ONE torque-off wait loop (`wait_for_deenergize`) shared by `execute_pose_reset` and
//!   simulation episode resets.

use std::sync::{
    Arc,
    atomic::{AtomicU64, Ordering},
};
#[cfg(feature = "simulation")]
use std::{
    sync::Mutex,
    thread,
    time::{Duration, Instant},
};

use http::{Response, StatusCode};
use onboard_hardware_sdk::release::ActiveRelease;
use onboard_robot_control_sdk::{
    ControlErrorCode, ControlRequest, ControlResponse, MotionSnapshot, PlatformInfo,
    PolicyLaunchSpec, SkillChannelValue, SkillInput, StartIntent,
};
use onboard_skill_sdk::{ChannelValues, ExecutionModel, RuntimeSkillCatalog};
use serde_json::{Value, json};

use crate::{
    http_common::{
        AppBody, READ_ONLY_ERROR, control_error_code_str, control_error_to_status,
        humanize_reason_code, json_response,
    },
    motion::{ReleaseResolveError, TelemetrySampler, freeze_body_start_intent},
    ports::{CoreCallError, CorePort, RobotTopology},
    safety::{
        authority::{AuthorityGate, MotionWritePermit},
        estop::{DirectEStopClient, PendingAsyncTrip},
    },
    simulation::SceneGateway,
};

use super::catalog::{SkillInterfaceSummary, VoiceCatalogSnapshot, discover_voice_catalog_from};
pub use super::outcome::{BodyMotionArmOutcome, CompensatedReleaseOutcome, SkillStartOutcome};

/// Torque-off confirmation window multiplier relative to the effective control period.
#[cfg(feature = "simulation")]
const DEENERGIZE_CONFIRM_PERIOD_MULT: u32 = 30;
/// Minimum monotonic confirmation deadline for torque-off before pose reset.
#[cfg(feature = "simulation")]
const DEENERGIZE_CONFIRM_MIN_WINDOW: Duration = Duration::from_millis(600);
/// Bounds on the torque-off confirmation polling slice derived from `effective_control_period_ns`.
#[cfg(feature = "simulation")]
const DEENERGIZE_POLL_MIN_SLICE: Duration = Duration::from_millis(5);
#[cfg(feature = "simulation")]
const DEENERGIZE_POLL_MAX_SLICE: Duration = Duration::from_millis(25);

/// Origin of an emergency-stop trip (diagnostic/policy classification, zero heap allocation).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EmergencyStopOrigin {
    OperatorHttp,
    AgentUds,
    Voice,
}

/// Immediate synchronous result returned by [`TaskExecutor::begin_emergency_stop`].
pub struct EmergencyStopTrip {
    pub pending: PendingAsyncTrip,
    pub trip_id: u64,
    pub control_epoch: u64,
    pub origin: EmergencyStopOrigin,
}

/// Operator or voice motion exit kind (`Stop` = graceful ramp, `Release` = immediate torque-off).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExitKind {
    Stop,
    Release,
}

/// Policy governing desktop scene `set_skill_mode` failures during skill start.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SceneFailurePolicy {
    /// Fail closed before starting Core policy when the desktop scene rejects `set_skill_mode`.
    FailClosed,
    /// Proceed with Core policy start and return `scene_warning` inside [`SkillStartOutcome`].
    WarnAndContinue,
}

/// Single unified Layer-3 task failure type shared across skill starts, live inputs, direct
/// gimbal/motor commands, pose preparation, HTTP ingress, Agent UDS, and Realtime Voice.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TaskError {
    CoreRejected {
        code: ControlErrorCode,
        message: String,
    },
    Coded {
        status: StatusCode,
        code: &'static str,
        message: String,
    },
    Status(StatusCode, String),
}

impl TaskError {
    pub fn coded(status: StatusCode, code: &'static str, message: impl Into<String>) -> Self {
        Self::Coded {
            status,
            code,
            message: message.into(),
        }
    }

    pub fn from_core_call(e: &CoreCallError) -> Self {
        match e {
            CoreCallError::Cancelled(reason) => Self::Coded {
                status: StatusCode::CONFLICT,
                code: reason,
                message: humanize_reason_code(reason).into(),
            },
            CoreCallError::Indeterminate(_) => Self::Coded {
                status: StatusCode::GATEWAY_TIMEOUT,
                code: "command_indeterminate",
                message: e.to_string(),
            },
            CoreCallError::NotConfigured | CoreCallError::Transport(_) => Self::Coded {
                status: StatusCode::BAD_GATEWAY,
                code: "core_rpc_failed",
                message: e.to_string(),
            },
        }
    }

    pub fn message(&self) -> &str {
        match self {
            Self::CoreRejected { message, .. }
            | Self::Coded { message, .. }
            | Self::Status(_, message) => message,
        }
    }

    pub fn code(&self) -> Option<&'static str> {
        match self {
            Self::CoreRejected { code, .. } => Some(control_error_code_str(*code)),
            Self::Coded { code, .. } => Some(*code),
            Self::Status(_, _) => None,
        }
    }

    pub fn status(&self) -> StatusCode {
        match self {
            Self::CoreRejected { code, .. } => control_error_to_status(*code),
            Self::Coded { status, .. } | Self::Status(status, _) => *status,
        }
    }

    pub fn is_indeterminate(&self) -> bool {
        matches!(
            self,
            Self::CoreRejected {
                code: ControlErrorCode::Indeterminate,
                ..
            }
        ) || self.status() == StatusCode::GATEWAY_TIMEOUT
    }

    pub fn into_http_response(self) -> Response<AppBody> {
        match self {
            Self::CoreRejected { code, message } => json_response(
                control_error_to_status(code),
                &json!({
                    "ok": false,
                    "code": control_error_code_str(code),
                    "error": message,
                }),
            ),
            Self::Coded {
                status,
                code,
                message,
            } => json_response(
                status,
                &json!({
                    "ok": false,
                    "code": code,
                    "error": message,
                }),
            ),
            Self::Status(status, msg) => {
                json_response(status, &json!({ "ok": false, "error": msg }))
            }
        }
    }
}

/// First-ingress frozen skill start envelope ready for direct submission to `robot-core`.
pub struct FrozenSkillLaunch {
    pub skill_id: String,
    pub frozen_intent: StartIntent,
    pub spec: PolicyLaunchSpec,
    pub launch_epoch: u64,
}

/// Shared body-motion start context prepared ONCE by [`TaskExecutor::prepare_body_start_context`].
pub(crate) struct PreparedBodyStart {
    pub snap: MotionSnapshot,
    pub platform_info: Option<PlatformInfo>,
    pub release: ActiveRelease,
    pub intent: StartIntent,
    pub launch_epoch: u64,
}

/// Layer-3 simulation test state slot owned directly by `TaskExecutor` (zero bytes on hardware).
#[cfg(feature = "simulation")]
pub(super) struct ActiveSimRun {
    pub run_id: u64,
    pub cancel: Arc<std::sync::atomic::AtomicBool>,
}

#[cfg(feature = "simulation")]
#[derive(Default)]
pub(super) struct SimTestRuntime {
    pub active: Option<ActiveSimRun>,
    pub status: Option<crate::simulation::SimTestStatus>,
}

#[cfg(feature = "simulation")]
pub(super) struct SimTestSlot {
    pub catalog_cache: Mutex<Option<crate::simulation::scenario_spec::SceneTestCatalog>>,
    pub runtime: Arc<Mutex<SimTestRuntime>>,
    pub next_run_id: AtomicU64,
    pub cancel_epoch: AtomicU64,
}

#[cfg(feature = "simulation")]
impl Default for SimTestSlot {
    fn default() -> Self {
        Self {
            catalog_cache: Mutex::new(None),
            runtime: Arc::new(Mutex::new(SimTestRuntime::default())),
            next_run_id: AtomicU64::new(1),
            cancel_epoch: AtomicU64::new(0),
        }
    }
}

#[cfg(feature = "simulation")]
impl SimTestSlot {
    pub(super) fn load_catalog(
        &self,
        proxy: &crate::simulation::world::SimWorldProxy,
    ) -> Option<crate::simulation::scenario_spec::SceneTestCatalog> {
        if let Some(cached) = crate::lock_unpoisoned(&self.catalog_cache).clone() {
            return Some(cached);
        }
        let resp = proxy.get_scene().ok()?;
        if resp.get("ok").and_then(Value::as_bool) != Some(true) {
            return None;
        }
        let parsed =
            crate::simulation::scenario_spec::parse_scene_test_catalog(resp.get("payload")?)?;
        *crate::lock_unpoisoned(&self.catalog_cache) = Some(parsed.clone());
        Some(parsed)
    }

    pub(super) fn has_test_for(
        &self,
        proxy: &crate::simulation::world::SimWorldProxy,
        skill_id: &str,
    ) -> bool {
        self.load_catalog(proxy)
            .is_some_and(|c| c.tests.contains_key(skill_id))
    }

    pub(super) fn has_safety_reflex_for(
        &self,
        proxy: &crate::simulation::world::SimWorldProxy,
        skill_id: &str,
    ) -> bool {
        self.load_catalog(proxy)
            .and_then(|c| c.tests.get(skill_id).map(|s| s.has_safety_reflex))
            .unwrap_or(false)
    }

    pub(super) fn cancel_epoch(&self) -> u64 {
        self.cancel_epoch.load(Ordering::Acquire)
    }

    pub(super) fn current_status(&self) -> Option<crate::simulation::SimTestStatus> {
        crate::lock_unpoisoned(&self.runtime).status.clone()
    }

    /// Synchronously sets the cancellation flag and advances `cancel_epoch` (<1 us, NEVER blocks
    /// safety exits on 2 s world RPCs!), dispatching world notification asynchronously.
    pub(super) fn cancel(&self, scene: &crate::simulation::SceneGateway) -> bool {
        let prev = {
            let mut rt = crate::lock_unpoisoned(&self.runtime);
            self.cancel_epoch.fetch_add(1, Ordering::AcqRel);
            let taken = rt.active.take();
            if taken.is_some() {
                rt.status = None;
                scene.sync_sim_test_active(false);
            }
            taken
        };
        if let Some(run) = prev {
            run.cancel.store(true, Ordering::Release);
            if let Some(p) = scene.world_proxy().cloned() {
                let _ = thread::Builder::new()
                    .name("sim-test-cancel-notify".into())
                    .spawn(move || {
                        let _ = p.set_sim_test_active(false);
                    });
            }
            return true;
        }
        false
    }
}

/// Cohesive Layer-3 orchestrator for `.skill` catalog queries, direct body/gimbal writes,
/// live inputs, safety exits, pose resets, and (in simulation builds) scenario testing.
pub struct TaskExecutor {
    pub core: CorePort,
    pub safety_core: CorePort,
    pub sampler: Arc<TelemetrySampler>,
    pub estop: Arc<DirectEStopClient>,
    pub authority: Arc<AuthorityGate>,
    pub topology: Arc<RobotTopology>,
    pub scene: Arc<SceneGateway>,
    pub catalog: Option<Arc<RuntimeSkillCatalog>>,
    pub req_seq: Arc<AtomicU64>,
    pub read_only: bool,
    #[cfg(feature = "simulation")]
    pub(super) sim_test: SimTestSlot,
}

impl TaskExecutor {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        core: CorePort,
        safety_core: CorePort,
        sampler: Arc<TelemetrySampler>,
        estop: Arc<DirectEStopClient>,
        authority: Arc<AuthorityGate>,
        topology: Arc<RobotTopology>,
        scene: Arc<SceneGateway>,
        catalog: Option<Arc<RuntimeSkillCatalog>>,
        read_only: bool,
    ) -> Self {
        Self {
            core,
            safety_core,
            sampler,
            estop,
            authority,
            topology,
            scene,
            catalog,
            req_seq: Arc::new(AtomicU64::new(0)),
            read_only,
            #[cfg(feature = "simulation")]
            sim_test: SimTestSlot::default(),
        }
    }

    pub fn available_pose_presets(&self) -> Vec<String> {
        self.scene.available_pose_presets()
    }

    /// Cancels any active simulation test runner non-blockingly (<1 us). Zero-cost no-op on hardware.
    pub fn cancel_simulation_test(&self) -> bool {
        #[cfg(feature = "simulation")]
        {
            self.sim_test.cancel(&self.scene)
        }
        #[cfg(not(feature = "simulation"))]
        {
            false
        }
    }

    pub fn has_simulation_test(&self, skill_id: &str) -> bool {
        #[cfg(feature = "simulation")]
        {
            self.scene
                .world_proxy()
                .is_some_and(|p| self.sim_test.has_test_for(p, skill_id))
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = skill_id;
            false
        }
    }

    pub fn has_safety_reflex_test(&self, skill_id: &str) -> bool {
        #[cfg(feature = "simulation")]
        {
            self.scene
                .world_proxy()
                .is_some_and(|p| self.sim_test.has_safety_reflex_for(p, skill_id))
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = skill_id;
            false
        }
    }

    pub fn sim_test_cancel_epoch(&self) -> u64 {
        #[cfg(feature = "simulation")]
        {
            self.sim_test.cancel_epoch()
        }
        #[cfg(not(feature = "simulation"))]
        {
            0
        }
    }

    /// Attaches live simulation test status to SSE snapshot payload. Zero-cost no-op on hardware.
    pub fn attach_sim_test_status(&self, mut payload: Value) -> Value {
        #[cfg(feature = "simulation")]
        {
            if let Some(st) = self.sim_test.current_status()
                && let Some(obj) = payload.as_object_mut()
            {
                obj.insert("sim_test".into(), st.to_json());
            }
        }
        #[cfg(not(feature = "simulation"))]
        {
            let _ = &mut payload;
        }
        payload
    }

    /// Discovers the catalog's declared `SafetyReflex` skill ID without hardcoding.
    pub fn safety_reflex_skill_id(&self) -> Option<String> {
        self.catalog
            .as_deref()?
            .skills()
            .values()
            .find_map(|bundle| {
                let summary = SkillInterfaceSummary::from_bundle(bundle)?;
                (summary.execution_model == ExecutionModel::SafetyReflex)
                    .then(|| bundle.skill_id().to_owned())
            })
    }

    /// Unified torque-off confirmation wait loop shared by [`Self::execute_pose_reset`] and
    /// simulation episode resets.
    #[cfg(feature = "simulation")]
    pub(crate) fn wait_for_deenergize<E>(
        &self,
        require_gimbal_stopped: bool,
        mut check_continue: impl FnMut() -> Result<(), E>,
        on_estop: impl FnOnce() -> E,
        on_timeout: impl FnOnce() -> E,
    ) -> Result<(), E> {
        let control_period = Duration::from_nanos(
            self.sampler
                .effective_control_period_ns(self.topology.control_hz),
        );
        let confirm_window = control_period
            .saturating_mul(DEENERGIZE_CONFIRM_PERIOD_MULT)
            .max(DEENERGIZE_CONFIRM_MIN_WINDOW);
        let poll_slice = control_period.clamp(DEENERGIZE_POLL_MIN_SLICE, DEENERGIZE_POLL_MAX_SLICE);
        let deadline = Instant::now() + confirm_window;
        loop {
            check_continue()?;
            if let Some(latest) = self.sampler.refresh_via(&self.safety_core) {
                if latest.safety.estop_latched {
                    return Err(on_estop());
                }
                if latest.ready_off && (!require_gimbal_stopped || latest.gimbal_stopped()) {
                    return Ok(());
                }
            }
            let now = Instant::now();
            if now >= deadline {
                return Err(on_timeout());
            }
            thread::sleep((deadline - now).min(poll_slice));
        }
    }

    pub fn catalog(&self) -> Option<&RuntimeSkillCatalog> {
        self.catalog.as_deref()
    }

    /// Extracts the shared read-only [`SkillInterfaceSummary`] for `skill_id`.
    pub fn skill_interface_summary(&self, skill_id: &str) -> Option<SkillInterfaceSummary> {
        self.catalog
            .as_deref()
            .and_then(|cat| cat.get(skill_id))
            .and_then(SkillInterfaceSummary::from_bundle)
    }

    pub fn skill_is_finite_program(&self, skill_id: &str) -> bool {
        self.skill_interface_summary(skill_id)
            .is_some_and(|i| i.execution_model == ExecutionModel::FiniteProgram)
    }

    pub fn next_seq(&self) -> u64 {
        self.req_seq.fetch_add(1, Ordering::AcqRel) + 1
    }

    pub(super) fn effective_fence(&self, explicit: Option<u64>) -> u64 {
        explicit
            .filter(|&e| e > 0)
            .unwrap_or_else(|| self.authority.active_core_fence_epoch())
    }

    /// Synchronously latches direct HAL E-Stop with zero waits or heap allocations prior to latch,
    /// spawns the isolated Core backup + simulation cancellation, and revokes all active authority
    /// epochs cleanly ONCE across HTTP, Agent UDS, and Voice.
    pub fn begin_emergency_stop(
        &self,
        reason_code: u16,
        origin: EmergencyStopOrigin,
    ) -> EmergencyStopTrip {
        let pending = self.estop.begin_trip_async(reason_code);
        let trip_id = pending.trip_id();
        self.spawn_core_estop_backup(trip_id, reason_code);
        let control_epoch = self.authority.on_estop();
        EmergencyStopTrip {
            pending,
            trip_id,
            control_epoch,
            origin,
        }
    }

    /// Unified Layer-3 ordinary write Core call helper:
    /// - Verifies `MotionGate`, atomically verifies `permit` + resolves the exact live Core fence
    ///   epoch via `AuthorityGate::verify_and_resolve_fence`, checks optional `body_launch_epoch`,
    ///   checks `boot_id` stability, and checks `extra_check` IMMEDIATELY before writing bytes on
    ///   both the initial attempt and any reconnect retry.
    /// - Automatically freezes `permit.domain` via `authority.mark_domain_unknown(permit.domain)`
    ///   on ANY `CoreCallError::Indeterminate` or `ControlResponse::Rejected { Indeterminate }`!
    pub(crate) fn call_guarded_ordinary(
        &self,
        permit: &MotionWritePermit,
        expected_launch_epoch: Option<u64>,
        expected_boot_id: u128,
        use_gate_code: bool,
        extra_check: impl Fn() -> Result<(), &'static str>,
        build_req: impl Fn(u64) -> ControlRequest,
    ) -> std::result::Result<ControlResponse, CoreCallError> {
        let res = self.core.call_guarded_built(|| {
            let g = self.estop.motion_gate();
            if !g.is_ready() {
                return Err(if use_gate_code {
                    g.as_code()
                } else {
                    g.as_reason()
                });
            }
            let fence = self.authority.verify_and_resolve_fence(permit)?;
            if let Some(exp_launch) = expected_launch_epoch
                && self.authority.capture_body_launch_epoch() != exp_launch
            {
                return Err("superseded_during_launch");
            }
            if expected_boot_id != 0
                && let Some(cached) = self.sampler.cached()
                && cached.boot_id != expected_boot_id
            {
                return Err("core_boot_or_topology_changed");
            }
            extra_check()?;
            Ok(build_req(fence))
        });

        match &res {
            Err(e) if e.is_indeterminate() => {
                self.authority.mark_domain_unknown(permit.domain);
            }
            Ok(ControlResponse::Rejected {
                code: ControlErrorCode::Indeterminate,
                ..
            }) => {
                self.authority.mark_domain_unknown(permit.domain);
            }
            _ => {}
        }
        res
    }

    /// Unified ordinary motion write preflight check enforcing `read_only`, `estop.motion_gate()`,
    /// and optional `AuthorityGate::verify_permit(permit)` across every motion entrypoint.
    pub(crate) fn preflight_motion(
        &self,
        permit: Option<&MotionWritePermit>,
    ) -> std::result::Result<(), TaskError> {
        if self.read_only {
            return Err(TaskError::coded(
                StatusCode::FORBIDDEN,
                "read_only_mode",
                READ_ONLY_ERROR,
            ));
        }
        let gate = self.estop.motion_gate();
        if !gate.is_ready() {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                gate.as_code(),
                gate.as_reason(),
            ));
        }
        if let Some(p) = permit
            && let Err(reason) = self.authority.verify_permit(p)
        {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                reason,
                humanize_reason_code(reason),
            ));
        }
        Ok(())
    }

    /// Single shared body-motion start preparation pipeline used by `StartPolicy`, `StartManual`,
    /// `StartPlayback`, `PreparePose`, and simulation episodes.
    pub(crate) fn prepare_body_start_context(
        &self,
    ) -> std::result::Result<PreparedBodyStart, TaskError> {
        self.preflight_motion(None)?;
        let Some(snap) = self.sampler.refresh() else {
            return Err(TaskError::coded(
                StatusCode::SERVICE_UNAVAILABLE,
                "core_unavailable",
                "robot-core unavailable",
            ));
        };
        let platform_info = self.sampler.platform_info_for(snap.boot_id);
        if let Err(msg) = self
            .topology
            .verify_core_binding(&snap, platform_info.as_ref())
        {
            return Err(TaskError::coded(
                StatusCode::CONFLICT,
                "topology_binding_mismatch",
                msg,
            ));
        }
        let release = match self.sampler.resolve_release_for(snap.boot_id) {
            Ok(resolved) => resolved.release,
            Err(ReleaseResolveError::CoreDiskMismatch { .. }) => {
                return Err(TaskError::coded(
                    StatusCode::CONFLICT,
                    "active_release_mismatch",
                    "persisted active release disagrees with live robot-core release",
                ));
            }
            Err(ReleaseResolveError::DiskUnreadable(e)) => {
                return Err(TaskError::coded(
                    StatusCode::SERVICE_UNAVAILABLE,
                    "active_release_unreadable",
                    format!("persisted active release unreadable: {e}"),
                ));
            }
            Err(ReleaseResolveError::Unavailable) => {
                return Err(TaskError::coded(
                    StatusCode::SERVICE_UNAVAILABLE,
                    "missing_release_provenance",
                    "active release metadata unavailable from robot-core",
                ));
            }
        };
        let launch_epoch = self.authority.capture_body_launch_epoch();
        let intent = freeze_body_start_intent(&snap, &release).map_err(|e| {
            TaskError::coded(
                StatusCode::BAD_REQUEST,
                "invalid_start_intent",
                e.to_string(),
            )
        })?;
        Ok(PreparedBodyStart {
            snap,
            platform_info,
            release,
            intent,
            launch_epoch,
        })
    }

    /// Non-blocking defense-in-depth `ControlRequest::EmergencyStop` over isolated `safety_core`.
    /// Cancels simulation test flag synchronously (non-blocking) and dispatches Core E-Stop FIRST.
    pub fn spawn_core_estop_backup(&self, trip_id: u64, reason_code: u16) {
        let _ = self.cancel_simulation_test();
        if self.safety_core.is_configured() {
            let safety_core = self.safety_core.clone();
            tokio::task::spawn_blocking(move || {
                let _ = safety_core.call(&ControlRequest::EmergencyStop {
                    trip_id,
                    reason_code,
                });
            });
        }
    }

    pub fn discover_voice_catalog(&self) -> VoiceCatalogSnapshot {
        self.catalog
            .as_deref()
            .map(discover_voice_catalog_from)
            .unwrap_or_default()
    }
}

pub(super) fn channel_values_to_skill_input(cv: ChannelValues) -> SkillInput {
    SkillInput {
        channels: cv
            .values
            .into_iter()
            .map(|v| SkillChannelValue {
                channel_id: v.channel_id,
                value_ticks: v.value_ticks,
            })
            .collect(),
    }
}
