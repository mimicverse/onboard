// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Core `hal_rt` v1 state structs and fail-closed cold-boot snapshots for `sim-hald`.

use onboard_hardware_sdk::{
    hal_rt::{
        AUTHORITY_LEASE_MULTIPLIER, ActuationFrame, BodyObservation, ChannelLeaseState,
        ClearAckState, DEFAULT_MAX_AUTHORITY_LEASE_NS, DeviceEpoch, DeviceGuardSnapshot,
        DeviceState, GimbalCmdOutcome, GimbalFeedback, GimbalRunState, HAL_CAP_BODY_JOINTS,
        HAL_CAP_EMERGENCY_DIRECT, HAL_CAP_GIMBAL, HAL_CAP_IMU, HAL_CAP_SIMULATION, JointFeedback,
        MAX_BODY_JOINTS, MAX_GIMBAL_AXES, OutputEvidence, VALID_BODY_JOINT_MASK,
        VALID_GIMBAL_AXIS_MASK,
    },
    release::ActiveRelease,
};
use onboard_sim_engine::BodyStillnessTracker;

pub const SIM_BASE_CAPABILITIES: u64 =
    HAL_CAP_BODY_JOINTS | HAL_CAP_IMU | HAL_CAP_EMERGENCY_DIRECT | HAL_CAP_SIMULATION;

pub const SIM_HAL_CAPABILITIES: u64 = SIM_BASE_CAPABILITIES | HAL_CAP_GIMBAL;

pub const SIM_EMERGENCY_CAPABILITIES: u64 = HAL_CAP_EMERGENCY_DIRECT | HAL_CAP_SIMULATION;

#[derive(Clone, Debug)]
pub struct SimHalConfig {
    pub active_release: ActiveRelease,
    /// Control loop tick period in nanoseconds (drives `4 * period_ns` authority watchdog leases).
    pub period_ns: u64,
    /// Authoritative body joint count (`1..=MAX_BODY_JOINTS`), hydrated from worker ready payload.
    pub body_joint_count: usize,
    /// Authoritative gimbal axis count (`0..=MAX_GIMBAL_AXES`), hydrated from worker ready payload.
    pub gimbal_axis_count: usize,
    /// Authoritative gimbal axis bitmask (yaw=bit0, pitch=bit1, roll=bit2); `0` means no gimbal axes present.
    pub gimbal_present_mask: u8,
    /// Per-joint `[min_rad, max_rad]` bounds hydrated from the compiled MuJoCo model.
    pub body_limits_rad: Option<[(f32, f32); MAX_BODY_JOINTS]>,
    /// 3-axis `[min_rad, max_rad]` head gimbal bounds hydrated from MuJoCo.
    pub gimbal_limits_rad: Option<[(f32, f32); MAX_GIMBAL_AXES]>,
    /// Authoritative 3-axis head gimbal home position `[yaw, pitch, roll]` in radians.
    pub gimbal_home_rad: [f32; MAX_GIMBAL_AXES],
    /// Optional peer OS UID allowlist for `PeerRole::ControlCore` (`SO_PEERCRED`).
    pub allowed_core_uid: Option<u32>,
    /// Optional peer OS UID allowlist for `PeerRole::EmergencyOnly` (`SO_PEERCRED`).
    pub allowed_emergency_uid: Option<u32>,
    /// When `true`, `boot_inhibited` stays latched across `ControlCore` `Hello` until cleared
    /// by an explicit authorized `ClearEStop` (strict real-hardware cold-boot parity).
    pub require_clear_boot_inhibit: bool,
}

impl SimHalConfig {
    /// Production constructor bound strictly to a verified persisted `ActiveRelease`.
    pub fn from_verified_release(active_release: ActiveRelease) -> Self {
        Self {
            active_release,
            period_ns: 20_000_000,
            body_joint_count: MAX_BODY_JOINTS,
            gimbal_axis_count: 0,
            gimbal_present_mask: 0,
            body_limits_rad: None,
            gimbal_limits_rad: None,
            gimbal_home_rad: [0.0; MAX_GIMBAL_AXES],
            allowed_core_uid: None,
            allowed_emergency_uid: None,
            require_clear_boot_inhibit: false,
        }
    }

    /// Valid body joint bitmask for `self.body_joint_count` bounded by protocol capacity.
    pub const fn body_expected_mask(&self) -> u32 {
        let n = if self.body_joint_count > MAX_BODY_JOINTS {
            MAX_BODY_JOINTS
        } else {
            self.body_joint_count
        };
        if n == 0 {
            0
        } else {
            ((1u32 << n) - 1) & VALID_BODY_JOINT_MASK
        }
    }

    /// Valid gimbal axis bitmask hydrated strictly from `gimbal_present_mask`
    /// (yaw=bit0, pitch=bit1, roll=bit2; supports sparse axes such as pitch-only `0b010`).
    pub const fn gimbal_expected_mask(&self) -> u8 {
        self.gimbal_present_mask & VALID_GIMBAL_AXIS_MASK
    }

    /// Combined body + gimbal expected axis mask used to compute `guard.unconfirmed_mask`.
    pub const fn expected_axes_mask(&self) -> u32 {
        self.body_expected_mask() | ((self.gimbal_expected_mask() as u32) << MAX_BODY_JOINTS)
    }

    /// Advertised `ControlCore` capabilities derived from actual loaded Plant axes.
    pub const fn capabilities(&self) -> u64 {
        if self.gimbal_expected_mask() != 0 {
            SIM_HAL_CAPABILITIES
        } else {
            SIM_BASE_CAPABILITIES
        }
    }

    /// Advertised `EmergencyOnly` capabilities including controlled-axis bits.
    pub const fn emergency_capabilities(&self) -> u64 {
        let mut caps = SIM_EMERGENCY_CAPABILITIES;
        if self.body_joint_count > 0 {
            caps |= HAL_CAP_BODY_JOINTS;
        }
        if self.gimbal_expected_mask() != 0 {
            caps |= HAL_CAP_GIMBAL;
        }
        caps
    }
}

/// Active adopted body actuation held across subsequent physics ticks without forging new adoption
/// [`OutputEvidence`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeldActuation {
    pub generation: u64,
    pub active_mask: u32,
    pub target_rad: [f32; MAX_BODY_JOINTS],
    pub kp_scale: [f32; MAX_BODY_JOINTS],
    pub kd_scale: [f32; MAX_BODY_JOINTS],
}

/// Single-source body actuation state machine replacing duplicated target/gain buffers and
/// separate `body_energized` / `pending_actuation` / `held_actuation` fields.
#[derive(Clone, Debug, PartialEq)]
pub enum ActuationState {
    Disarmed {
        pending: Option<Box<ActuationFrame>>,
    },
    Armed {
        held: Box<HeldActuation>,
        pending: Option<Box<ActuationFrame>>,
    },
}

impl Default for ActuationState {
    fn default() -> Self {
        Self::Disarmed { pending: None }
    }
}

impl ActuationState {
    pub const fn is_armed(&self) -> bool {
        matches!(self, Self::Armed { .. })
    }

    pub fn held(&self) -> Option<&HeldActuation> {
        match self {
            Self::Armed { held, .. } => Some(held.as_ref()),
            Self::Disarmed { .. } => None,
        }
    }

    pub fn pending(&self) -> Option<&ActuationFrame> {
        match self {
            Self::Disarmed { pending } | Self::Armed { pending, .. } => pending.as_deref(),
        }
    }

    pub fn stage_pending(&mut self, frame: ActuationFrame) {
        match self {
            Self::Disarmed { pending } | Self::Armed { pending, .. } => {
                *pending = Some(Box::new(frame));
            }
        }
    }

    pub fn take_pending(&mut self) -> Option<ActuationFrame> {
        match self {
            Self::Disarmed { pending } | Self::Armed { pending, .. } => pending.take().map(|b| *b),
        }
    }

    pub fn arm(&mut self, held: HeldActuation) {
        if held.active_mask != 0 {
            *self = Self::Armed {
                held: Box::new(held),
                pending: None,
            };
        } else {
            self.disarm();
        }
    }

    pub fn disarm(&mut self) {
        *self = Self::Disarmed { pending: None };
    }
}

/// Core real-time safety guard & simulated plant state owned by `sim-hald`.
pub struct SimHalCore {
    pub hal_boot_id: u128,
    pub config: SimHalConfig,
    pub connection_epoch: u64,
    pub emergency_connection_epoch: u64,
    pub emergency_peers_connected: usize,
    pub core_connected: bool,
    pub slot: u64,
    pub worker_alive: bool,
    pub guard: DeviceGuardSnapshot,
    pub clear_ack: ClearAckState,
    pub max_lease_ns: u64,
    pub body_lease: ChannelLeaseState,
    pub gimbal_lease: ChannelLeaseState,
    /// Independent body & gimbal physical stop confirmation counters.
    pub body_stop_seq: u64,
    pub confirmed_body_stop_seq: u64,
    pub gimbal_stop_seq: u64,
    pub confirmed_gimbal_stop_seq: u64,
    /// Global fault / E-Stop unconfirmed axis mask propagated into `guard.unconfirmed_mask`.
    pub stop_unconfirmed_mask: u32,
    pub actuation: ActuationState,
    pub body: JointFeedback,
    pub imu: BodyObservation,
    pub(crate) imu_stillness: BodyStillnessTracker,
    pub(crate) last_world_epoch: u64,
    pub gimbal: GimbalFeedback,
    pub output: OutputEvidence,
}

fn compute_max_lease_ns(period_ns: u64) -> u64 {
    let raw = period_ns.saturating_mul(AUTHORITY_LEASE_MULTIPLIER);
    if raw == 0 {
        DEFAULT_MAX_AUTHORITY_LEASE_NS
    } else {
        raw
    }
}

impl SimHalCore {
    /// Initializes `SimHalCore` strictly fail-closed until MuJoCo emits real observations.
    pub fn new(hal_boot_id: u128, config: SimHalConfig) -> Self {
        let max_lease_ns = compute_max_lease_ns(config.period_ns);
        let guard = DeviceGuardSnapshot {
            estop_epoch: 1,
            output_inhibited: false,
            boot_inhibited: true,
            ..DeviceGuardSnapshot::fail_closed()
        };

        Self {
            hal_boot_id,
            config,
            connection_epoch: 0,
            emergency_connection_epoch: 0,
            emergency_peers_connected: 0,
            core_connected: false,
            slot: 0,
            worker_alive: false,
            guard,
            clear_ack: ClearAckState::default(),
            max_lease_ns,
            body_lease: ChannelLeaseState::new(),
            gimbal_lease: ChannelLeaseState::new(),
            body_stop_seq: 0,
            confirmed_body_stop_seq: 0,
            gimbal_stop_seq: 0,
            confirmed_gimbal_stop_seq: 0,
            stop_unconfirmed_mask: 0,
            actuation: ActuationState::default(),
            body: JointFeedback::ZERO,
            imu: BodyObservation {
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                ..BodyObservation::default()
            },
            imu_stillness: BodyStillnessTracker::default(),
            last_world_epoch: 0,
            gimbal: GimbalFeedback {
                run_state: GimbalRunState::Stopped,
                stop_confirmed: false,
                cmd_outcome: GimbalCmdOutcome::None,
                ..GimbalFeedback::default()
            },
            output: OutputEvidence::default(),
        }
    }

    pub fn set_period_ns(&mut self, period_ns: u64) {
        self.config.period_ns = period_ns;
        self.max_lease_ns = compute_max_lease_ns(period_ns);
    }

    pub const fn body_generation(&self) -> u64 {
        self.body_lease.generation()
    }

    pub const fn gimbal_generation(&self) -> u64 {
        self.gimbal_lease.generation()
    }

    pub const fn has_pending_body_stop(&self) -> bool {
        self.worker_alive && self.confirmed_body_stop_seq < self.body_stop_seq
    }

    pub const fn has_pending_gimbal_stop(&self) -> bool {
        self.worker_alive && self.confirmed_gimbal_stop_seq < self.gimbal_stop_seq
    }

    pub const fn has_pending_stop_confirmation(&self) -> bool {
        self.has_pending_body_stop() || self.has_pending_gimbal_stop()
    }

    pub const fn is_global_inhibited(&self) -> bool {
        self.guard.is_inhibited() || self.guard.fault_mask != 0
    }

    /// Returns the earliest active authority lease deadline across body and gimbal (`0` if idle).
    pub const fn earliest_active_lease_deadline(&self) -> u64 {
        match ChannelLeaseState::earliest_deadline(self.body_lease, self.gimbal_lease) {
            Some(ns) => ns,
            None => 0,
        }
    }

    /// Reports strictly the body authority lease deadline on `guard.valid_until_ns` (never
    /// conflated with the independent gimbal lease, matching real-hardware HAL daemons).
    pub fn sync_guard_lease_deadline(&mut self) {
        self.guard.valid_until_ns = self.body_lease.valid_until_ns();
    }

    pub const fn is_body_armed(&self) -> bool {
        self.actuation.is_armed()
    }

    pub fn is_energized(&self) -> bool {
        self.actuation.is_armed()
            || self.body.torque_on_mask != 0
            || self.actuation.pending().is_some()
            || self.body_lease.is_energized()
            || self.gimbal_lease.is_energized()
            || !self.gimbal.is_stopped()
    }

    pub fn is_ready_off(&self) -> bool {
        let gimbal_ready = self.config.gimbal_expected_mask() == 0
            || (self.gimbal.is_stopped() && self.gimbal.stop_confirmed);
        !self.actuation.is_armed()
            && self.body.torque_on_mask == 0
            && self.actuation.pending().is_none()
            && !self.body_lease.is_energized()
            && !self.gimbal_lease.is_energized()
            && gimbal_ready
            && !self.has_pending_stop_confirmation()
            && self.guard.unconfirmed_mask == 0
            && self.guard.fault_mask == 0
    }

    pub fn snapshot_state(&self) -> DeviceState {
        self.snapshot_state_for_epoch(self.connection_epoch)
    }

    pub fn snapshot_state_for_epoch(&self, epoch: u64) -> DeviceState {
        DeviceState {
            epoch: DeviceEpoch {
                hal_boot_id: self.hal_boot_id,
                connection_epoch: epoch,
            },
            slot: self.slot,
            body: self.body,
            imu: self.imu,
            gimbal: self.gimbal,
            safety: self.guard,
            output: self.output,
        }
    }

    /// Inhibits outputs, fences body & gimbal leases, clears staged actuation, and requests a
    /// synchronized dual-domain global stop.
    pub fn inhibit_and_stop_all(&mut self, now_ns: u64) -> u64 {
        self.guard.output_inhibited = true;
        self.body_lease.revoke();
        self.gimbal_lease.revoke();
        self.actuation.disarm();
        self.sync_guard_lease_deadline();
        self.request_stop(true, true, true, self.slot, self.body_generation(), now_ns)
    }

    /// Records a stop request for body and/or gimbal with split domain stop counters.
    pub(crate) fn request_stop(
        &mut self,
        stop_body: bool,
        stop_gimbal: bool,
        global_stop: bool,
        slot: u64,
        body_generation: u64,
        now_ns: u64,
    ) -> u64 {
        let returned_seq = if global_stop {
            let next = self
                .body_stop_seq
                .max(self.gimbal_stop_seq)
                .saturating_add(1);
            if stop_body {
                self.body_stop_seq = next;
            }
            if stop_gimbal {
                self.gimbal_stop_seq = next;
            }
            next
        } else {
            let mut seq = 0u64;
            if stop_body {
                self.body_stop_seq = self.body_stop_seq.saturating_add(1);
                seq = seq.max(self.body_stop_seq);
            }
            if stop_gimbal {
                self.gimbal_stop_seq = self.gimbal_stop_seq.saturating_add(1);
                seq = seq.max(self.gimbal_stop_seq);
            }
            seq
        };
        let body_mask = if stop_body {
            self.config.body_expected_mask()
        } else {
            0
        };
        let gimbal_mask = if stop_gimbal {
            u32::from(self.config.gimbal_expected_mask()) << MAX_BODY_JOINTS
        } else {
            0
        };
        if stop_gimbal {
            self.gimbal.run_state = GimbalRunState::Stopped;
            if self.gimbal.valid_mask != 0 {
                self.gimbal.sample_ns = now_ns.max(1);
            }
        }
        if self.worker_alive {
            if global_stop {
                let unconf = body_mask | gimbal_mask;
                self.stop_unconfirmed_mask |= unconf;
                self.guard.unconfirmed_mask |= unconf;
            }
            if stop_body {
                self.output = OutputEvidence {
                    slot,
                    output_generation: body_generation,
                    sent_mask: 0,
                    verified_mask: 0,
                    unknown_mask: self.body.torque_on_mask,
                    dispatched_at_ns: now_ns,
                };
            }
            if stop_gimbal {
                self.gimbal.stop_confirmed = false;
            }
        } else {
            if stop_body {
                self.confirmed_body_stop_seq = self.body_stop_seq;
                self.stop_unconfirmed_mask &= !body_mask;
                self.body.torque_on_mask = 0;
                self.body.velocity_rad_per_s = [0.0; MAX_BODY_JOINTS];
                self.output = OutputEvidence {
                    slot,
                    output_generation: body_generation,
                    sent_mask: 0,
                    verified_mask: 0,
                    unknown_mask: 0,
                    dispatched_at_ns: now_ns,
                };
            }
            if stop_gimbal {
                self.confirmed_gimbal_stop_seq = self.gimbal_stop_seq;
                self.stop_unconfirmed_mask &= !gimbal_mask;
                self.gimbal.stop_confirmed = true;
            }
        }
        returned_seq
    }
}
