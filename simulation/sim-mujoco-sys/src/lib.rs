// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Pure-Rust runtime-`dlopen` bindings for MuJoCo 4.0.1 (`onboard-sim-mujoco`).
//!
//! Strictly isolates all `unsafe` FFI inside this single crate (`#![deny(clippy::undocumented_unsafe_blocks)]`),
//! enforces exact `"4.0.1"` ABI equality at load time, and exposes safe RAII wrappers for:
//! - Core simulation (`MjModel`, `MjData`, `MjVfs`)
//! - Programmatic model compilation (`MjSpec` + typed element handles)
//! - Surfaceless Mesa EGL offscreen camera rendering (`EglOffscreenRenderer`)
//! - Req `0x04` `MJW4SNAP` binary pose streaming (`PoseSocketServer`, `PoseSocketClient`)

#![deny(clippy::undocumented_unsafe_blocks)]

pub mod constants;
pub mod data;
pub mod egl;
mod ffi;
pub mod model;
pub mod os_poll;
#[forbid(unsafe_code)]
pub mod pose_protocol;
pub mod runtime;
pub mod spec;
mod spec_handles;

pub use constants::{
    ColorSpace, ConstraintType, EqType, GeomType, Integrator, JointType, LightType, Limited,
    MJ_NEQDATA, MJ_NIMP, MJ_NPOLY, MJ_NREF, MJ_NTEXROLE, ObjType, Orientation,
    REQUIRED_MUJOCO_VERSION, TextureRole, TextureType, TrnType, WarningType, disable_bit,
};
pub use data::MjData;
pub use egl::EglOffscreenRenderer;
pub use ffi::{
    MjCompilerPod, MjContactPod, MjModelDims, MjOptionPod, MjSpecActuatorAttrs, MjSpecBodyAttrs,
    MjSpecCameraAttrs, MjSpecEqualityAttrs, MjSpecFrameAttrs, MjSpecGeomAttrs, MjSpecJointAttrs,
    MjVisStatPod,
};
pub use model::{MjModel, MjVfs, quat_to_mat};
pub use os_poll::{
    PollListenerEvent, WakeHandle, WakePipe, current_uid, path_dev_ino, poll_fd_deadline,
    poll_listener_or_wake, remove_socket_if_same_inode,
};
pub use pose_protocol::{
    MAX_REQ04_BYTES, MAX_TOTAL_BODIES, MAX_TOTAL_NQ, MAX_WORLD_NMOCAP, PoseSnapshot,
    PoseSocketClient, PoseSocketServer, REQ04_HEADER_BYTES, REQ04_MAGIC, REQ04_REQUEST,
    decode_req04_snapshot, encode_req04_snapshot,
};
pub use runtime::{
    MUJOCO_LIB_ENV, MUJOCO_SONAME, MujocoRuntime, probe_mujoco_lib_path, resolve_mujoco_lib_path,
};
pub use spec::{
    MjSpec, SpecActuator, SpecBody, SpecCamera, SpecElement, SpecEquality, SpecExclude, SpecFrame,
    SpecGeom, SpecJoint,
};
