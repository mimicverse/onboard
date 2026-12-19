// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Safe RAII wrapper over live MuJoCo 4.0.1 `mjData` buffers and dynamics calls.

use std::{mem::MaybeUninit, ptr::NonNull};

use anyhow::{Context, Result, ensure};
use libc::c_int;

use crate::{
    constants::WarningType,
    ffi::{self, MjContactPod, MjDataPtrs, MjDataRaw, MjModelDims},
    model::{MjModel, raw_slice, raw_slice_mut},
    runtime::MujocoRuntime,
};

macro_rules! data_slice {
    ($name:ident, $field:ident, $ty:ty, $len:expr) => {
        pub fn $name(&self) -> &[$ty] {
            let ptr = self.ptrs.$field;
            let len: usize = ($len)(self);
            // SAFETY: `self.ptrs` is refreshed after every `mj_resetData`/`mj_step*`/`mj_forward`
            // and holds valid `mjData` buffer pointers of exact size `len` documented in `mjdata.h`.
            unsafe { raw_slice(ptr, len) }
        }
    };
}

macro_rules! data_slice_mut {
    ($name:ident, $field:ident, $ty:ty, $len:expr) => {
        pub fn $name(&mut self) -> &mut [$ty] {
            let ptr = self.ptrs.$field;
            let len: usize = ($len)(self);
            // SAFETY: `self.ptrs` is refreshed after every `mj_resetData`/`mj_step*`/`mj_forward`
            // and holds valid `mjData` buffer pointers exclusively borrowed for `&mut self`.
            unsafe { raw_slice_mut(ptr, len) }
        }
    };
}

/// Safe RAII wrapper over a live MuJoCo 4.0.1 `mjData`.
pub struct MjData {
    _runtime: MujocoRuntime,
    model_id: u64,
    raw: NonNull<MjDataRaw>,
    dims: MjModelDims,
    ptrs: MjDataPtrs,
}

// SAFETY: `MjData` exclusively owns its MuJoCo `mjData` buffer and cached pointers into it.
unsafe impl Send for MjData {}

impl MjModel {
    /// Allocate a fresh `MjData` state buffer for this compiled model.
    pub fn make_data(&self) -> Result<MjData> {
        MjData::new(self)
    }
}

impl MjData {
    /// Allocate a fresh `MjData` corresponding to `model`.
    pub fn new(model: &MjModel) -> Result<Self> {
        // SAFETY: `model.as_ptr()` is a valid compiled `mjModel*`.
        let raw = unsafe { ffi::mj_shim_make_data(model.as_ptr()) };
        let nn = NonNull::new(raw).context("mj_makeData failed")?;
        let ptrs = Self::fetch_ptrs(nn);
        Ok(Self {
            _runtime: model.runtime().clone(),
            model_id: model.model_id(),
            raw: nn,
            dims: model.dims(),
            ptrs,
        })
    }

    pub fn model_id(&self) -> u64 {
        self.model_id
    }

    #[inline]
    fn assert_model_matches(&self, model: &MjModel) {
        assert_eq!(
            self.model_id,
            model.model_id(),
            "MjData (model_id={}) used with mismatched MjModel (model_id={})",
            self.model_id,
            model.model_id()
        );
    }

    #[inline]
    fn ensure_model_matches(&self, model: &MjModel) -> Result<()> {
        ensure!(
            self.model_id == model.model_id(),
            "MjData (model_id={}) used with mismatched MjModel (model_id={})",
            self.model_id,
            model.model_id()
        );
        Ok(())
    }

    pub(crate) fn as_mut_ptr(&mut self) -> *mut MjDataRaw {
        self.raw.as_ptr()
    }

    #[inline]
    fn fetch_ptrs(raw: NonNull<MjDataRaw>) -> MjDataPtrs {
        let mut out = MaybeUninit::<MjDataPtrs>::uninit();
        // SAFETY: `raw` is a valid live `mjData*` and `out` is writable.
        unsafe {
            ffi::mj_shim_data_ptrs(raw.as_ptr(), out.as_mut_ptr());
            out.assume_init()
        }
    }

    #[inline]
    pub(crate) fn refresh_ptrs(&mut self) {
        self.ptrs = Self::fetch_ptrs(self.raw);
    }

    pub fn reset(&mut self, model: &MjModel) {
        self.assert_model_matches(model);
        // SAFETY: Both `model` and `self` are valid matching MuJoCo pointers.
        unsafe { ffi::mj_shim_reset_data(model.as_ptr(), self.raw.as_ptr()) };
        self.refresh_ptrs();
    }

    pub fn step(&mut self, model: &MjModel) {
        self.assert_model_matches(model);
        // SAFETY: Both `model` and `self` are valid matching MuJoCo pointers.
        unsafe { ffi::mj_shim_step(model.as_ptr(), self.raw.as_ptr()) };
        self.refresh_ptrs();
    }

    pub fn step1(&mut self, model: &MjModel) {
        self.assert_model_matches(model);
        // SAFETY: Both `model` and `self` are valid matching MuJoCo pointers.
        unsafe { ffi::mj_shim_step1(model.as_ptr(), self.raw.as_ptr()) };
        self.refresh_ptrs();
    }

    pub fn step2(&mut self, model: &MjModel) {
        self.assert_model_matches(model);
        // SAFETY: Both `model` and `self` are valid matching MuJoCo pointers.
        unsafe { ffi::mj_shim_step2(model.as_ptr(), self.raw.as_ptr()) };
        self.refresh_ptrs();
    }

    pub fn forward(&mut self, model: &MjModel) {
        self.assert_model_matches(model);
        // SAFETY: Both `model` and `self` are valid matching MuJoCo pointers.
        unsafe { ffi::mj_shim_forward(model.as_ptr(), self.raw.as_ptr()) };
        self.refresh_ptrs();
    }

    pub fn contact_force(&self, model: &MjModel, contact_id: usize) -> Result<[f64; 6]> {
        self.ensure_model_matches(model)?;
        ensure!(
            contact_id < self.ncon(),
            "contact_id {contact_id} >= ncon {}",
            self.ncon()
        );
        let mut out = [0.0f64; 6];
        // SAFETY: `model`, `self`, and `out` are valid and matched; `contact_id < ncon`.
        unsafe {
            ffi::mj_shim_contact_force(
                model.as_ptr(),
                self.raw.as_ptr(),
                contact_id as c_int,
                out.as_mut_ptr(),
            )
        };
        Ok(out)
    }

    pub fn apply_ft(
        &mut self,
        model: &MjModel,
        force: [f64; 3],
        torque: [f64; 3],
        point: [f64; 3],
        body_id: usize,
        qfrc_target: &mut [f64],
    ) -> Result<()> {
        self.ensure_model_matches(model)?;
        ensure!(
            body_id < model.nbody(),
            "body_id {body_id} >= nbody {}",
            model.nbody()
        );
        ensure!(
            qfrc_target.len() == model.nv(),
            "qfrc_target len {} != nv {}",
            qfrc_target.len(),
            model.nv()
        );
        // SAFETY: All slices have exact required lengths and pointers are valid.
        unsafe {
            ffi::mj_shim_apply_ft(
                model.as_ptr(),
                self.raw.as_ptr(),
                force.as_ptr(),
                torque.as_ptr(),
                point.as_ptr(),
                body_id as c_int,
                qfrc_target.as_mut_ptr(),
            )
        };
        Ok(())
    }

    #[inline]
    pub fn time(&self) -> f64 {
        self.ptrs.time
    }

    #[inline]
    pub fn ncon(&self) -> usize {
        self.ptrs.ncon.max(0) as usize
    }

    #[inline]
    pub fn nefc(&self) -> usize {
        self.ptrs.nefc.max(0) as usize
    }

    pub fn contact(&self, idx: usize) -> Option<MjContactPod> {
        let mut out = MaybeUninit::<MjContactPod>::uninit();
        let raw_idx = c_int::try_from(idx).ok()?;
        // SAFETY: `self.raw` is valid and `out` is writable.
        let rc = unsafe { ffi::mj_shim_data_contact(self.raw.as_ptr(), raw_idx, out.as_mut_ptr()) };
        if rc == 0 {
            // SAFETY: `mj_shim_data_contact` returned 0 and fully initialized `out`.
            Some(unsafe { out.assume_init() })
        } else {
            None
        }
    }

    pub fn warning_number(&self, warn: WarningType) -> i32 {
        // SAFETY: `self.raw` is valid and `warn` is in bounds of `mjtWarning`.
        unsafe { ffi::mj_shim_data_warning_number(self.raw.as_ptr(), warn as c_int) }
    }

    data_slice!(qpos, qpos, f64, |d: &Self| d.dims.nq as usize);
    data_slice_mut!(qpos_mut, qpos, f64, |d: &Self| d.dims.nq as usize);
    data_slice!(qvel, qvel, f64, |d: &Self| d.dims.nv as usize);
    data_slice_mut!(qvel_mut, qvel, f64, |d: &Self| d.dims.nv as usize);
    data_slice!(qacc_warmstart, qacc_warmstart, f64, |d: &Self| d.dims.nv
        as usize);
    data_slice_mut!(
        qacc_warmstart_mut,
        qacc_warmstart,
        f64,
        |d: &Self| d.dims.nv as usize
    );
    data_slice!(ctrl, ctrl, f64, |d: &Self| d.dims.nu as usize);
    data_slice_mut!(ctrl_mut, ctrl, f64, |d: &Self| d.dims.nu as usize);
    data_slice!(qfrc_applied, qfrc_applied, f64, |d: &Self| d.dims.nv
        as usize);
    data_slice_mut!(qfrc_applied_mut, qfrc_applied, f64, |d: &Self| d.dims.nv
        as usize);
    data_slice!(xfrc_applied, xfrc_applied, f64, |d: &Self| d.dims.nbody
        as usize
        * 6);
    data_slice_mut!(xfrc_applied_mut, xfrc_applied, f64, |d: &Self| d.dims.nbody
        as usize
        * 6);
    data_slice!(eq_active, eq_active, u8, |d: &Self| d.dims.neq as usize);
    data_slice_mut!(eq_active_mut, eq_active, u8, |d: &Self| d.dims.neq as usize);
    data_slice!(mocap_pos, mocap_pos, f64, |d: &Self| d.dims.nmocap as usize
        * 3);
    data_slice_mut!(mocap_pos_mut, mocap_pos, f64, |d: &Self| d.dims.nmocap
        as usize
        * 3);
    data_slice!(mocap_quat, mocap_quat, f64, |d: &Self| d.dims.nmocap
        as usize
        * 4);
    data_slice_mut!(mocap_quat_mut, mocap_quat, f64, |d: &Self| d.dims.nmocap
        as usize
        * 4);
    data_slice!(xpos, xpos, f64, |d: &Self| d.dims.nbody as usize * 3);
    data_slice!(xquat, xquat, f64, |d: &Self| d.dims.nbody as usize * 4);
    data_slice!(xmat, xmat, f64, |d: &Self| d.dims.nbody as usize * 9);
    data_slice!(xipos, xipos, f64, |d: &Self| d.dims.nbody as usize * 3);
    data_slice!(geom_xpos, geom_xpos, f64, |d: &Self| d.dims.ngeom as usize
        * 3);
    data_slice!(geom_xmat, geom_xmat, f64, |d: &Self| d.dims.ngeom as usize
        * 9);
    data_slice!(cam_xpos, cam_xpos, f64, |d: &Self| d.dims.ncam as usize * 3);
    data_slice!(cam_xmat, cam_xmat, f64, |d: &Self| d.dims.ncam as usize * 9);
    data_slice!(qfrc_bias, qfrc_bias, f64, |d: &Self| d.dims.nv as usize);
    data_slice!(qfrc_actuator, qfrc_actuator, f64, |d: &Self| d.dims.nv
        as usize);
    data_slice!(qfrc_constraint, qfrc_constraint, f64, |d: &Self| d.dims.nv
        as usize);

    pub fn efc_type(&self) -> &[i32] {
        // SAFETY: `efc_type` has `nefc` entries in `mjData`'s arena, refreshed after every step/forward.
        unsafe { raw_slice(self.ptrs.efc_type, self.nefc()) }
    }

    pub fn efc_id(&self) -> &[i32] {
        // SAFETY: `efc_id` has `nefc` entries in `mjData`'s arena, refreshed after every step/forward.
        unsafe { raw_slice(self.ptrs.efc_id, self.nefc()) }
    }

    pub fn efc_force(&self) -> &[f64] {
        // SAFETY: `efc_force` has `nefc` entries in `mjData`'s arena, refreshed after every step/forward.
        unsafe { raw_slice(self.ptrs.efc_force, self.nefc()) }
    }
}

impl Drop for MjData {
    fn drop(&mut self) {
        // SAFETY: `self.raw` was allocated by `mj_makeData` and is freed exactly once here.
        unsafe { ffi::mj_shim_delete_data(self.raw.as_ptr()) };
    }
}
