// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Safe RAII surfaceless Mesa EGL offscreen renderer for MuJoCo 4.0.1.
//!
//! Explicitly `!Send` and `!Sync` because OpenGL/EGL contexts are thread-affine.

use std::{ffi::CString, marker::PhantomData, ptr::NonNull};

use anyhow::{Context, Result, bail, ensure};
use libc::{c_char, c_int};

use crate::{
    data::MjData,
    ffi::{self, MjEglRendererRaw},
    model::MjModel,
    runtime::{MujocoRuntime, c_buf_to_string},
};

/// Thread-affine surfaceless Mesa EGL offscreen renderer bound to a named MuJoCo camera.
pub struct EglOffscreenRenderer {
    _runtime: MujocoRuntime,
    model_id: u64,
    raw: NonNull<MjEglRendererRaw>,
    width: u16,
    height: u16,
    // Enforce `!Send` and `!Sync` at compile time for OpenGL/EGL thread affinity.
    _not_send_sync: PhantomData<*mut ()>,
}

impl EglOffscreenRenderer {
    /// Create a surfaceless Mesa EGL pbuffer context and MuJoCo offscreen `mjrContext` + `mjvScene`.
    pub fn new(model: &MjModel, width: u16, height: u16, camera_name: &str) -> Result<Self> {
        let trimmed = camera_name.trim();
        ensure!(!trimmed.is_empty(), "camera_name must be non-empty");
        ensure!(
            (16..=4096).contains(&width) && (16..=4096).contains(&height),
            "camera dimensions {width}x{height} out of bounds [16, 4096]"
        );
        let c_cam = CString::new(trimmed).context("camera_name contains NUL")?;
        let mut err = [0 as c_char; 1024];

        // SAFETY: `model` is valid, `c_cam` is NUL-terminated, `err` is valid writable memory.
        let raw = unsafe {
            ffi::mj_shim_egl_create(
                model.as_ptr(),
                c_int::from(width),
                c_int::from(height),
                c_cam.as_ptr(),
                err.as_mut_ptr(),
                err.len() as c_int,
            )
        };
        let Some(nn) = NonNull::new(raw) else {
            let msg = c_buf_to_string(&err);
            bail!(
                "EGL offscreen renderer init failed for camera '{trimmed}': {}",
                if msg.is_empty() {
                    "unknown EGL error"
                } else {
                    &msg
                }
            );
        };

        Ok(Self {
            _runtime: model.runtime().clone(),
            model_id: model.model_id(),
            raw: nn,
            width,
            height,
            _not_send_sync: PhantomData,
        })
    }

    pub fn width(&self) -> u16 {
        self.width
    }

    pub fn height(&self) -> u16 {
        self.height
    }

    pub fn rgb24_byte_len(&self) -> usize {
        usize::from(self.width) * usize::from(self.height) * 3
    }

    /// Render the current `model`/`data` pose into a top-down RGB24 buffer (`width * height * 3`).
    pub fn render_rgb24(
        &mut self,
        model: &MjModel,
        data: &mut MjData,
        out_rgb24: &mut [u8],
    ) -> Result<()> {
        ensure!(
            self.model_id == model.model_id(),
            "EglOffscreenRenderer (model_id={}) used with mismatched MjModel (model_id={})",
            self.model_id,
            model.model_id()
        );
        ensure!(
            data.model_id() == model.model_id(),
            "MjData (model_id={}) used with mismatched MjModel (model_id={})",
            data.model_id(),
            model.model_id()
        );
        let expected = self.rgb24_byte_len();
        ensure!(
            out_rgb24.len() >= expected,
            "RGB24 output buffer length {} < expected {expected}",
            out_rgb24.len()
        );
        let mut err = [0 as c_char; 1024];
        // SAFETY: `self.raw`, `model`, `data`, `out_rgb24`, and `err` are all valid and matched;
        // `out_rgb24.len() >= expected`.
        let rc = unsafe {
            ffi::mj_shim_egl_render_rgb24(
                self.raw.as_ptr(),
                model.as_ptr(),
                data.as_mut_ptr(),
                out_rgb24.as_mut_ptr(),
                expected,
                err.as_mut_ptr(),
                err.len() as c_int,
            )
        };
        // `mjv_updateScene` mutates `mjData`; refresh cached pointers defensively before returning.
        data.refresh_ptrs();
        if rc != 0 {
            let msg = c_buf_to_string(&err);
            bail!(
                "EGL offscreen render failed: {}",
                if msg.is_empty() {
                    "unknown render error"
                } else {
                    &msg
                }
            );
        }
        Ok(())
    }
}

impl Drop for EglOffscreenRenderer {
    fn drop(&mut self) {
        // SAFETY: `self.raw` was allocated by `mj_shim_egl_create` on this thread and is freed once.
        unsafe { ffi::mj_shim_egl_destroy(self.raw.as_ptr()) };
    }
}
