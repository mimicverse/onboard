// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Safe RAII wrappers around MuJoCo 4.0.1 `mjVFS`, `mjModel`, and `mjData`.

use std::{
    ffi::{CStr, CString},
    mem::MaybeUninit,
    path::Path,
    ptr::NonNull,
    sync::atomic::{AtomicU64, Ordering},
};

static NEXT_MODEL_ID: AtomicU64 = AtomicU64::new(1);

use anyhow::{Context, Result, bail, ensure};
use libc::{c_char, c_int, c_void};

use crate::{
    constants::{MJ_NEQDATA, MJ_NIMP, MJ_NREF, MJ_NTEXROLE, ObjType},
    ffi::{self, MjModelDims, MjModelPtrs, MjModelRaw, MjOptionPod, MjVfsRaw, MjVisStatPod},
    runtime::{MujocoRuntime, c_buf_to_string},
};

/// # Safety
/// Caller guarantees `ptr` points to `len` valid initialized `T` elements for lifetime `'a` when `len > 0`.
#[inline]
pub(crate) unsafe fn raw_slice<'a, T>(ptr: *const T, len: usize) -> &'a [T] {
    if len == 0 || ptr.is_null() {
        &[]
    } else {
        // SAFETY: Caller guarantees non-null valid allocation of `len` elements for `'a`.
        unsafe { std::slice::from_raw_parts(ptr, len) }
    }
}

/// # Safety
/// Caller guarantees `ptr` points to `len` valid exclusively borrowed `T` elements for lifetime `'a` when `len > 0`.
#[inline]
pub(crate) unsafe fn raw_slice_mut<'a, T>(ptr: *mut T, len: usize) -> &'a mut [T] {
    if len == 0 || ptr.is_null() {
        &mut []
    } else {
        // SAFETY: Caller guarantees exclusive non-null allocation of `len` elements for `'a`.
        unsafe { std::slice::from_raw_parts_mut(ptr, len) }
    }
}

macro_rules! model_slice {
    ($name:ident, $field:ident, $ty:ty, $len:expr) => {
        pub fn $name(&self) -> &[$ty] {
            let len: usize = ($len)(self);
            // SAFETY: `self.ptrs` holds MuJoCo-owned `mjModel` buffers of exact size `len`
            // documented in `mjmodel.h`, valid for the lifetime of `&self`.
            unsafe { raw_slice(self.ptrs.$field, len) }
        }
    };
}

macro_rules! model_slice_mut {
    ($name:ident, $field:ident, $ty:ty, $len:expr) => {
        pub fn $name(&mut self) -> &mut [$ty] {
            let len: usize = ($len)(self);
            // SAFETY: `self.ptrs` holds MuJoCo-owned `mjModel` buffers of exact size `len`
            // documented in `mjmodel.h`, exclusively borrowed for `&mut self`.
            unsafe { raw_slice_mut(self.ptrs.$field, len) }
        }
    };
}

/// Convert a unit quaternion `(w, x, y, z)` to a row-major 3x3 rotation matrix via `mju_quat2Mat`.
pub fn quat_to_mat(_runtime: &MujocoRuntime, quat: [f64; 4]) -> [f64; 9] {
    let mut out = [0.0f64; 9];
    // SAFETY: Runtime is loaded; `out` has 9 doubles and `quat` has 4 doubles.
    unsafe { ffi::mj_shim_quat2mat(out.as_mut_ptr(), quat.as_ptr()) };
    out
}

/// Safe RAII wrapper over a MuJoCo virtual file system (`mjVFS`).
pub struct MjVfs {
    _runtime: MujocoRuntime,
    raw: NonNull<MjVfsRaw>,
}

// SAFETY: An `MjVfs` owns its MuJoCo VFS heap allocation exclusively.
unsafe impl Send for MjVfs {}

impl MjVfs {
    pub fn new(runtime: &MujocoRuntime) -> Result<Self> {
        // SAFETY: Runtime is loaded; `mj_shim_vfs_new` allocates and initializes an `mjVFS`.
        let ptr = unsafe { ffi::mj_shim_vfs_new() };
        let raw = NonNull::new(ptr).context("mj_defaultVFS allocation failed")?;
        Ok(Self {
            _runtime: runtime.clone(),
            raw,
        })
    }

    pub fn add_buffer(&mut self, name: &str, data: &[u8]) -> Result<()> {
        let c_name = CString::new(name).context("VFS asset name contains NUL")?;
        let len = c_int::try_from(data.len()).context("VFS asset buffer exceeds i32::MAX")?;
        // SAFETY: `self.raw` is valid, `c_name` is NUL-terminated, `data` is valid for `len` bytes.
        let rc = unsafe {
            ffi::mj_shim_vfs_add_buffer(
                self.raw.as_ptr(),
                c_name.as_ptr(),
                data.as_ptr().cast::<c_void>(),
                len,
            )
        };
        if rc != 0 && rc != 2 {
            bail!("mj_addBufferVFS failed for '{name}' with code {rc}");
        }
        Ok(())
    }

    pub(crate) fn as_ptr(&self) -> *const MjVfsRaw {
        self.raw.as_ptr()
    }
}

impl Drop for MjVfs {
    fn drop(&mut self) {
        // SAFETY: `self.raw` was created by `mj_shim_vfs_new` and is destroyed exactly once here.
        unsafe { ffi::mj_shim_vfs_free(self.raw.as_ptr()) };
    }
}

/// Safe RAII wrapper over a compiled MuJoCo 4.0.1 `mjModel`.
pub struct MjModel {
    runtime: MujocoRuntime,
    model_id: u64,
    raw: NonNull<MjModelRaw>,
    dims: MjModelDims,
    ptrs: MjModelPtrs,
}

// SAFETY: `MjModel` owns its `mjModel` allocation; read-only operations are thread-safe and
// mutations require `&mut self`.
unsafe impl Send for MjModel {}
// SAFETY: Shared references only allow immutable access to compiled model buffers and read-only
// MuJoCo calls (`mj_step`, `mj_forward`, `mj_makeData`, `mj_name2id`).
unsafe impl Sync for MjModel {}

impl MjModel {
    pub(crate) fn from_raw(runtime: MujocoRuntime, raw: NonNull<MjModelRaw>) -> Self {
        let mut dims = MaybeUninit::<MjModelDims>::uninit();
        let mut ptrs = MaybeUninit::<MjModelPtrs>::uninit();
        // SAFETY: `raw` is a valid compiled `mjModel*`; output structs are valid writable memory.
        unsafe {
            ffi::mj_shim_model_dims(raw.as_ptr(), dims.as_mut_ptr());
            ffi::mj_shim_model_ptrs(raw.as_ptr(), ptrs.as_mut_ptr());
        }
        // SAFETY: Both structs were completely initialized by the shim calls above.
        let (dims, ptrs) = unsafe { (dims.assume_init(), ptrs.assume_init()) };
        Self {
            runtime,
            model_id: NEXT_MODEL_ID.fetch_add(1, Ordering::Relaxed),
            raw,
            dims,
            ptrs,
        }
    }

    pub fn from_xml_path(runtime: &MujocoRuntime, path: impl AsRef<Path>) -> Result<Self> {
        Self::from_xml_path_with_vfs(runtime, path, None)
    }

    pub fn from_xml_path_with_vfs(
        runtime: &MujocoRuntime,
        path: impl AsRef<Path>,
        vfs: Option<&MjVfs>,
    ) -> Result<Self> {
        let p = path.as_ref();
        let c_path = CString::new(p.to_str().context("XML path must be valid UTF-8")?)
            .context("XML path contains NUL")?;
        let mut err = [0 as c_char; 1024];
        let vfs_ptr = vfs.map_or(std::ptr::null(), MjVfs::as_ptr);
        // SAFETY: Runtime is loaded; `c_path` and `err` are valid; `vfs_ptr` is null or valid.
        let raw = unsafe {
            ffi::mj_shim_load_xml(
                c_path.as_ptr(),
                vfs_ptr,
                err.as_mut_ptr(),
                err.len() as c_int,
            )
        };
        let Some(nn) = NonNull::new(raw) else {
            bail!(
                "mj_loadXML({}) failed: {}",
                p.display(),
                c_buf_to_string(&err)
            );
        };
        Ok(Self::from_raw(runtime.clone(), nn))
    }

    pub fn from_mjb_path(runtime: &MujocoRuntime, path: impl AsRef<Path>) -> Result<Self> {
        let p = path.as_ref();
        let c_path = CString::new(p.to_str().context("MJB path must be valid UTF-8")?)
            .context("MJB path contains NUL")?;
        // SAFETY: Runtime is loaded; `c_path` is NUL-terminated.
        let raw = unsafe { ffi::mj_shim_load_model_file(c_path.as_ptr(), std::ptr::null()) };
        let Some(nn) = NonNull::new(raw) else {
            bail!("mj_loadModel({}) failed", p.display());
        };
        Ok(Self::from_raw(runtime.clone(), nn))
    }

    pub fn from_mjb_bytes(runtime: &MujocoRuntime, bytes: &[u8]) -> Result<Self> {
        ensure!(!bytes.is_empty(), "MJB buffer must not be empty");
        let sz = i64::try_from(bytes.len()).context("MJB buffer exceeds i64::MAX")?;
        // SAFETY: Runtime is loaded; `bytes` is valid for `sz` bytes.
        let raw = unsafe { ffi::mj_shim_load_model_buffer(bytes.as_ptr().cast::<c_void>(), sz) };
        let Some(nn) = NonNull::new(raw) else {
            bail!("mj_loadModelBuffer failed");
        };
        Ok(Self::from_raw(runtime.clone(), nn))
    }

    pub fn try_clone(&self) -> Result<Self> {
        // SAFETY: `self.raw` is a valid `mjModel*`.
        let raw = unsafe { ffi::mj_shim_copy_model(self.raw.as_ptr()) };
        let nn = NonNull::new(raw).context("mj_copyModel failed")?;
        Ok(Self::from_raw(self.runtime.clone(), nn))
    }

    /// Embed external assets into a new hermetic `MjModel` (returns `None` if already embedded).
    pub fn embed_assets(&self) -> Result<Option<Self>> {
        let mut err = [0 as c_char; 1024];
        // SAFETY: `self.raw` is valid and `err` is writable.
        let raw = unsafe {
            ffi::mj_shim_embed_assets(self.raw.as_ptr(), err.as_mut_ptr(), err.len() as c_int)
        };
        if let Some(nn) = NonNull::new(raw) {
            return Ok(Some(Self::from_raw(self.runtime.clone(), nn)));
        }
        let msg = c_buf_to_string(&err);
        if !msg.is_empty() {
            bail!("mj_embedAssets failed: {msg}");
        }
        Ok(None)
    }

    /// Serialize this model to binary MJB bytes.
    pub fn save_mjb_bytes(&self) -> Result<Vec<u8>> {
        // SAFETY: `self.raw` is a valid `mjModel*`.
        let sz = unsafe { ffi::mj_shim_size_model(self.raw.as_ptr()) };
        ensure!(sz > 0, "mj_sizeModel returned non-positive size: {sz}");
        let mut buf = vec![0u8; sz as usize];
        // SAFETY: `buf` is valid writable memory of exact size `sz`.
        let rc = unsafe {
            ffi::mj_shim_save_model_buffer(self.raw.as_ptr(), buf.as_mut_ptr().cast::<c_void>(), sz)
        };
        ensure!(rc == 0, "mj_saveModel to buffer failed");
        Ok(buf)
    }

    /// Embed assets if needed and serialize a hermetic binary MJB buffer.
    pub fn serialize_hermetic_mjb(&self) -> Result<Vec<u8>> {
        if let Some(embedded) = self.embed_assets()? {
            embedded.save_mjb_bytes()
        } else {
            self.save_mjb_bytes()
        }
    }

    pub fn runtime(&self) -> &MujocoRuntime {
        &self.runtime
    }

    pub fn model_id(&self) -> u64 {
        self.model_id
    }

    pub(crate) fn as_ptr(&self) -> *const MjModelRaw {
        self.raw.as_ptr()
    }

    pub fn dims(&self) -> MjModelDims {
        self.dims
    }
    pub fn nq(&self) -> usize {
        self.dims.nq as usize
    }
    pub fn nv(&self) -> usize {
        self.dims.nv as usize
    }
    pub fn nu(&self) -> usize {
        self.dims.nu as usize
    }
    pub fn nactuator(&self) -> usize {
        self.dims.nactuator as usize
    }
    pub fn nout(&self) -> usize {
        self.dims.nout as usize
    }
    pub fn na(&self) -> usize {
        self.dims.na as usize
    }
    pub fn nbody(&self) -> usize {
        self.dims.nbody as usize
    }
    pub fn njnt(&self) -> usize {
        self.dims.njnt as usize
    }
    pub fn ngeom(&self) -> usize {
        self.dims.ngeom as usize
    }
    pub fn nsite(&self) -> usize {
        self.dims.nsite as usize
    }
    pub fn ncam(&self) -> usize {
        self.dims.ncam as usize
    }
    pub fn nlight(&self) -> usize {
        self.dims.nlight as usize
    }
    pub fn nflex(&self) -> usize {
        self.dims.nflex as usize
    }
    pub fn nmesh(&self) -> usize {
        self.dims.nmesh as usize
    }
    pub fn nskin(&self) -> usize {
        self.dims.nskin as usize
    }
    pub fn nhfield(&self) -> usize {
        self.dims.nhfield as usize
    }
    pub fn ntex(&self) -> usize {
        self.dims.ntex as usize
    }
    pub fn nmat(&self) -> usize {
        self.dims.nmat as usize
    }
    pub fn neq(&self) -> usize {
        self.dims.neq as usize
    }
    pub fn ntendon(&self) -> usize {
        self.dims.ntendon as usize
    }
    pub fn nmocap(&self) -> usize {
        self.dims.nmocap as usize
    }
    pub fn nkey(&self) -> usize {
        self.dims.nkey as usize
    }

    pub fn name2id(&self, obj_type: ObjType, name: &str) -> Option<usize> {
        let c_name = CString::new(name).ok()?;
        // SAFETY: `self.raw` is valid and `c_name` is NUL-terminated.
        let id =
            unsafe { ffi::mj_shim_name2id(self.raw.as_ptr(), obj_type as c_int, c_name.as_ptr()) };
        usize::try_from(id).ok()
    }

    pub fn id2name(&self, obj_type: ObjType, id: usize) -> Option<&str> {
        let raw_id = c_int::try_from(id).ok()?;
        // SAFETY: `self.raw` is valid; returned pointer is owned by `self.raw` for `&self`.
        let ptr = unsafe { ffi::mj_shim_id2name(self.raw.as_ptr(), obj_type as c_int, raw_id) };
        if ptr.is_null() {
            return None;
        }
        // SAFETY: Non-null NUL-terminated C string living inside `self.raw->names`.
        unsafe { CStr::from_ptr(ptr) }.to_str().ok()
    }

    pub fn option(&self) -> MjOptionPod {
        let mut out = MaybeUninit::<MjOptionPod>::uninit();
        // SAFETY: `self.raw` is valid and `out` is writable.
        unsafe {
            ffi::mj_shim_model_get_opt(self.raw.as_ptr(), out.as_mut_ptr());
            out.assume_init()
        }
    }

    pub fn set_option(&mut self, opt: &MjOptionPod) {
        // SAFETY: `self.raw` is uniquely borrowed via `&mut self`.
        unsafe { ffi::mj_shim_model_set_opt(self.raw.as_ptr(), opt) };
    }

    pub fn vis_stat(&self) -> MjVisStatPod {
        let mut out = MaybeUninit::<MjVisStatPod>::uninit();
        // SAFETY: `self.raw` is valid and `out` is writable.
        unsafe {
            ffi::mj_shim_model_get_vis_stat(self.raw.as_ptr(), out.as_mut_ptr());
            out.assume_init()
        }
    }

    // --- Typed Model Slices ---

    model_slice!(qpos0, qpos0, f64, |m: &Self| m.nq());

    model_slice!(body_parentid, body_parentid, i32, |m: &Self| m.nbody());
    model_slice!(body_rootid, body_rootid, i32, |m: &Self| m.nbody());
    model_slice!(body_weldid, body_weldid, i32, |m: &Self| m.nbody());
    model_slice!(body_mocapid, body_mocapid, i32, |m: &Self| m.nbody());
    model_slice!(body_jntnum, body_jntnum, i32, |m: &Self| m.nbody());
    model_slice!(body_jntadr, body_jntadr, i32, |m: &Self| m.nbody());
    model_slice!(body_dofnum, body_dofnum, i32, |m: &Self| m.nbody());
    model_slice!(body_dofadr, body_dofadr, i32, |m: &Self| m.nbody());
    model_slice!(body_geomnum, body_geomnum, i32, |m: &Self| m.nbody());
    model_slice!(body_geomadr, body_geomadr, i32, |m: &Self| m.nbody());
    model_slice!(body_pos, body_pos, f64, |m: &Self| m.nbody() * 3);
    model_slice_mut!(body_pos_mut, body_pos, f64, |m: &Self| m.nbody() * 3);
    model_slice!(body_quat, body_quat, f64, |m: &Self| m.nbody() * 4);
    model_slice!(body_mass, body_mass, f64, |m: &Self| m.nbody());
    model_slice_mut!(body_mass_mut, body_mass, f64, |m: &Self| m.nbody());

    model_slice!(jnt_type, jnt_type, i32, |m: &Self| m.njnt());
    model_slice!(jnt_qposadr, jnt_qposadr, i32, |m: &Self| m.njnt());
    model_slice!(jnt_dofadr, jnt_dofadr, i32, |m: &Self| m.njnt());
    model_slice!(jnt_bodyid, jnt_bodyid, i32, |m: &Self| m.njnt());
    model_slice!(jnt_limited, jnt_limited, u8, |m: &Self| m.njnt());
    model_slice!(jnt_range, jnt_range, f64, |m: &Self| m.njnt() * 2);

    model_slice!(dof_frictionloss, dof_frictionloss, f64, |m: &Self| m.nv());
    model_slice_mut!(dof_frictionloss_mut, dof_frictionloss, f64, |m: &Self| m
        .nv());
    model_slice!(dof_damping, dof_damping, f64, |m: &Self| m.nv());
    model_slice_mut!(dof_damping_mut, dof_damping, f64, |m: &Self| m.nv());
    model_slice!(dof_armature, dof_armature, f64, |m: &Self| m.nv());
    model_slice_mut!(dof_armature_mut, dof_armature, f64, |m: &Self| m.nv());
    model_slice!(dof_solref, dof_solref, f64, |m: &Self| m.nv() * MJ_NREF);
    model_slice_mut!(dof_solref_mut, dof_solref, f64, |m: &Self| m.nv() * MJ_NREF);
    model_slice!(dof_solimp, dof_solimp, f64, |m: &Self| m.nv() * MJ_NIMP);
    model_slice_mut!(dof_solimp_mut, dof_solimp, f64, |m: &Self| m.nv() * MJ_NIMP);

    model_slice!(actuator_trntype, actuator_trntype, i32, |m: &Self| m
        .nactuator());
    model_slice!(actuator_trnid, actuator_trnid, i32, |m: &Self| m
        .nactuator()
        * 2);
    model_slice!(
        actuator_forcelimited,
        actuator_forcelimited,
        u8,
        |m: &Self| m.nactuator()
    );
    model_slice!(
        actuator_ctrllimited,
        actuator_ctrllimited,
        u8,
        |m: &Self| m.nu()
    );
    model_slice!(actuator_forcerange, actuator_forcerange, f64, |m: &Self| m
        .nactuator()
        * 2);
    model_slice_mut!(
        actuator_forcerange_mut,
        actuator_forcerange,
        f64,
        |m: &Self| m.nactuator() * 2
    );
    model_slice!(actuator_ctrlrange, actuator_ctrlrange, f64, |m: &Self| m
        .nu()
        * 2);
    model_slice!(actuator_gear, actuator_gear, f64, |m: &Self| m.nout() * 6);

    model_slice!(eq_type, eq_type, i32, |m: &Self| m.neq());
    model_slice!(eq_obj1id, eq_obj1id, i32, |m: &Self| m.neq());
    model_slice!(eq_obj2id, eq_obj2id, i32, |m: &Self| m.neq());
    model_slice!(eq_objtype, eq_objtype, i32, |m: &Self| m.neq());
    model_slice!(eq_active0, eq_active0, u8, |m: &Self| m.neq());
    model_slice!(eq_data, eq_data, f64, |m: &Self| m.neq() * MJ_NEQDATA);
    model_slice_mut!(eq_data_mut, eq_data, f64, |m: &Self| m.neq() * MJ_NEQDATA);

    model_slice!(geom_type, geom_type, i32, |m: &Self| m.ngeom());
    model_slice!(geom_contype, geom_contype, i32, |m: &Self| m.ngeom());
    model_slice_mut!(geom_contype_mut, geom_contype, i32, |m: &Self| m.ngeom());
    model_slice!(geom_conaffinity, geom_conaffinity, i32, |m: &Self| m
        .ngeom());
    model_slice_mut!(geom_conaffinity_mut, geom_conaffinity, i32, |m: &Self| m
        .ngeom());
    model_slice!(geom_condim, geom_condim, i32, |m: &Self| m.ngeom());
    model_slice_mut!(geom_condim_mut, geom_condim, i32, |m: &Self| m.ngeom());
    model_slice!(geom_bodyid, geom_bodyid, i32, |m: &Self| m.ngeom());
    model_slice!(geom_dataid, geom_dataid, i32, |m: &Self| m.ngeom());
    model_slice!(geom_matid, geom_matid, i32, |m: &Self| m.ngeom());
    model_slice!(geom_group, geom_group, i32, |m: &Self| m.ngeom());
    model_slice!(geom_priority, geom_priority, i32, |m: &Self| m.ngeom());
    model_slice_mut!(geom_priority_mut, geom_priority, i32, |m: &Self| m.ngeom());
    model_slice!(geom_size, geom_size, f64, |m: &Self| m.ngeom() * 3);
    model_slice_mut!(geom_size_mut, geom_size, f64, |m: &Self| m.ngeom() * 3);
    model_slice!(geom_rbound, geom_rbound, f64, |m: &Self| m.ngeom());
    model_slice!(geom_pos, geom_pos, f64, |m: &Self| m.ngeom() * 3);
    model_slice!(geom_quat, geom_quat, f64, |m: &Self| m.ngeom() * 4);
    model_slice!(geom_friction, geom_friction, f64, |m: &Self| m.ngeom() * 3);
    model_slice_mut!(geom_friction_mut, geom_friction, f64, |m: &Self| m.ngeom()
        * 3);
    model_slice!(geom_rgba, geom_rgba, f32, |m: &Self| m.ngeom() * 4);

    model_slice!(mesh_vertadr, mesh_vertadr, i32, |m: &Self| m.nmesh());
    model_slice!(mesh_vertnum, mesh_vertnum, i32, |m: &Self| m.nmesh());
    model_slice!(mesh_faceadr, mesh_faceadr, i32, |m: &Self| m.nmesh());
    model_slice!(mesh_facenum, mesh_facenum, i32, |m: &Self| m.nmesh());
    model_slice!(mesh_normaladr, mesh_normaladr, i32, |m: &Self| m.nmesh());
    model_slice!(mesh_normalnum, mesh_normalnum, i32, |m: &Self| m.nmesh());
    model_slice!(mesh_texcoordadr, mesh_texcoordadr, i32, |m: &Self| m
        .nmesh());
    model_slice!(mesh_texcoordnum, mesh_texcoordnum, i32, |m: &Self| m
        .nmesh());
    model_slice!(mesh_face, mesh_face, i32, |m: &Self| m.dims.nmeshface
        as usize
        * 3);
    model_slice!(
        mesh_facenormal,
        mesh_facenormal,
        i32,
        |m: &Self| m.dims.nmeshface as usize * 3
    );
    model_slice!(
        mesh_facetexcoord,
        mesh_facetexcoord,
        i32,
        |m: &Self| m.dims.nmeshface as usize * 3
    );
    model_slice!(mesh_vert, mesh_vert, f32, |m: &Self| m.dims.nmeshvert
        as usize
        * 3);
    model_slice!(mesh_normal, mesh_normal, f32, |m: &Self| m.dims.nmeshnormal
        as usize
        * 3);
    model_slice!(
        mesh_texcoord,
        mesh_texcoord,
        f32,
        |m: &Self| m.dims.nmeshtexcoord as usize * 2
    );

    model_slice!(hfield_nrow, hfield_nrow, i32, |m: &Self| m.nhfield());
    model_slice!(hfield_ncol, hfield_ncol, i32, |m: &Self| m.nhfield());
    model_slice!(hfield_adr, hfield_adr, i32, |m: &Self| m.nhfield());
    model_slice!(hfield_size, hfield_size, f64, |m: &Self| m.nhfield() * 4);
    model_slice!(hfield_data, hfield_data, f32, |m: &Self| m.dims.nhfielddata
        as usize);

    model_slice!(tex_type, tex_type, i32, |m: &Self| m.ntex());
    model_slice!(tex_colorspace, tex_colorspace, i32, |m: &Self| m.ntex());
    model_slice!(tex_height, tex_height, i32, |m: &Self| m.ntex());
    model_slice!(tex_width, tex_width, i32, |m: &Self| m.ntex());
    model_slice!(tex_nchannel, tex_nchannel, i32, |m: &Self| m.ntex());
    model_slice!(tex_adr, tex_adr, i64, |m: &Self| m.ntex());
    model_slice!(tex_data, tex_data, u8, |m: &Self| m.dims.ntexdata as usize);

    model_slice!(mat_texid, mat_texid, i32, |m: &Self| m.nmat() * MJ_NTEXROLE);
    model_slice!(mat_texuniform, mat_texuniform, u8, |m: &Self| m.nmat());
    model_slice!(mat_texrepeat, mat_texrepeat, f32, |m: &Self| m.nmat() * 2);
    model_slice!(mat_emission, mat_emission, f32, |m: &Self| m.nmat());
    model_slice!(mat_specular, mat_specular, f32, |m: &Self| m.nmat());
    model_slice!(mat_shininess, mat_shininess, f32, |m: &Self| m.nmat());
    model_slice!(mat_reflectance, mat_reflectance, f32, |m: &Self| m.nmat());
    model_slice!(mat_rgba, mat_rgba, f32, |m: &Self| m.nmat() * 4);

    model_slice!(light_type, light_type, i32, |m: &Self| m.nlight());
    model_slice!(light_bodyid, light_bodyid, i32, |m: &Self| m.nlight());
    model_slice!(light_castshadow, light_castshadow, u8, |m: &Self| m
        .nlight());
    model_slice!(light_pos, light_pos, f64, |m: &Self| m.nlight() * 3);
    model_slice!(light_dir, light_dir, f64, |m: &Self| m.nlight() * 3);
    model_slice!(light_ambient, light_ambient, f32, |m: &Self| m.nlight() * 3);
    model_slice!(light_diffuse, light_diffuse, f32, |m: &Self| m.nlight() * 3);
    model_slice!(light_specular, light_specular, f32, |m: &Self| m.nlight()
        * 3);

    model_slice!(cam_mode, cam_mode, i32, |m: &Self| m.ncam());
    model_slice!(cam_bodyid, cam_bodyid, i32, |m: &Self| m.ncam());
    model_slice!(cam_targetbodyid, cam_targetbodyid, i32, |m: &Self| m.ncam());
    model_slice!(cam_projection, cam_projection, i32, |m: &Self| m.ncam());
    model_slice!(cam_resolution, cam_resolution, i32, |m: &Self| m.ncam() * 2);
    model_slice!(cam_pos, cam_pos, f64, |m: &Self| m.ncam() * 3);
    model_slice!(cam_quat, cam_quat, f64, |m: &Self| m.ncam() * 4);
    model_slice!(cam_fovy, cam_fovy, f64, |m: &Self| m.ncam());
}

impl Drop for MjModel {
    fn drop(&mut self) {
        // SAFETY: `self.raw` was allocated by MuJoCo and is freed exactly once here.
        unsafe { ffi::mj_shim_delete_model(self.raw.as_ptr()) };
    }
}
