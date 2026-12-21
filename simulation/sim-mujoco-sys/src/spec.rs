// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Safe RAII wrapper around MuJoCo 4.0.1 `mjSpec` programmatic model compiler API.
//!
//! Handle validity is enforced **before** dereferencing any C pointer via `(spec_id, generation)`
//! backed by a live-element generation registry (`HashMap<usize, u64>`): `delete_element` refreshes
//! the surviving set from `mjs_firstElement`/`mjs_nextElement` so deleted and recycled addresses
//! fail closed while unrelated live handles remain valid.

use std::{
    collections::{BTreeMap, HashMap},
    ffi::{CStr, CString},
    mem::MaybeUninit,
    path::Path,
    ptr::NonNull,
    sync::atomic::{AtomicU64, Ordering},
};

use anyhow::{Context, Result, bail, ensure};
use libc::{c_char, c_int};

pub use crate::spec_handles::{
    SpecActuator, SpecBody, SpecCamera, SpecElement, SpecEquality, SpecExclude, SpecFrame,
    SpecGeom, SpecJoint,
};
use crate::{
    constants::ObjType,
    ffi::{
        self, MjCompilerPod, MjOptionPod, MjSpecActuatorAttrs, MjSpecBodyAttrs, MjSpecCameraAttrs,
        MjSpecEqualityAttrs, MjSpecFrameAttrs, MjSpecGeomAttrs, MjSpecJointAttrs, MjSpecRaw,
        MjsBodyRaw, MjsElementRaw,
    },
    model::{MjModel, MjVfs},
    runtime::{MujocoRuntime, c_buf_to_string},
    spec_handles::{SPEC_OBJ_TYPES, typed_ptr_for_elem},
};

static NEXT_SPEC_ID: AtomicU64 = AtomicU64::new(1);

macro_rules! impl_typed_spec_handles {
    ($(
        $handle:ident,
        $obj_type:expr,
        $list_fn:ident,
        $elem_fn:ident,
        $check_fn:ident,
        $as_ffi:ident,
        $elem_ffi:ident,
        $label:literal
    );* $(;)?) => {
        $(
            pub fn $list_fn(&self) -> Vec<$handle> {
                self.elements($obj_type)
                    .into_iter()
                    // SAFETY: Every element returned for `$obj_type` converts via `$as_ffi`.
                    .filter_map(|e| NonNull::new(unsafe { ffi::$as_ffi(e.raw.as_ptr()) }))
                    .map(|raw| $handle {
                        raw,
                        spec_id: self.spec_id,
                        generation: self.lookup_generation(raw.as_ptr() as usize),
                    })
                    .collect()
            }

            pub fn $elem_fn(&self, handle: $handle) -> Result<SpecElement> {
                self.$check_fn(handle)?;
                // SAFETY: `handle` passed pre-deref `(spec_id, generation)` validation for `self`.
                let raw = NonNull::new(unsafe { ffi::$elem_ffi(handle.raw.as_ptr()) })
                    .context(concat!($label, " missing mjsElement"))?;
                Ok(self.make_elem(raw))
            }

            fn $check_fn(&self, handle: $handle) -> Result<()> {
                self.check_handle_live(handle.spec_id, handle.raw.as_ptr() as usize, handle.generation)
            }
        )*
    };
}

macro_rules! impl_body_child_adders {
    ($(
        $add_fn:ident,
        $handle:ident,
        $ffi_fn:ident,
        $elem_ffi:ident,
        $err_msg:literal
    );* $(;)?) => {
        $(
            pub fn $add_fn(&mut self, body: SpecBody) -> Result<$handle> {
                self.check_body(body)?;
                // SAFETY: `body` passed pre-deref validation for `self`.
                let raw = NonNull::new(unsafe { ffi::$ffi_fn(body.raw.as_ptr()) })
                    .context($err_msg)?;
                // SAFETY: `raw` is a freshly created typed child inside `self`.
                let elem_ptr = unsafe { ffi::$elem_ffi(raw.as_ptr()) };
                let generation = self.register_new_pair(raw.as_ptr() as usize, elem_ptr);
                Ok($handle {
                    raw,
                    spec_id: self.spec_id,
                    generation,
                })
            }
        )*
    };
}

macro_rules! impl_pod_attrs {
    ($(
        $handle:ident,
        $attrs:ty,
        $check_fn:ident,
        $get_fn:ident,
        $set_fn:ident,
        $get_ffi:ident,
        $set_ffi:ident
    );* $(;)?) => {
        $(
            pub fn $get_fn(&self, handle: $handle) -> Result<$attrs> {
                self.$check_fn(handle)?;
                let mut out = MaybeUninit::<$attrs>::uninit();
                // SAFETY: `handle` is validated live in `self` and `out` is writable.
                unsafe {
                    ffi::$get_ffi(handle.raw.as_ptr(), out.as_mut_ptr());
                    Ok(out.assume_init())
                }
            }

            pub fn $set_fn(&mut self, handle: $handle, attrs: &$attrs) -> Result<()> {
                self.$check_fn(handle)?;
                // SAFETY: `handle` is validated live in `self`.
                unsafe { ffi::$set_ffi(handle.raw.as_ptr(), attrs) };
                Ok(())
            }
        )*
    };
}

/// Safe RAII programmatic MuJoCo 4.0.1 specification (`mjSpec`) with owned VFS asset table.
pub struct MjSpec {
    runtime: MujocoRuntime,
    raw: NonNull<MjSpecRaw>,
    spec_id: u64,
    next_gen: u64,
    live_handles: HashMap<usize, u64>,
    world_body: Option<NonNull<MjsBodyRaw>>,
    world_elem: Option<NonNull<MjsElementRaw>>,
    assets: BTreeMap<String, Vec<u8>>,
}

// SAFETY: `MjSpec` exclusively owns its MuJoCo `mjSpec` allocation and can be moved between threads.
unsafe impl Send for MjSpec {}

impl MjSpec {
    fn wrap(
        runtime: MujocoRuntime,
        raw: NonNull<MjSpecRaw>,
        assets: BTreeMap<String, Vec<u8>>,
    ) -> Self {
        let world_c = c"world";
        // SAFETY: `raw` is a freshly constructed valid `mjSpec*`.
        let world_body =
            NonNull::new(unsafe { ffi::mj_shim_spec_find_body(raw.as_ptr(), world_c.as_ptr()) });
        let world_elem = world_body.and_then(|wb| {
            // SAFETY: `wb` is the live immortal world body of `raw`.
            NonNull::new(unsafe { ffi::mj_shim_body_element(wb.as_ptr()) })
        });
        let mut spec = Self {
            runtime,
            raw,
            spec_id: NEXT_SPEC_ID.fetch_add(1, Ordering::Relaxed),
            next_gen: 1,
            live_handles: HashMap::new(),
            world_body,
            world_elem,
            assets,
        };
        spec.sync_live_handles();
        spec
    }

    pub fn new(runtime: &MujocoRuntime) -> Result<Self> {
        // SAFETY: Runtime is loaded.
        let raw =
            NonNull::new(unsafe { ffi::mj_shim_spec_make() }).context("mj_makeSpec failed")?;
        Ok(Self::wrap(runtime.clone(), raw, BTreeMap::new()))
    }

    pub fn from_xml_path(
        runtime: &MujocoRuntime,
        path: impl AsRef<Path>,
        assets: Option<&BTreeMap<String, Vec<u8>>>,
    ) -> Result<Self> {
        let p = path.as_ref();
        let c_path = CString::new(p.to_str().context("XML path must be valid UTF-8")?)
            .context("XML path contains NUL")?;
        let owned_assets = assets.cloned().unwrap_or_default();
        let vfs = build_vfs_if_nonempty(runtime, &owned_assets)?;
        let mut err = [0 as c_char; 1024];
        let vfs_ptr = vfs.as_ref().map_or(std::ptr::null(), MjVfs::as_ptr);
        // SAFETY: Runtime is loaded; `c_path` and `err` are valid; `vfs_ptr` is null or valid.
        let raw = unsafe {
            ffi::mj_shim_spec_parse_xml(
                c_path.as_ptr(),
                vfs_ptr,
                err.as_mut_ptr(),
                err.len() as c_int,
            )
        };
        let Some(nn) = NonNull::new(raw) else {
            bail!(
                "mj_parseXML({}) failed: {}",
                p.display(),
                c_buf_to_string(&err)
            );
        };
        Ok(Self::wrap(runtime.clone(), nn, owned_assets))
    }

    pub fn from_xml_string(
        runtime: &MujocoRuntime,
        xml: &str,
        assets: Option<&BTreeMap<String, Vec<u8>>>,
    ) -> Result<Self> {
        let c_xml = CString::new(xml).context("MJCF XML contains interior NUL")?;
        let owned_assets = assets.cloned().unwrap_or_default();
        let vfs = build_vfs_if_nonempty(runtime, &owned_assets)?;
        let mut err = [0 as c_char; 1024];
        let vfs_ptr = vfs.as_ref().map_or(std::ptr::null(), MjVfs::as_ptr);
        // SAFETY: Runtime is loaded; `c_xml` and `err` are valid; `vfs_ptr` is null or valid.
        let raw = unsafe {
            ffi::mj_shim_spec_parse_xml_string(
                c_xml.as_ptr(),
                vfs_ptr,
                err.as_mut_ptr(),
                err.len() as c_int,
            )
        };
        let Some(nn) = NonNull::new(raw) else {
            bail!("mj_parseXMLString failed: {}", c_buf_to_string(&err));
        };
        Ok(Self::wrap(runtime.clone(), nn, owned_assets))
    }

    pub fn try_clone(&self) -> Result<Self> {
        // SAFETY: `self.raw` is a valid `mjSpec*`.
        let raw = NonNull::new(unsafe { ffi::mj_shim_spec_copy(self.raw.as_ptr()) })
            .context("mj_copySpec failed")?;
        Ok(Self::wrap(self.runtime.clone(), raw, self.assets.clone()))
    }

    /// Add or overwrite an in-memory VFS asset used during `compile()`.
    pub fn add_asset(&mut self, name: impl Into<String>, bytes: Vec<u8>) {
        self.assets.insert(name.into(), bytes);
    }

    /// Compile this `MjSpec` into a live `MjModel`, supplying any attached VFS assets.
    pub fn compile(&mut self) -> Result<MjModel> {
        let vfs = build_vfs_if_nonempty(&self.runtime, &self.assets)?;
        let mut err = [0 as c_char; 1024];
        let vfs_ptr = vfs.as_ref().map_or(std::ptr::null(), MjVfs::as_ptr);
        // SAFETY: `self.raw` is valid; `vfs_ptr` is null or valid; `err` is writable.
        let raw = unsafe {
            ffi::mj_shim_spec_compile(
                self.raw.as_ptr(),
                vfs_ptr,
                err.as_mut_ptr(),
                err.len() as c_int,
            )
        };
        let Some(nn) = NonNull::new(raw) else {
            bail!("mj_compile failed: {}", c_buf_to_string(&err));
        };
        self.sync_live_handles();
        Ok(MjModel::from_raw(self.runtime.clone(), nn))
    }

    fn alloc_generation(&mut self) -> u64 {
        let g = self.next_gen;
        self.next_gen = self.next_gen.wrapping_add(1).max(1);
        g
    }

    fn register_new_pair(&mut self, typed_addr: usize, elem_ptr: *mut MjsElementRaw) -> u64 {
        let g = self.alloc_generation();
        self.live_handles.insert(typed_addr, g);
        if !elem_ptr.is_null() {
            self.live_handles.insert(elem_ptr as usize, g);
        }
        g
    }

    fn sync_live_handles(&mut self) {
        let mut next_live = HashMap::with_capacity(self.live_handles.len().max(32));
        let mut preserve_or_mint = |addr: usize| {
            let generation = self.live_handles.get(&addr).copied().unwrap_or_else(|| {
                let g = self.next_gen;
                self.next_gen = self.next_gen.wrapping_add(1).max(1);
                g
            });
            next_live.insert(addr, generation);
        };
        if let Some(wb) = self.world_body {
            preserve_or_mint(wb.as_ptr() as usize);
        }
        if let Some(we) = self.world_elem {
            preserve_or_mint(we.as_ptr() as usize);
        }
        for &obj_type in SPEC_OBJ_TYPES {
            // SAFETY: `self.raw` is a valid `mjSpec*`.
            let mut cur =
                unsafe { ffi::mj_shim_spec_first_element(self.raw.as_ptr(), obj_type as c_int) };
            while let Some(raw) = NonNull::new(cur) {
                preserve_or_mint(raw.as_ptr() as usize);
                if let Some(typed_addr) = typed_ptr_for_elem(obj_type, raw.as_ptr()) {
                    preserve_or_mint(typed_addr);
                }
                // SAFETY: `raw` is a valid element inside `self.raw`.
                cur = unsafe { ffi::mj_shim_spec_next_element(self.raw.as_ptr(), raw.as_ptr()) };
            }
        }
        self.live_handles = next_live;
    }

    fn lookup_generation(&self, addr: usize) -> u64 {
        self.live_handles.get(&addr).copied().unwrap_or(0)
    }

    fn make_elem(&self, raw: NonNull<MjsElementRaw>) -> SpecElement {
        SpecElement {
            raw,
            spec_id: self.spec_id,
            generation: self.lookup_generation(raw.as_ptr() as usize),
        }
    }

    fn check_handle_live(&self, spec_id: u64, addr: usize, generation: u64) -> Result<()> {
        ensure!(
            spec_id == self.spec_id,
            "Spec handle belongs to a different MjSpec"
        );
        ensure!(
            generation != 0 && self.live_handles.get(&addr).copied() == Some(generation),
            "Spec handle invalidated by deletion"
        );
        Ok(())
    }

    fn check_elem(&self, elem: SpecElement) -> Result<()> {
        self.check_handle_live(elem.spec_id, elem.raw.as_ptr() as usize, elem.generation)
    }

    pub fn option(&self) -> MjOptionPod {
        let mut out = MaybeUninit::<MjOptionPod>::uninit();
        // SAFETY: `self.raw` is valid and `out` is writable.
        unsafe {
            ffi::mj_shim_spec_get_opt(self.raw.as_ptr(), out.as_mut_ptr());
            out.assume_init()
        }
    }

    pub fn set_option(&mut self, opt: &MjOptionPod) {
        // SAFETY: `self.raw` is uniquely borrowed.
        unsafe { ffi::mj_shim_spec_set_opt(self.raw.as_ptr(), opt) };
    }

    pub fn compiler(&self) -> MjCompilerPod {
        let mut out = MaybeUninit::<MjCompilerPod>::uninit();
        // SAFETY: `self.raw` is valid and `out` is writable.
        unsafe {
            ffi::mj_shim_spec_get_compiler(self.raw.as_ptr(), out.as_mut_ptr());
            out.assume_init()
        }
    }

    pub fn set_compiler(&mut self, c: &MjCompilerPod) {
        // SAFETY: `self.raw` is uniquely borrowed.
        unsafe { ffi::mj_shim_spec_set_compiler(self.raw.as_ptr(), c) };
    }

    pub fn meshdir(&self) -> Option<String> {
        // SAFETY: `self.raw` is valid.
        c_ptr_to_opt_string(unsafe { ffi::mj_shim_spec_get_meshdir(self.raw.as_ptr()) })
    }

    pub fn set_meshdir(&mut self, dir: &str) -> Result<()> {
        let c = CString::new(dir).context("meshdir contains NUL")?;
        // SAFETY: `self.raw` and `c` are valid.
        unsafe { ffi::mj_shim_spec_set_meshdir(self.raw.as_ptr(), c.as_ptr()) };
        Ok(())
    }

    pub fn set_texturedir(&mut self, dir: &str) -> Result<()> {
        let c = CString::new(dir).context("texturedir contains NUL")?;
        // SAFETY: `self.raw` and `c` are valid.
        unsafe { ffi::mj_shim_spec_set_texturedir(self.raw.as_ptr(), c.as_ptr()) };
        Ok(())
    }

    // --- Discovery & Traversal ---

    pub fn worldbody(&self) -> Result<SpecBody> {
        let raw = self.world_body.context("MjSpec missing world body")?;
        Ok(SpecBody {
            raw,
            spec_id: self.spec_id,
            generation: self.lookup_generation(raw.as_ptr() as usize),
        })
    }

    pub fn find_body(&self, name: &str) -> Option<SpecBody> {
        let c = CString::new(name).ok()?;
        // SAFETY: `self.raw` and `c` are valid.
        let raw =
            NonNull::new(unsafe { ffi::mj_shim_spec_find_body(self.raw.as_ptr(), c.as_ptr()) })?;
        Some(SpecBody {
            raw,
            spec_id: self.spec_id,
            generation: self.lookup_generation(raw.as_ptr() as usize),
        })
    }

    pub fn find_element(&self, obj_type: ObjType, name: &str) -> Option<SpecElement> {
        let c = CString::new(name).ok()?;
        // SAFETY: `self.raw` and `c` are valid.
        let raw = NonNull::new(unsafe {
            ffi::mj_shim_spec_find_element(self.raw.as_ptr(), obj_type as c_int, c.as_ptr())
        })?;
        Some(self.make_elem(raw))
    }

    pub fn find_geom(&self, name: &str) -> Option<SpecGeom> {
        let elem = self.find_element(ObjType::Geom, name)?;
        // SAFETY: `elem` came from `self` with `ObjType::Geom`.
        let raw = NonNull::new(unsafe { ffi::mj_shim_as_geom(elem.raw.as_ptr()) })?;
        Some(SpecGeom {
            raw,
            spec_id: self.spec_id,
            generation: self.lookup_generation(raw.as_ptr() as usize),
        })
    }

    pub fn find_joint(&self, name: &str) -> Option<SpecJoint> {
        let elem = self.find_element(ObjType::Joint, name)?;
        // SAFETY: `elem` came from `self` with `ObjType::Joint`.
        let raw = NonNull::new(unsafe { ffi::mj_shim_as_joint(elem.raw.as_ptr()) })?;
        Some(SpecJoint {
            raw,
            spec_id: self.spec_id,
            generation: self.lookup_generation(raw.as_ptr() as usize),
        })
    }

    pub fn elements(&self, obj_type: ObjType) -> Vec<SpecElement> {
        let mut out = Vec::new();
        // SAFETY: `self.raw` is valid.
        let mut cur =
            unsafe { ffi::mj_shim_spec_first_element(self.raw.as_ptr(), obj_type as c_int) };
        while let Some(raw) = NonNull::new(cur) {
            out.push(self.make_elem(raw));
            // SAFETY: `cur` is a valid element inside `self.raw`.
            cur = unsafe { ffi::mj_shim_spec_next_element(self.raw.as_ptr(), raw.as_ptr()) };
        }
        out
    }

    impl_typed_spec_handles! {
        SpecBody, ObjType::Body, bodies, body_element, check_body, mj_shim_as_body, mj_shim_body_element, "body";
        SpecGeom, ObjType::Geom, geoms, geom_element, check_geom, mj_shim_as_geom, mj_shim_geom_element, "geom";
        SpecJoint, ObjType::Joint, joints, joint_element, check_joint, mj_shim_as_joint, mj_shim_joint_element, "joint";
        SpecCamera, ObjType::Camera, cameras, camera_element, check_camera, mj_shim_as_camera, mj_shim_camera_element, "camera";
        SpecEquality, ObjType::Equality, equalities, equality_element, check_equality, mj_shim_as_equality, mj_shim_equality_element, "equality";
        SpecActuator, ObjType::Actuator, actuators, actuator_element, check_actuator, mj_shim_as_actuator, mj_shim_actuator_element, "actuator";
        SpecFrame, ObjType::Frame, frames, frame_element, check_frame, mj_shim_as_frame, mj_shim_frame_element, "frame";
        SpecExclude, ObjType::Exclude, excludes, exclude_element, check_exclude, mj_shim_as_exclude, mj_shim_exclude_element, "exclude";
    }

    pub fn body_joints(&self, body: SpecBody) -> Result<Vec<SpecJoint>> {
        self.check_body(body)?;
        let mut out = Vec::new();
        // SAFETY: `body` is a validated live body in `self`.
        let mut cur =
            unsafe { ffi::mj_shim_body_first_child(body.raw.as_ptr(), ObjType::Joint as c_int, 0) };
        while let Some(elem) = NonNull::new(cur) {
            // SAFETY: `elem` is a `Joint` child of `body`.
            if let Some(raw) = NonNull::new(unsafe { ffi::mj_shim_as_joint(elem.as_ptr()) }) {
                out.push(SpecJoint {
                    raw,
                    spec_id: self.spec_id,
                    generation: self.lookup_generation(raw.as_ptr() as usize),
                });
            }
            // SAFETY: `cur` is a valid child element of `body`.
            cur = unsafe { ffi::mj_shim_body_next_child(body.raw.as_ptr(), elem.as_ptr(), 0) };
        }
        Ok(out)
    }

    // --- Element Identity, Parent, Name, Delete, Attach ---

    pub fn element_parent(&self, elem: SpecElement) -> Result<Option<SpecBody>> {
        self.check_elem(elem)?;
        // SAFETY: `elem` is validated live in `self`.
        let parent = unsafe { ffi::mj_shim_elem_parent(elem.raw.as_ptr()) };
        Ok(NonNull::new(parent).map(|raw| SpecBody {
            raw,
            spec_id: self.spec_id,
            generation: self.lookup_generation(raw.as_ptr() as usize),
        }))
    }

    pub fn element_id(&self, elem: SpecElement) -> Result<Option<usize>> {
        self.check_elem(elem)?;
        // SAFETY: `elem` is validated live in `self`.
        let id = unsafe { ffi::mj_shim_elem_id(elem.raw.as_ptr()) };
        Ok(usize::try_from(id).ok())
    }

    pub fn element_name(&self, elem: SpecElement) -> Result<String> {
        self.check_elem(elem)?;
        // SAFETY: `elem` is validated live in `self`.
        Ok(
            c_ptr_to_opt_string(unsafe { ffi::mj_shim_elem_name(elem.raw.as_ptr()) })
                .unwrap_or_default(),
        )
    }

    pub fn set_element_name(&mut self, elem: SpecElement, name: &str) -> Result<()> {
        self.check_elem(elem)?;
        let c = CString::new(name).context("element name contains NUL")?;
        // SAFETY: `elem` is validated live in `self` and `c` is NUL-terminated.
        let rc = unsafe { ffi::mj_shim_elem_set_name(elem.raw.as_ptr(), c.as_ptr()) };
        ensure!(rc == 0, "mjs_setName('{name}') failed with code {rc}");
        Ok(())
    }

    pub fn delete_element(&mut self, elem: SpecElement) -> Result<()> {
        self.check_elem(elem)?;
        ensure!(
            self.world_elem != Some(elem.raw),
            "Cannot delete the immortal world body element"
        );
        // SAFETY: `elem` is validated live in `self`; refreshing `live_handles` immediately
        // removes `elem` and any recursively deleted descendants while keeping unrelated handles live.
        let rc = unsafe { ffi::mj_shim_spec_delete_elem(self.raw.as_ptr(), elem.raw.as_ptr()) };
        ensure!(rc == 0, "mjs_delete failed with code {rc}");
        self.sync_live_handles();
        Ok(())
    }

    /// Attach a child `MjSpec` to a frame inside `self`, propagating its VFS assets as well.
    pub fn attach_spec(
        &mut self,
        frame: SpecFrame,
        child: &MjSpec,
        prefix: &str,
        suffix: &str,
    ) -> Result<SpecElement> {
        self.check_frame(frame)?;
        let c_pre = CString::new(prefix).context("attach prefix contains NUL")?;
        let c_suf = CString::new(suffix).context("attach suffix contains NUL")?;
        // SAFETY: `frame` belongs to `self` and `child.raw` is a valid `mjSpec*`.
        let attached = unsafe {
            ffi::mj_shim_spec_attach_to_frame(
                frame.raw.as_ptr(),
                child.raw.as_ptr(),
                c_pre.as_ptr(),
                c_suf.as_ptr(),
            )
        };
        let raw = NonNull::new(attached).context("mjs_attach(frame, child_spec) failed")?;
        for (k, v) in &child.assets {
            self.assets.entry(k.clone()).or_insert_with(|| v.clone());
        }
        self.sync_live_handles();
        Ok(self.make_elem(raw))
    }

    // --- Element Creation ---

    pub fn add_frame(
        &mut self,
        body: SpecBody,
        parent_frame: Option<SpecFrame>,
    ) -> Result<SpecFrame> {
        self.check_body(body)?;
        let pf = match parent_frame {
            Some(f) => {
                self.check_frame(f)?;
                f.raw.as_ptr()
            }
            None => std::ptr::null_mut(),
        };
        // SAFETY: `body` and optional `pf` are validated live in `self`.
        let raw = NonNull::new(unsafe { ffi::mj_shim_body_add_frame(body.raw.as_ptr(), pf) })
            .context("mjs_addFrame failed")?;
        // SAFETY: `raw` is a freshly created frame inside `self`.
        let elem_ptr = unsafe { ffi::mj_shim_frame_element(raw.as_ptr()) };
        let generation = self.register_new_pair(raw.as_ptr() as usize, elem_ptr);
        Ok(SpecFrame {
            raw,
            spec_id: self.spec_id,
            generation,
        })
    }

    impl_body_child_adders! {
        add_body, SpecBody, mj_shim_body_add_body, mj_shim_body_element, "mjs_addBody failed";
        add_geom, SpecGeom, mj_shim_body_add_geom, mj_shim_geom_element, "mjs_addGeom failed";
        add_joint, SpecJoint, mj_shim_body_add_joint, mj_shim_joint_element, "mjs_addJoint failed";
        add_camera, SpecCamera, mj_shim_body_add_camera, mj_shim_camera_element, "mjs_addCamera failed";
    }

    pub fn add_actuator(&mut self) -> Result<SpecActuator> {
        // SAFETY: `self.raw` is valid.
        let raw = NonNull::new(unsafe { ffi::mj_shim_spec_add_actuator(self.raw.as_ptr()) })
            .context("mjs_addActuator failed")?;
        // SAFETY: `raw` is freshly created in `self`.
        let elem_ptr = unsafe { ffi::mj_shim_actuator_element(raw.as_ptr()) };
        let generation = self.register_new_pair(raw.as_ptr() as usize, elem_ptr);
        Ok(SpecActuator {
            raw,
            spec_id: self.spec_id,
            generation,
        })
    }

    pub fn set_actuator_to_motor(&mut self, act: SpecActuator) -> Result<()> {
        self.check_actuator(act)?;
        // SAFETY: `act` is validated live in `self`.
        let err = unsafe { ffi::mj_shim_actuator_set_to_motor(act.raw.as_ptr()) };
        if let Some(msg) = c_ptr_to_opt_string(err)
            && !msg.is_empty()
        {
            bail!("mjs_setToMotor failed: {msg}");
        }
        Ok(())
    }

    pub fn add_equality(&mut self) -> Result<SpecEquality> {
        // SAFETY: `self.raw` is valid.
        let raw = NonNull::new(unsafe { ffi::mj_shim_spec_add_equality(self.raw.as_ptr()) })
            .context("mjs_addEquality failed")?;
        // SAFETY: `raw` is freshly created in `self`.
        let elem_ptr = unsafe { ffi::mj_shim_equality_element(raw.as_ptr()) };
        let generation = self.register_new_pair(raw.as_ptr() as usize, elem_ptr);
        Ok(SpecEquality {
            raw,
            spec_id: self.spec_id,
            generation,
        })
    }

    pub fn add_exclude(&mut self, body1: &str, body2: &str) -> Result<SpecExclude> {
        let c1 = CString::new(body1).context("exclude body1 contains NUL")?;
        let c2 = CString::new(body2).context("exclude body2 contains NUL")?;
        // SAFETY: `self.raw`, `c1`, and `c2` are valid.
        let raw = NonNull::new(unsafe { ffi::mj_shim_spec_add_exclude(self.raw.as_ptr()) })
            .context("mjs_addExclude failed")?;
        // SAFETY: `raw` is freshly created in `self`.
        unsafe { ffi::mj_shim_exclude_set_bodies(raw.as_ptr(), c1.as_ptr(), c2.as_ptr()) };
        // SAFETY: `raw` is freshly created in `self`.
        let elem_ptr = unsafe { ffi::mj_shim_exclude_element(raw.as_ptr()) };
        let generation = self.register_new_pair(raw.as_ptr() as usize, elem_ptr);
        Ok(SpecExclude {
            raw,
            spec_id: self.spec_id,
            generation,
        })
    }

    // --- Typed Attribute Getters / Setters ---

    impl_pod_attrs! {
        SpecBody, MjSpecBodyAttrs, check_body, body_attrs, set_body_attrs, mj_shim_body_get_attrs, mj_shim_body_set_attrs;
        SpecFrame, MjSpecFrameAttrs, check_frame, frame_attrs, set_frame_attrs, mj_shim_frame_get_attrs, mj_shim_frame_set_attrs;
        SpecGeom, MjSpecGeomAttrs, check_geom, geom_attrs, set_geom_attrs, mj_shim_geom_get_attrs, mj_shim_geom_set_attrs;
        SpecJoint, MjSpecJointAttrs, check_joint, joint_attrs, set_joint_attrs, mj_shim_joint_get_attrs, mj_shim_joint_set_attrs;
        SpecCamera, MjSpecCameraAttrs, check_camera, camera_attrs, set_camera_attrs, mj_shim_camera_get_attrs, mj_shim_camera_set_attrs;
        SpecActuator, MjSpecActuatorAttrs, check_actuator, actuator_attrs, set_actuator_attrs, mj_shim_actuator_get_attrs, mj_shim_actuator_set_attrs;
        SpecEquality, MjSpecEqualityAttrs, check_equality, equality_attrs, set_equality_attrs, mj_shim_equality_get_attrs, mj_shim_equality_set_attrs;
    }

    pub fn geom_material(&self, g: SpecGeom) -> Result<Option<String>> {
        self.check_geom(g)?;
        // SAFETY: `g` is validated live in `self`.
        Ok(c_ptr_to_opt_string(unsafe {
            ffi::mj_shim_geom_get_material(g.raw.as_ptr())
        }))
    }

    pub fn set_geom_material(&mut self, g: SpecGeom, material: &str) -> Result<()> {
        self.check_geom(g)?;
        let c = CString::new(material).context("material name contains NUL")?;
        // SAFETY: `g` is validated live in `self` and `c` is NUL-terminated.
        unsafe { ffi::mj_shim_geom_set_material(g.raw.as_ptr(), c.as_ptr()) };
        Ok(())
    }

    pub fn set_geom_meshname(&mut self, g: SpecGeom, mesh: &str) -> Result<()> {
        self.check_geom(g)?;
        let c = CString::new(mesh).context("mesh name contains NUL")?;
        // SAFETY: `g` is validated live in `self` and `c` is NUL-terminated.
        unsafe { ffi::mj_shim_geom_set_meshname(g.raw.as_ptr(), c.as_ptr()) };
        Ok(())
    }

    pub fn set_camera_targetbody(&mut self, c: SpecCamera, body: &str) -> Result<()> {
        self.check_camera(c)?;
        let s = CString::new(body).context("targetbody contains NUL")?;
        // SAFETY: `c` is validated live in `self` and `s` is NUL-terminated.
        unsafe { ffi::mj_shim_camera_set_targetbody(c.raw.as_ptr(), s.as_ptr()) };
        Ok(())
    }

    pub fn actuator_target(&self, a: SpecActuator) -> Result<Option<String>> {
        self.check_actuator(a)?;
        // SAFETY: `a` is validated live in `self`.
        Ok(c_ptr_to_opt_string(unsafe {
            ffi::mj_shim_actuator_get_target(a.raw.as_ptr())
        }))
    }

    pub fn set_actuator_target(&mut self, a: SpecActuator, target: &str) -> Result<()> {
        self.check_actuator(a)?;
        let c = CString::new(target).context("actuator target contains NUL")?;
        // SAFETY: `a` is validated live in `self` and `c` is NUL-terminated.
        unsafe { ffi::mj_shim_actuator_set_target(a.raw.as_ptr(), c.as_ptr()) };
        Ok(())
    }

    pub fn set_equality_names(
        &mut self,
        e: SpecEquality,
        name1: Option<&str>,
        name2: Option<&str>,
    ) -> Result<()> {
        self.check_equality(e)?;
        let c1 = name1
            .map(CString::new)
            .transpose()
            .context("equality name1 contains NUL")?;
        let c2 = name2
            .map(CString::new)
            .transpose()
            .context("equality name2 contains NUL")?;
        let p1 = c1.as_ref().map_or(std::ptr::null(), |s| s.as_ptr());
        let p2 = c2.as_ref().map_or(std::ptr::null(), |s| s.as_ptr());
        // SAFETY: `e` is validated live in `self`; `p1`/`p2` are null or valid NUL-terminated strings.
        unsafe { ffi::mj_shim_equality_set_names(e.raw.as_ptr(), p1, p2) };
        Ok(())
    }
}

impl Drop for MjSpec {
    fn drop(&mut self) {
        // SAFETY: `self.raw` was created by `mj_makeSpec`/`mj_parseXML*`/`mj_copySpec` and freed once.
        unsafe { ffi::mj_shim_spec_delete(self.raw.as_ptr()) };
    }
}

fn build_vfs_if_nonempty(
    runtime: &MujocoRuntime,
    assets: &BTreeMap<String, Vec<u8>>,
) -> Result<Option<MjVfs>> {
    if assets.is_empty() {
        return Ok(None);
    }
    let mut vfs = MjVfs::new(runtime)?;
    for (name, bytes) in assets {
        vfs.add_buffer(name, bytes)?;
    }
    Ok(Some(vfs))
}

fn c_ptr_to_opt_string(ptr: *const c_char) -> Option<String> {
    if ptr.is_null() {
        None
    } else {
        // SAFETY: Non-null NUL-terminated C string returned from MuJoCo `mjs_getString`.
        Some(
            unsafe { CStr::from_ptr(ptr) }
                .to_string_lossy()
                .into_owned(),
        )
    }
}
