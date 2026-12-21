// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Raw C ABI declarations matching `c_shim/mj_{core,spec}_shim.c` and `egl_render_shim.c`.

use libc::{c_char, c_int, c_void};

#[repr(C)]
pub struct MjModelRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjDataRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjVfsRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjSpecRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsElementRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsBodyRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsFrameRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsGeomRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsJointRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsCameraRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsActuatorRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsEqualityRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjsExcludeRaw {
    _private: [u8; 0],
}
#[repr(C)]
pub struct MjEglRendererRaw {
    _private: [u8; 0],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjOptionPod {
    pub timestep: f64,
    pub gravity: [f64; 3],
    pub integrator: i32,
    pub iterations: i32,
    pub ls_iterations: i32,
    pub ccd_iterations: i32,
    pub disableflags: i32,
    pub enableflags: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjVisStatPod {
    pub stat_meansize: f64,
    pub stat_extent: f64,
    pub vis_scale_contactwidth: f32,
    pub vis_scale_contactheight: f32,
    pub vis_scale_forcewidth: f32,
    pub vis_map_force: f32,
    pub vis_map_fogstart: f32,
    pub vis_map_fogend: f32,
    pub vis_rgba_contactpoint: [f32; 4],
    pub vis_rgba_contactforce: [f32; 4],
    pub vis_rgba_fog: [f32; 4],
    pub vis_headlight_ambient: [f32; 3],
    pub vis_headlight_diffuse: [f32; 3],
    pub vis_headlight_specular: [f32; 3],
    pub vis_headlight_active: i32,
    pub vis_global_offwidth: i32,
    pub vis_global_offheight: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct MjModelDims {
    pub nq: i64,
    pub nv: i64,
    pub nu: i64,
    pub nactuator: i64,
    pub nout: i64,
    pub na: i64,
    pub nbody: i64,
    pub njnt: i64,
    pub ngeom: i64,
    pub nsite: i64,
    pub ncam: i64,
    pub nlight: i64,
    pub nflex: i64,
    pub nmesh: i64,
    pub nmeshvert: i64,
    pub nmeshnormal: i64,
    pub nmeshtexcoord: i64,
    pub nmeshface: i64,
    pub nskin: i64,
    pub nhfield: i64,
    pub nhfielddata: i64,
    pub ntex: i64,
    pub ntexdata: i64,
    pub nmat: i64,
    pub neq: i64,
    pub ntendon: i64,
    pub nmocap: i64,
    pub nkey: i64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct MjModelPtrs {
    pub qpos0: *mut f64,
    pub body_parentid: *mut c_int,
    pub body_rootid: *mut c_int,
    pub body_weldid: *mut c_int,
    pub body_mocapid: *mut c_int,
    pub body_jntnum: *mut c_int,
    pub body_jntadr: *mut c_int,
    pub body_dofnum: *mut c_int,
    pub body_dofadr: *mut c_int,
    pub body_geomnum: *mut c_int,
    pub body_geomadr: *mut c_int,
    pub body_pos: *mut f64,
    pub body_quat: *mut f64,
    pub body_mass: *mut f64,
    pub jnt_type: *mut c_int,
    pub jnt_qposadr: *mut c_int,
    pub jnt_dofadr: *mut c_int,
    pub jnt_bodyid: *mut c_int,
    pub jnt_limited: *mut u8,
    pub jnt_range: *mut f64,
    pub dof_frictionloss: *mut f64,
    pub dof_damping: *mut f64,
    pub dof_armature: *mut f64,
    pub dof_solref: *mut f64,
    pub dof_solimp: *mut f64,
    pub actuator_trntype: *mut c_int,
    pub actuator_trnid: *mut c_int,
    pub actuator_forcelimited: *mut u8,
    pub actuator_ctrllimited: *mut u8,
    pub actuator_forcerange: *mut f64,
    pub actuator_ctrlrange: *mut f64,
    pub actuator_gear: *mut f64,
    pub eq_type: *mut c_int,
    pub eq_obj1id: *mut c_int,
    pub eq_obj2id: *mut c_int,
    pub eq_objtype: *mut c_int,
    pub eq_active0: *mut u8,
    pub eq_data: *mut f64,
    pub geom_type: *mut c_int,
    pub geom_contype: *mut c_int,
    pub geom_conaffinity: *mut c_int,
    pub geom_condim: *mut c_int,
    pub geom_bodyid: *mut c_int,
    pub geom_dataid: *mut c_int,
    pub geom_matid: *mut c_int,
    pub geom_group: *mut c_int,
    pub geom_priority: *mut c_int,
    pub geom_size: *mut f64,
    pub geom_rbound: *mut f64,
    pub geom_pos: *mut f64,
    pub geom_quat: *mut f64,
    pub geom_friction: *mut f64,
    pub geom_rgba: *mut f32,
    pub mesh_vertadr: *mut c_int,
    pub mesh_vertnum: *mut c_int,
    pub mesh_faceadr: *mut c_int,
    pub mesh_facenum: *mut c_int,
    pub mesh_normaladr: *mut c_int,
    pub mesh_normalnum: *mut c_int,
    pub mesh_texcoordadr: *mut c_int,
    pub mesh_texcoordnum: *mut c_int,
    pub mesh_face: *mut c_int,
    pub mesh_facenormal: *mut c_int,
    pub mesh_facetexcoord: *mut c_int,
    pub mesh_vert: *mut f32,
    pub mesh_normal: *mut f32,
    pub mesh_texcoord: *mut f32,
    pub hfield_nrow: *mut c_int,
    pub hfield_ncol: *mut c_int,
    pub hfield_adr: *mut c_int,
    pub hfield_size: *mut f64,
    pub hfield_data: *mut f32,
    pub tex_type: *mut c_int,
    pub tex_colorspace: *mut c_int,
    pub tex_height: *mut c_int,
    pub tex_width: *mut c_int,
    pub tex_nchannel: *mut c_int,
    pub tex_adr: *mut i64,
    pub tex_data: *mut u8,
    pub mat_texid: *mut c_int,
    pub mat_texuniform: *mut u8,
    pub mat_texrepeat: *mut f32,
    pub mat_emission: *mut f32,
    pub mat_specular: *mut f32,
    pub mat_shininess: *mut f32,
    pub mat_reflectance: *mut f32,
    pub mat_rgba: *mut f32,
    pub light_type: *mut c_int,
    pub light_bodyid: *mut c_int,
    pub light_castshadow: *mut u8,
    pub light_pos: *mut f64,
    pub light_dir: *mut f64,
    pub light_ambient: *mut f32,
    pub light_diffuse: *mut f32,
    pub light_specular: *mut f32,
    pub cam_mode: *mut c_int,
    pub cam_bodyid: *mut c_int,
    pub cam_targetbodyid: *mut c_int,
    pub cam_projection: *mut c_int,
    pub cam_resolution: *mut c_int,
    pub cam_pos: *mut f64,
    pub cam_quat: *mut f64,
    pub cam_fovy: *mut f64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct MjDataPtrs {
    pub time: f64,
    pub ncon: i32,
    pub nefc: i32,
    pub qpos: *mut f64,
    pub qvel: *mut f64,
    pub qacc_warmstart: *mut f64,
    pub ctrl: *mut f64,
    pub qfrc_applied: *mut f64,
    pub xfrc_applied: *mut f64,
    pub eq_active: *mut u8,
    pub mocap_pos: *mut f64,
    pub mocap_quat: *mut f64,
    pub xpos: *mut f64,
    pub xquat: *mut f64,
    pub xmat: *mut f64,
    pub xipos: *mut f64,
    pub geom_xpos: *mut f64,
    pub geom_xmat: *mut f64,
    pub cam_xpos: *mut f64,
    pub cam_xmat: *mut f64,
    pub qfrc_bias: *mut f64,
    pub qfrc_actuator: *mut f64,
    pub qfrc_constraint: *mut f64,
    pub efc_type: *mut c_int,
    pub efc_id: *mut c_int,
    pub efc_force: *mut f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjContactPod {
    pub dist: f64,
    pub pos: [f64; 3],
    pub frame: [f64; 9],
    pub dim: i32,
    pub geom1: i32,
    pub geom2: i32,
    pub exclude: i32,
    pub efc_address: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjCompilerPod {
    pub autolimits: u8,
    pub degree: u8,
    pub balanceinertia: u8,
    pub fusestatic: u8,
    pub usethread: u8,
    pub strippath: u8,
    pub inertiafromgeom: i32,
    pub alignfree: i32,
    pub conflict: i32,
    pub boundmass: f64,
    pub boundinertia: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjSpecBodyAttrs {
    pub pos: [f64; 3],
    pub quat: [f64; 4],
    pub mass: f64,
    pub ipos: [f64; 3],
    pub iquat: [f64; 4],
    pub inertia: [f64; 3],
    pub gravcomp: f64,
    pub mocap: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjSpecFrameAttrs {
    pub pos: [f64; 3],
    pub quat: [f64; 4],
    pub scale: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjSpecGeomAttrs {
    pub geom_type: i32,
    pub contype: i32,
    pub conaffinity: i32,
    pub condim: i32,
    pub priority: i32,
    pub group: i32,
    pub pos: [f64; 3],
    pub quat: [f64; 4],
    pub size: [f64; 3],
    pub friction: [f64; 3],
    pub margin: f64,
    pub gap: f64,
    pub mass: f64,
    pub density: f64,
    pub rgba: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjSpecJointAttrs {
    pub jnt_type: i32,
    pub limited: i32,
    pub group: i32,
    pub pos: [f64; 3],
    pub axis: [f64; 3],
    pub ref_val: f64,
    pub stiffness: [f64; 3],
    pub springref: f64,
    pub range: [f64; 2],
    pub margin: f64,
    pub solref_limit: [f64; 2],
    pub solimp_limit: [f64; 5],
    pub armature: f64,
    pub damping: [f64; 3],
    pub frictionloss: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjSpecCameraAttrs {
    pub pos: [f64; 3],
    pub quat: [f64; 4],
    pub xyaxes: [f64; 6],
    pub fovy: f64,
    pub ipd: f64,
    pub alt_type: i32,
    pub mode: i32,
    pub proj: i32,
    pub resolution: [i32; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjSpecActuatorAttrs {
    pub trntype: i32,
    pub gaintype: i32,
    pub biastype: i32,
    pub dyntype: i32,
    pub ctrllimited: i32,
    pub forcelimited: i32,
    pub group: i32,
    pub gear: [f64; 6],
    pub ctrlrange: [f64; 2],
    pub forcerange: [f64; 2],
    pub gainprm: [f64; 10],
    pub biasprm: [f64; 10],
    pub dynprm: [f64; 10],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MjSpecEqualityAttrs {
    pub eq_type: i32,
    pub objtype: i32,
    pub active: u8,
    pub data: [f64; 12],
    pub solref: [f64; 2],
    pub solimp: [f64; 5],
}

unsafe extern "C" {
    // Core shim
    pub fn mj_shim_load(lib_path: *const c_char, err: *mut c_char, err_sz: c_int) -> c_int;
    pub fn mj_shim_version_string() -> *const c_char;
    pub fn mj_shim_vfs_new() -> *mut MjVfsRaw;
    pub fn mj_shim_vfs_add_buffer(
        vfs: *mut MjVfsRaw,
        name: *const c_char,
        data: *const c_void,
        len: c_int,
    ) -> c_int;
    pub fn mj_shim_vfs_free(vfs: *mut MjVfsRaw);
    pub fn mj_shim_load_xml(
        filename: *const c_char,
        vfs: *const MjVfsRaw,
        err: *mut c_char,
        err_sz: c_int,
    ) -> *mut MjModelRaw;
    pub fn mj_shim_load_model_file(
        filename: *const c_char,
        vfs: *const MjVfsRaw,
    ) -> *mut MjModelRaw;
    pub fn mj_shim_load_model_buffer(buf: *const c_void, sz: i64) -> *mut MjModelRaw;
    pub fn mj_shim_copy_model(src: *const MjModelRaw) -> *mut MjModelRaw;
    pub fn mj_shim_delete_model(m: *mut MjModelRaw);
    pub fn mj_shim_embed_assets(
        m: *const MjModelRaw,
        err: *mut c_char,
        err_sz: c_int,
    ) -> *mut MjModelRaw;
    pub fn mj_shim_size_model(m: *const MjModelRaw) -> i64;
    pub fn mj_shim_save_model_buffer(m: *const MjModelRaw, buf: *mut c_void, sz: i64) -> c_int;
    pub fn mj_shim_make_data(m: *const MjModelRaw) -> *mut MjDataRaw;
    pub fn mj_shim_reset_data(m: *const MjModelRaw, d: *mut MjDataRaw);
    pub fn mj_shim_delete_data(d: *mut MjDataRaw);
    pub fn mj_shim_step(m: *const MjModelRaw, d: *mut MjDataRaw);
    pub fn mj_shim_step1(m: *const MjModelRaw, d: *mut MjDataRaw);
    pub fn mj_shim_step2(m: *const MjModelRaw, d: *mut MjDataRaw);
    pub fn mj_shim_forward(m: *const MjModelRaw, d: *mut MjDataRaw);
    pub fn mj_shim_name2id(m: *const MjModelRaw, objtype: c_int, name: *const c_char) -> c_int;
    pub fn mj_shim_id2name(m: *const MjModelRaw, objtype: c_int, id: c_int) -> *const c_char;
    pub fn mj_shim_contact_force(
        m: *const MjModelRaw,
        d: *const MjDataRaw,
        id: c_int,
        out: *mut f64,
    );
    pub fn mj_shim_apply_ft(
        m: *const MjModelRaw,
        d: *mut MjDataRaw,
        force: *const f64,
        torque: *const f64,
        point: *const f64,
        body: c_int,
        qfrc_target: *mut f64,
    );
    pub fn mj_shim_quat2mat(out: *mut f64, quat: *const f64);
    pub fn mj_shim_model_dims(m: *const MjModelRaw, out: *mut MjModelDims);
    pub fn mj_shim_model_ptrs(m: *const MjModelRaw, out: *mut MjModelPtrs);
    pub fn mj_shim_model_get_opt(m: *const MjModelRaw, out: *mut MjOptionPod);
    pub fn mj_shim_model_set_opt(m: *mut MjModelRaw, opt: *const MjOptionPod);
    pub fn mj_shim_model_get_vis_stat(m: *const MjModelRaw, out: *mut MjVisStatPod);
    pub fn mj_shim_data_ptrs(d: *mut MjDataRaw, out: *mut MjDataPtrs);
    pub fn mj_shim_data_contact(d: *const MjDataRaw, idx: c_int, out: *mut MjContactPod) -> c_int;
    pub fn mj_shim_data_warning_number(d: *const MjDataRaw, warn_id: c_int) -> c_int;

    // Spec shim
    pub fn mj_shim_spec_make() -> *mut MjSpecRaw;
    pub fn mj_shim_spec_copy(s: *const MjSpecRaw) -> *mut MjSpecRaw;
    pub fn mj_shim_spec_delete(s: *mut MjSpecRaw);
    pub fn mj_shim_spec_parse_xml(
        filename: *const c_char,
        vfs: *const MjVfsRaw,
        err: *mut c_char,
        err_sz: c_int,
    ) -> *mut MjSpecRaw;
    pub fn mj_shim_spec_parse_xml_string(
        xml: *const c_char,
        vfs: *const MjVfsRaw,
        err: *mut c_char,
        err_sz: c_int,
    ) -> *mut MjSpecRaw;
    pub fn mj_shim_spec_compile(
        s: *mut MjSpecRaw,
        vfs: *const MjVfsRaw,
        err: *mut c_char,
        err_sz: c_int,
    ) -> *mut MjModelRaw;
    pub fn mj_shim_spec_get_opt(s: *const MjSpecRaw, out: *mut MjOptionPod);
    pub fn mj_shim_spec_set_opt(s: *mut MjSpecRaw, opt: *const MjOptionPod);
    pub fn mj_shim_spec_get_compiler(s: *const MjSpecRaw, out: *mut MjCompilerPod);
    pub fn mj_shim_spec_set_compiler(s: *mut MjSpecRaw, c: *const MjCompilerPod);
    pub fn mj_shim_spec_get_meshdir(s: *const MjSpecRaw) -> *const c_char;
    pub fn mj_shim_spec_set_meshdir(s: *mut MjSpecRaw, dir: *const c_char);
    pub fn mj_shim_spec_set_texturedir(s: *mut MjSpecRaw, dir: *const c_char);
    pub fn mj_shim_spec_find_body(s: *const MjSpecRaw, name: *const c_char) -> *mut MjsBodyRaw;
    pub fn mj_shim_spec_find_element(
        s: *const MjSpecRaw,
        objtype: c_int,
        name: *const c_char,
    ) -> *mut MjsElementRaw;
    pub fn mj_shim_spec_first_element(s: *const MjSpecRaw, objtype: c_int) -> *mut MjsElementRaw;
    pub fn mj_shim_spec_next_element(
        s: *const MjSpecRaw,
        elem: *const MjsElementRaw,
    ) -> *mut MjsElementRaw;
    pub fn mj_shim_body_first_child(
        body: *const MjsBodyRaw,
        objtype: c_int,
        recurse: c_int,
    ) -> *mut MjsElementRaw;
    pub fn mj_shim_body_next_child(
        body: *const MjsBodyRaw,
        child: *const MjsElementRaw,
        recurse: c_int,
    ) -> *mut MjsElementRaw;
    pub fn mj_shim_elem_parent(elem: *const MjsElementRaw) -> *mut MjsBodyRaw;
    pub fn mj_shim_elem_id(elem: *const MjsElementRaw) -> c_int;
    pub fn mj_shim_elem_name(elem: *mut MjsElementRaw) -> *const c_char;
    pub fn mj_shim_elem_set_name(elem: *mut MjsElementRaw, name: *const c_char) -> c_int;
    pub fn mj_shim_spec_delete_elem(s: *mut MjSpecRaw, elem: *mut MjsElementRaw) -> c_int;
    pub fn mj_shim_spec_attach_to_frame(
        frame: *mut MjsFrameRaw,
        child: *const MjSpecRaw,
        prefix: *const c_char,
        suffix: *const c_char,
    ) -> *mut MjsElementRaw;
    pub fn mj_shim_body_add_frame(
        body: *mut MjsBodyRaw,
        parent_frame: *mut MjsFrameRaw,
    ) -> *mut MjsFrameRaw;
    pub fn mj_shim_body_add_body(body: *mut MjsBodyRaw) -> *mut MjsBodyRaw;
    pub fn mj_shim_body_add_geom(body: *mut MjsBodyRaw) -> *mut MjsGeomRaw;
    pub fn mj_shim_body_add_joint(body: *mut MjsBodyRaw) -> *mut MjsJointRaw;
    pub fn mj_shim_body_add_camera(body: *mut MjsBodyRaw) -> *mut MjsCameraRaw;
    pub fn mj_shim_spec_add_actuator(s: *mut MjSpecRaw) -> *mut MjsActuatorRaw;
    pub fn mj_shim_actuator_set_to_motor(act: *mut MjsActuatorRaw) -> *const c_char;
    pub fn mj_shim_spec_add_equality(s: *mut MjSpecRaw) -> *mut MjsEqualityRaw;
    pub fn mj_shim_spec_add_exclude(s: *mut MjSpecRaw) -> *mut MjsExcludeRaw;
    pub fn mj_shim_as_body(e: *mut MjsElementRaw) -> *mut MjsBodyRaw;
    pub fn mj_shim_as_geom(e: *mut MjsElementRaw) -> *mut MjsGeomRaw;
    pub fn mj_shim_as_joint(e: *mut MjsElementRaw) -> *mut MjsJointRaw;
    pub fn mj_shim_as_camera(e: *mut MjsElementRaw) -> *mut MjsCameraRaw;
    pub fn mj_shim_as_actuator(e: *mut MjsElementRaw) -> *mut MjsActuatorRaw;
    pub fn mj_shim_as_equality(e: *mut MjsElementRaw) -> *mut MjsEqualityRaw;
    pub fn mj_shim_as_frame(e: *mut MjsElementRaw) -> *mut MjsFrameRaw;
    pub fn mj_shim_as_exclude(e: *mut MjsElementRaw) -> *mut MjsExcludeRaw;
    pub fn mj_shim_body_element(x: *mut MjsBodyRaw) -> *mut MjsElementRaw;
    pub fn mj_shim_geom_element(x: *mut MjsGeomRaw) -> *mut MjsElementRaw;
    pub fn mj_shim_joint_element(x: *mut MjsJointRaw) -> *mut MjsElementRaw;
    pub fn mj_shim_camera_element(x: *mut MjsCameraRaw) -> *mut MjsElementRaw;
    pub fn mj_shim_actuator_element(x: *mut MjsActuatorRaw) -> *mut MjsElementRaw;
    pub fn mj_shim_equality_element(x: *mut MjsEqualityRaw) -> *mut MjsElementRaw;
    pub fn mj_shim_frame_element(x: *mut MjsFrameRaw) -> *mut MjsElementRaw;
    pub fn mj_shim_exclude_element(x: *mut MjsExcludeRaw) -> *mut MjsElementRaw;
    pub fn mj_shim_body_get_attrs(b: *const MjsBodyRaw, out: *mut MjSpecBodyAttrs);
    pub fn mj_shim_body_set_attrs(b: *mut MjsBodyRaw, attrs: *const MjSpecBodyAttrs);
    pub fn mj_shim_frame_get_attrs(f: *const MjsFrameRaw, out: *mut MjSpecFrameAttrs);
    pub fn mj_shim_frame_set_attrs(f: *mut MjsFrameRaw, attrs: *const MjSpecFrameAttrs);
    pub fn mj_shim_geom_get_attrs(g: *const MjsGeomRaw, out: *mut MjSpecGeomAttrs);
    pub fn mj_shim_geom_set_attrs(g: *mut MjsGeomRaw, attrs: *const MjSpecGeomAttrs);
    pub fn mj_shim_geom_get_material(g: *const MjsGeomRaw) -> *const c_char;
    pub fn mj_shim_geom_set_material(g: *mut MjsGeomRaw, mat: *const c_char);
    pub fn mj_shim_geom_set_meshname(g: *mut MjsGeomRaw, mesh: *const c_char);
    pub fn mj_shim_joint_get_attrs(j: *const MjsJointRaw, out: *mut MjSpecJointAttrs);
    pub fn mj_shim_joint_set_attrs(j: *mut MjsJointRaw, attrs: *const MjSpecJointAttrs);
    pub fn mj_shim_camera_get_attrs(c: *const MjsCameraRaw, out: *mut MjSpecCameraAttrs);
    pub fn mj_shim_camera_set_attrs(c: *mut MjsCameraRaw, attrs: *const MjSpecCameraAttrs);
    pub fn mj_shim_camera_set_targetbody(c: *mut MjsCameraRaw, body: *const c_char);
    pub fn mj_shim_actuator_get_attrs(a: *const MjsActuatorRaw, out: *mut MjSpecActuatorAttrs);
    pub fn mj_shim_actuator_set_attrs(a: *mut MjsActuatorRaw, attrs: *const MjSpecActuatorAttrs);
    pub fn mj_shim_actuator_get_target(a: *const MjsActuatorRaw) -> *const c_char;
    pub fn mj_shim_actuator_set_target(a: *mut MjsActuatorRaw, target: *const c_char);
    pub fn mj_shim_equality_get_attrs(e: *const MjsEqualityRaw, out: *mut MjSpecEqualityAttrs);
    pub fn mj_shim_equality_set_attrs(e: *mut MjsEqualityRaw, attrs: *const MjSpecEqualityAttrs);
    pub fn mj_shim_equality_set_names(
        e: *mut MjsEqualityRaw,
        name1: *const c_char,
        name2: *const c_char,
    );
    pub fn mj_shim_exclude_set_bodies(
        x: *mut MjsExcludeRaw,
        body1: *const c_char,
        body2: *const c_char,
    );

    // EGL offscreen render shim
    pub fn mj_shim_egl_create(
        m: *const MjModelRaw,
        width: c_int,
        height: c_int,
        camera_name: *const c_char,
        err: *mut c_char,
        err_sz: c_int,
    ) -> *mut MjEglRendererRaw;
    pub fn mj_shim_egl_render_rgb24(
        r: *mut MjEglRendererRaw,
        m: *const MjModelRaw,
        d: *mut MjDataRaw,
        out_rgb24: *mut u8,
        out_len: usize,
        err: *mut c_char,
        err_sz: c_int,
    ) -> c_int;
    pub fn mj_shim_egl_destroy(r: *mut MjEglRendererRaw);
}
