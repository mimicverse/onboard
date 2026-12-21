// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Typed generational handles and object-type registry helpers for [`crate::spec::MjSpec`].

use std::ptr::NonNull;

use crate::{
    constants::ObjType,
    ffi::{
        self, MjsActuatorRaw, MjsBodyRaw, MjsCameraRaw, MjsElementRaw, MjsEqualityRaw,
        MjsExcludeRaw, MjsFrameRaw, MjsGeomRaw, MjsJointRaw,
    },
};

pub(crate) const SPEC_OBJ_TYPES: &[ObjType] = &[
    ObjType::Body,
    ObjType::Joint,
    ObjType::Geom,
    ObjType::Site,
    ObjType::Camera,
    ObjType::Light,
    ObjType::Flex,
    ObjType::Mesh,
    ObjType::Skin,
    ObjType::HField,
    ObjType::Texture,
    ObjType::Material,
    ObjType::Pair,
    ObjType::Exclude,
    ObjType::Equality,
    ObjType::Tendon,
    ObjType::Actuator,
    ObjType::Sensor,
    ObjType::Numeric,
    ObjType::Text,
    ObjType::Tuple,
    ObjType::Key,
    ObjType::Plugin,
    ObjType::Frame,
    ObjType::Default,
];

macro_rules! define_spec_handle {
    ($name:ident, $raw:ty) => {
        #[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
        pub struct $name {
            pub(crate) raw: NonNull<$raw>,
            pub(crate) spec_id: u64,
            pub(crate) generation: u64,
        }
    };
}

define_spec_handle!(SpecElement, MjsElementRaw);
define_spec_handle!(SpecBody, MjsBodyRaw);
define_spec_handle!(SpecFrame, MjsFrameRaw);
define_spec_handle!(SpecGeom, MjsGeomRaw);
define_spec_handle!(SpecJoint, MjsJointRaw);
define_spec_handle!(SpecCamera, MjsCameraRaw);
define_spec_handle!(SpecActuator, MjsActuatorRaw);
define_spec_handle!(SpecEquality, MjsEqualityRaw);
define_spec_handle!(SpecExclude, MjsExcludeRaw);

pub(crate) fn typed_ptr_for_elem(obj_type: ObjType, elem: *mut MjsElementRaw) -> Option<usize> {
    // SAFETY: `elem` is a live `mjsElement*` returned by `mjs_firstElement`/`mjs_nextElement`
    // for `obj_type`.
    let ptr: usize = unsafe {
        match obj_type {
            ObjType::Body => ffi::mj_shim_as_body(elem) as usize,
            ObjType::Geom => ffi::mj_shim_as_geom(elem) as usize,
            ObjType::Joint => ffi::mj_shim_as_joint(elem) as usize,
            ObjType::Camera => ffi::mj_shim_as_camera(elem) as usize,
            ObjType::Equality => ffi::mj_shim_as_equality(elem) as usize,
            ObjType::Actuator => ffi::mj_shim_as_actuator(elem) as usize,
            ObjType::Frame => ffi::mj_shim_as_frame(elem) as usize,
            ObjType::Exclude => ffi::mj_shim_as_exclude(elem) as usize,
            _ => 0,
        }
    };
    (ptr != 0).then_some(ptr)
}
