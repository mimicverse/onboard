// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! MuJoCo 4.0.1 C enum constants and array dimension constants.

pub const REQUIRED_MUJOCO_VERSION: &str = "4.0.1";
pub const MJ_NEQDATA: usize = 12;
pub const MJ_NREF: usize = 2;
pub const MJ_NIMP: usize = 5;
pub const MJ_NPOLY: usize = 2;
pub const MJ_NTEXROLE: usize = 10;

/// MuJoCo object types (`mjtObj`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum ObjType {
    Unknown = 0,
    Body = 1,
    XBody = 2,
    Joint = 3,
    Dof = 4,
    Geom = 5,
    Site = 6,
    Camera = 7,
    Light = 8,
    Flex = 9,
    Mesh = 10,
    Skin = 11,
    HField = 12,
    Texture = 13,
    Material = 14,
    Pair = 15,
    Exclude = 16,
    Equality = 17,
    Tendon = 18,
    Actuator = 19,
    Sensor = 20,
    Numeric = 21,
    Text = 22,
    Tuple = 23,
    Key = 24,
    Plugin = 25,
    Frame = 100,
    Default = 101,
    Model = 102,
}

/// MuJoCo joint types (`mjtJoint`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum JointType {
    Free = 0,
    Ball = 1,
    Slide = 2,
    Hinge = 3,
}

impl JointType {
    pub fn from_raw(v: i32) -> Option<Self> {
        match v {
            0 => Some(Self::Free),
            1 => Some(Self::Ball),
            2 => Some(Self::Slide),
            3 => Some(Self::Hinge),
            _ => None,
        }
    }
}

/// MuJoCo geom types (`mjtGeom`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum GeomType {
    Plane = 0,
    HField = 1,
    Sphere = 2,
    Capsule = 3,
    Ellipsoid = 4,
    Cylinder = 5,
    Box = 6,
    Mesh = 7,
    Sdf = 8,
}

impl GeomType {
    pub fn from_raw(v: i32) -> Option<Self> {
        match v {
            0 => Some(Self::Plane),
            1 => Some(Self::HField),
            2 => Some(Self::Sphere),
            3 => Some(Self::Capsule),
            4 => Some(Self::Ellipsoid),
            5 => Some(Self::Cylinder),
            6 => Some(Self::Box),
            7 => Some(Self::Mesh),
            8 => Some(Self::Sdf),
            _ => None,
        }
    }

    pub fn scene_name(self) -> Option<&'static str> {
        match self {
            Self::Plane => Some("plane"),
            Self::HField => Some("hfield"),
            Self::Sphere => Some("sphere"),
            Self::Capsule => Some("capsule"),
            Self::Ellipsoid => Some("ellipsoid"),
            Self::Cylinder => Some("cylinder"),
            Self::Box => Some("box"),
            Self::Mesh => Some("mesh"),
            Self::Sdf => None,
        }
    }
}

/// MuJoCo actuator transmission types (`mjtTrn`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum TrnType {
    Joint = 0,
    JointInParent = 1,
    SliderCrank = 2,
    Tendon = 3,
    Site = 4,
    Body = 5,
    So3 = 6,
    Undefined = 1000,
}

/// MuJoCo equality constraint types (`mjtEq`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum EqType {
    Connect = 0,
    Weld = 1,
    Joint = 2,
    Tendon = 3,
    Flex = 4,
    FlexVert = 5,
    FlexStrain = 6,
    Distance = 7,
}

/// MuJoCo integrator modes (`mjtIntegrator`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum Integrator {
    Euler = 0,
    Rk4 = 1,
    Implicit = 2,
    ImplicitFast = 3,
    Discrete = 4,
}

/// MuJoCo disable bitflags (`mjtDisableBit`).
pub mod disable_bit {
    pub const CONSTRAINT: i32 = 1 << 0;
    pub const EQUALITY: i32 = 1 << 1;
    pub const FRICTIONLOSS: i32 = 1 << 2;
    pub const LIMIT: i32 = 1 << 3;
    pub const CONTACT: i32 = 1 << 4;
    pub const SPRING: i32 = 1 << 5;
    pub const DAMPER: i32 = 1 << 6;
    pub const GRAVITY: i32 = 1 << 7;
    pub const CLAMPCTRL: i32 = 1 << 8;
    pub const WARMSTART: i32 = 1 << 9;
    pub const FILTERPARENT: i32 = 1 << 10;
    pub const ACTUATION: i32 = 1 << 11;
    pub const REFSAFE: i32 = 1 << 12;
    pub const SENSOR: i32 = 1 << 13;
    pub const MIDPHASE: i32 = 1 << 14;
    pub const EULERDAMP: i32 = 1 << 15;
    pub const AUTORESET: i32 = 1 << 16;
    pub const NATIVECCD: i32 = 1 << 17;
    pub const ISLAND: i32 = 1 << 18;
    pub const MULTICCD: i32 = 1 << 19;
}

/// MuJoCo limit specification enum (`mjtLimited`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum Limited {
    False = 0,
    True = 1,
    Auto = 2,
}

/// MuJoCo alternative orientation specifier (`mjtOrientation`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum Orientation {
    Quat = 0,
    AxisAngle = 1,
    XyAxes = 2,
    ZAxis = 3,
    Euler = 4,
}

/// MuJoCo constraint types (`mjtConstraint`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum ConstraintType {
    Equality = 0,
    FrictionDof = 1,
    FrictionTendon = 2,
    LimitJoint = 3,
    LimitTendon = 4,
    ContactFrictionless = 5,
    ContactPyramidal = 6,
    ContactElliptic = 7,
}

/// MuJoCo runtime warning categories (`mjtWarning`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum WarningType {
    Inertia = 0,
    ContactFull = 1,
    CnstrFull = 2,
    BadQpos = 3,
    BadQvel = 4,
    BadQacc = 5,
    BadCtrl = 6,
}

/// MuJoCo texture types (`mjtTexture`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum TextureType {
    Tex2D = 0,
    Cube = 1,
    Skybox = 2,
}

impl TextureType {
    pub fn from_raw(v: i32) -> Option<Self> {
        match v {
            0 => Some(Self::Tex2D),
            1 => Some(Self::Cube),
            2 => Some(Self::Skybox),
            _ => None,
        }
    }

    pub fn scene_name(self) -> &'static str {
        match self {
            Self::Tex2D => "2d",
            Self::Cube => "cube",
            Self::Skybox => "skybox",
        }
    }
}

/// MuJoCo texture roles (`mjtTextureRole`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum TextureRole {
    User = 0,
    Rgb = 1,
    Occlusion = 2,
    Roughness = 3,
    Metallic = 4,
    Normal = 5,
    Opacity = 6,
    Emissive = 7,
    Rgba = 8,
    Orm = 9,
}

/// MuJoCo texture color spaces (`mjtColorSpace`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum ColorSpace {
    Auto = 0,
    Linear = 1,
    Srgb = 2,
}

impl ColorSpace {
    pub fn from_raw(v: i32) -> Option<Self> {
        match v {
            0 => Some(Self::Auto),
            1 => Some(Self::Linear),
            2 => Some(Self::Srgb),
            _ => None,
        }
    }

    pub fn scene_name(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Linear => "linear",
            Self::Srgb => "srgb",
        }
    }
}

/// MuJoCo light types (`mjtLightType`).
#[repr(i32)]
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum LightType {
    Spot = 0,
    Directional = 1,
    Point = 2,
    Image = 3,
}

impl LightType {
    pub fn from_raw(v: i32) -> Option<Self> {
        match v {
            0 => Some(Self::Spot),
            1 => Some(Self::Directional),
            2 => Some(Self::Point),
            3 => Some(Self::Image),
            _ => None,
        }
    }

    pub fn scene_name(self) -> Option<&'static str> {
        match self {
            Self::Spot => Some("spot"),
            Self::Directional => Some("directional"),
            Self::Point => Some("point"),
            Self::Image => None,
        }
    }
}
