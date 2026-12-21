// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Strictly allowlisted robot CAD description (`robot-preview.json`, URDF, and visual STL meshes).
//!
//! Serves `/api/media/robot/manifest` and `/api/media/robot/<relpath>` directly from the board's
//! authoritative description package with canonical path confinement (zero hardcoded robot geometry).

use std::{
    collections::{BTreeMap, BTreeSet},
    fmt,
    fs::{self, File},
    path::{Component, Path, PathBuf},
};

use anyhow::{Context, Result, ensure};
use bytes::Bytes;
use serde::{
    Deserialize, Deserializer, Serialize,
    de::{self, MapAccess, Visitor},
};

use super::urdf::{CameraMountExtrinsics, ParsedUrdfSummary, parse_urdf_kinematics};

const MAX_ROBOT_PREVIEW_ASSET_BYTES: usize = 32 * 1024 * 1024;
const VALID_TACTILE_FACES: [&str; 6] = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"];

const fn default_tactile_padding_ratio() -> f64 {
    0.12
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RobotPreviewManifest {
    pub urdf: String,
    pub meshes: Vec<String>,
    pub binding: String,
    #[serde(deserialize_with = "deserialize_joint_map")]
    pub joints: BTreeMap<String, RobotPreviewJoint>,
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub gimbal_joints: BTreeSet<String>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub gimbal_axes: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tactile_mounts: Vec<TactileMountSpec>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub camera_mount: Option<CameraMountSpec>,
}

/// Optional authoritative camera mount declaration in `robot-preview.json`.
/// Takes precedence over URDF fixed-joint fallback discovery when declared.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CameraMountSpec {
    pub joint_name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent_link: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub child_link: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub xyz: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rpy: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optical_frame: Option<String>,
}

fn resolve_manifest_camera_mount(
    spec: &CameraMountSpec,
    parsed_urdf: &ParsedUrdfSummary,
) -> Result<CameraMountExtrinsics> {
    let jname = spec.joint_name.trim();
    ensure!(
        !jname.is_empty() && jname == spec.joint_name,
        "invalid camera_mount joint_name {:?}",
        spec.joint_name
    );
    if let Some(frame) = spec.optical_frame.as_deref() {
        ensure!(
            !frame.trim().is_empty() && frame.trim() == frame,
            "invalid camera_mount optical_frame {:?}",
            frame
        );
    }
    if let Some(xyz) = spec.xyz {
        ensure!(
            xyz.iter().all(|v| v.is_finite()),
            "camera_mount xyz must be finite"
        );
    }
    if let Some(rpy) = spec.rpy {
        ensure!(
            rpy.iter().all(|v| v.is_finite()),
            "camera_mount rpy must be finite"
        );
    }
    let urdf_joint = parsed_urdf.joints.get(jname);
    let parent_link = spec
        .parent_link
        .clone()
        .or_else(|| urdf_joint.map(|j| j.parent_link.clone()))
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| {
            anyhow::anyhow!("camera_mount '{jname}' missing parent_link and not found in URDF")
        })?;
    let child_link = spec
        .child_link
        .clone()
        .or_else(|| urdf_joint.map(|j| j.child_link.clone()))
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| {
            anyhow::anyhow!("camera_mount '{jname}' missing child_link and not found in URDF")
        })?;
    let xyz = spec
        .xyz
        .or_else(|| urdf_joint.map(|j| j.origin_xyz))
        .ok_or_else(|| {
            anyhow::anyhow!("camera_mount '{jname}' missing xyz and not found in URDF")
        })?;
    let rpy = spec
        .rpy
        .or_else(|| urdf_joint.map(|j| j.origin_rpy))
        .ok_or_else(|| {
            anyhow::anyhow!("camera_mount '{jname}' missing rpy and not found in URDF")
        })?;
    Ok(CameraMountExtrinsics {
        joint_name: jname.to_owned(),
        parent_link,
        child_link,
        xyz,
        rpy,
        optical_frame: spec.optical_frame.clone(),
    })
}

/// Authoritative SSOT placement of a physical tactile sensor onto a URDF link/visual surface.
#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TactileMountSpec {
    pub id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    pub kind: String,
    pub mount_link: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount_visual: Option<String>,
    pub mount_face: String,
    #[serde(default)]
    pub bit_offset: u8,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layout: Vec<Vec<u8>>,
    #[serde(default = "default_tactile_padding_ratio")]
    pub padding_ratio: f64,
}

fn validate_tactile_mounts(mounts: &[TactileMountSpec]) -> Result<()> {
    let mut seen_ids = BTreeSet::new();
    for mount in mounts {
        let id = mount.id.trim();
        ensure!(
            !id.is_empty() && id == mount.id && seen_ids.insert(id.to_owned()),
            "invalid or duplicate tactile_mounts id: {:?}",
            mount.id
        );
        ensure!(
            matches!(mount.kind.as_str(), "touch" | "pressure"),
            "invalid tactile_mounts kind {:?} for {id}",
            mount.kind
        );
        ensure!(
            !mount.mount_link.is_empty() && mount.mount_link.trim() == mount.mount_link,
            "invalid tactile_mounts mount_link for {id}"
        );
        if let Some(vis) = &mount.mount_visual {
            ensure!(
                !vis.is_empty() && vis.trim() == vis,
                "invalid tactile_mounts mount_visual for {id}"
            );
        }
        ensure!(
            VALID_TACTILE_FACES.contains(&mount.mount_face.as_str()),
            "invalid tactile_mounts mount_face {:?} for {id} (expected one of {:?})",
            mount.mount_face,
            VALID_TACTILE_FACES
        );
        ensure!(
            mount.padding_ratio.is_finite() && (0.0..=0.45).contains(&mount.padding_ratio),
            "invalid tactile_mounts padding_ratio {} for {id}",
            mount.padding_ratio
        );
        if mount.kind == "touch" {
            ensure!(
                !mount.layout.is_empty(),
                "touch tactile mount {id} requires non-empty row-major electrode layout"
            );
            let cols = mount.layout[0].len();
            ensure!(
                cols > 0 && mount.layout.iter().all(|row| row.len() == cols),
                "touch tactile mount {id} requires a non-empty rectangular layout"
            );
            let mut seen_bits = BTreeSet::new();
            for row in &mount.layout {
                for &electrode in row {
                    let bit = u16::from(mount.bit_offset) + u16::from(electrode);
                    ensure!(
                        bit < 32 && seen_bits.insert(bit),
                        "touch tactile mount {id} has out-of-range or duplicate bit {bit}"
                    );
                }
            }
        } else {
            ensure!(
                mount.bit_offset == 0 && mount.layout.is_empty(),
                "pressure tactile mount {id} must not specify touch bit_offset or layout"
            );
        }
    }
    Ok(())
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RobotPreviewJoint {
    pub name: String,
    pub direction: i8,
    pub offset_rad: f64,
}

fn deserialize_joint_map<'de, D: Deserializer<'de>>(
    input: D,
) -> Result<BTreeMap<String, RobotPreviewJoint>, D::Error> {
    struct JointMapVisitor;

    impl<'de> Visitor<'de> for JointMapVisitor {
        type Value = BTreeMap<String, RobotPreviewJoint>;

        fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.write_str("a map of unique feedback joints to unique URDF joints")
        }

        fn visit_map<M: MapAccess<'de>>(self, mut input: M) -> Result<Self::Value, M::Error> {
            let mut joints = BTreeMap::new();
            let mut targets = BTreeSet::new();
            while let Some((source, joint)) = input.next_entry::<String, RobotPreviewJoint>()? {
                if joints.contains_key(&source) {
                    return Err(de::Error::custom(format_args!(
                        "duplicate feedback joint {source}"
                    )));
                }
                if source.is_empty()
                    || joint.name.is_empty()
                    || !targets.insert(joint.name.clone())
                    || !matches!(joint.direction, -1 | 1)
                    || !joint.offset_rad.is_finite()
                {
                    return Err(de::Error::custom(format_args!(
                        "invalid robot preview joint mapping for {source}"
                    )));
                }
                joints.insert(source, joint);
            }
            Ok(joints)
        }
    }

    input.deserialize_map(JointMapVisitor)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RobotPreviewAssetKind {
    Urdf,
    Stl,
}

impl RobotPreviewAssetKind {
    pub const fn content_type(self) -> &'static str {
        match self {
            Self::Urdf => "application/xml; charset=utf-8",
            Self::Stl => "application/octet-stream",
        }
    }
}

/// Validated, path-confined robot description asset repository with startup-cached URDF kinematics.
pub struct RobotPreview {
    manifest: RobotPreviewManifest,
    manifest_json: Bytes,
    parsed_urdf: ParsedUrdfSummary,
    manifest_camera_mount: Option<CameraMountExtrinsics>,
    files: BTreeMap<String, (PathBuf, RobotPreviewAssetKind)>,
}

impl RobotPreview {
    pub fn open(manifest_path: &Path) -> Result<Self> {
        let canonical_manifest = manifest_path.canonicalize().with_context(|| {
            format!("resolve robot preview manifest {}", manifest_path.display())
        })?;
        ensure!(
            canonical_manifest.is_file(),
            "robot preview manifest {} is not a regular file",
            canonical_manifest.display()
        );
        let root = canonical_manifest
            .parent()
            .context("robot preview manifest has no parent directory")?
            .canonicalize()?;
        let manifest: RobotPreviewManifest =
            serde_json::from_reader(File::open(&canonical_manifest).with_context(|| {
                format!(
                    "open robot preview manifest {}",
                    canonical_manifest.display()
                )
            })?)
            .context("parse robot preview manifest")?;
        ensure!(
            !manifest.binding.trim().is_empty() && !manifest.meshes.is_empty(),
            "robot preview manifest requires non-empty binding and meshes"
        );
        if !manifest.gimbal_joints.is_empty() || !manifest.gimbal_axes.is_empty() {
            ensure!(
                !manifest.gimbal_axes.is_empty(),
                "robot preview gimbal_joints requires explicit gimbal_axes"
            );
            let mut seen_axes = BTreeSet::new();
            for (role, joint) in &manifest.gimbal_axes {
                ensure!(
                    onboard_hardware_sdk::hal_rt::GimbalAxis::from_role(role)
                        .is_some_and(|axis| axis.as_str() == role),
                    "invalid gimbal_axes role {role}"
                );
                ensure!(
                    !joint.is_empty()
                        && joint.trim() == joint
                        && seen_axes.insert(joint.clone())
                        && manifest.joints.contains_key(joint),
                    "invalid gimbal_axes joint mapping for {role}"
                );
            }
            if !manifest.gimbal_joints.is_empty() {
                ensure!(
                    seen_axes == manifest.gimbal_joints,
                    "gimbal_axes must match gimbal_joints 1-to-1"
                );
            }
        }
        validate_tactile_mounts(&manifest.tactile_mounts)?;

        let mut files = BTreeMap::new();
        for (rel, ext, kind) in
            std::iter::once((manifest.urdf.as_str(), "urdf", RobotPreviewAssetKind::Urdf)).chain(
                manifest
                    .meshes
                    .iter()
                    .map(|m| (m.as_str(), "stl", RobotPreviewAssetKind::Stl)),
            )
        {
            let rel_path = Path::new(rel);
            ensure!(
                rel_path.extension().and_then(|e| e.to_str()) == Some(ext)
                    && rel_path
                        .components()
                        .all(|c| matches!(c, Component::Normal(_)))
                    && rel.split('/').all(|p| !p.is_empty() && p != ".")
                    && rel
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b"-_./".contains(&b)),
                "invalid robot preview relative asset path: {rel}"
            );
            let canonical = root
                .join(rel_path)
                .canonicalize()
                .with_context(|| format!("resolve robot preview asset {rel}"))?;
            ensure!(
                canonical.starts_with(&root) && canonical.is_file(),
                "robot preview asset escapes root or is not a file: {rel}"
            );
            ensure!(
                files.insert(rel.to_owned(), (canonical, kind)).is_none(),
                "duplicate robot preview asset: {rel}"
            );
        }

        let urdf_path = &files
            .get(&manifest.urdf)
            .context("validated URDF path missing")?
            .0;
        let urdf_raw = fs::read(urdf_path)
            .with_context(|| format!("read robot preview URDF {}", manifest.urdf))?;
        ensure!(
            urdf_raw.len() <= MAX_ROBOT_PREVIEW_ASSET_BYTES,
            "robot preview URDF {} exceeds size limit",
            manifest.urdf
        );
        let parsed_urdf = parse_urdf_kinematics(&urdf_raw);
        let manifest_camera_mount = manifest
            .camera_mount
            .as_ref()
            .map(|spec| resolve_manifest_camera_mount(spec, &parsed_urdf))
            .transpose()?;
        let manifest_json = Bytes::from(serde_json::to_vec(&manifest)?);
        Ok(Self {
            manifest,
            manifest_json,
            parsed_urdf,
            manifest_camera_mount,
            files,
        })
    }

    pub fn manifest(&self) -> &RobotPreviewManifest {
        &self.manifest
    }

    pub fn parsed_urdf(&self) -> &ParsedUrdfSummary {
        &self.parsed_urdf
    }

    /// Resolves authoritative camera extrinsics: prefers explicit `manifest.camera_mount`,
    /// falling back to URDF fixed-joint discovery only when unconfigured.
    pub fn resolved_camera_mount(&self) -> Option<(&'static str, &CameraMountExtrinsics)> {
        if let Some(mount) = self.manifest_camera_mount.as_ref() {
            return Some(("manifest", mount));
        }
        self.parsed_urdf
            .camera_mount
            .as_ref()
            .map(|mount| ("urdf", mount))
    }

    pub fn manifest_bytes(&self) -> Bytes {
        self.manifest_json.clone()
    }

    pub fn asset_count(&self) -> usize {
        self.files.len()
    }

    pub fn read_asset(&self, relpath: &str) -> Option<(Bytes, RobotPreviewAssetKind)> {
        let (path, kind) = self.files.get(relpath)?;
        let meta = fs::metadata(path).ok()?;
        if !meta.is_file() || (meta.len() as usize) > MAX_ROBOT_PREVIEW_ASSET_BYTES {
            return None;
        }
        let data = fs::read(path).ok()?;
        Some((Bytes::from(data), *kind))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loads_valid_manifest_and_blocks_traversal() {
        let dir = tempfile::tempdir().expect("tempdir");
        fs::create_dir_all(dir.path().join("urdf")).unwrap();
        fs::create_dir_all(dir.path().join("meshes")).unwrap();
        fs::write(dir.path().join("urdf/robot.urdf"), b"<robot name=\"r\"/>").unwrap();
        fs::write(dir.path().join("meshes/part.stl"), b"mesh-bytes").unwrap();
        let manifest = dir.path().join("robot-preview.json");
        fs::write(
            &manifest,
            r#"{
              "urdf": "urdf/robot.urdf",
              "meshes": ["meshes/part.stl"],
              "binding": "test-robot",
              "joints": {
                "j0": { "name": "j0", "direction": 1, "offset_rad": 0.0 }
              }
            }"#,
        )
        .unwrap();

        let preview = RobotPreview::open(&manifest).expect("valid preview");
        assert_eq!(preview.asset_count(), 2);
        let (urdf, kind) = preview.read_asset("urdf/robot.urdf").expect("urdf");
        assert_eq!(kind, RobotPreviewAssetKind::Urdf);
        assert_eq!(&urdf[..], b"<robot name=\"r\"/>");
        assert!(preview.read_asset("../etc/passwd").is_none());

        let bad_manifest = dir.path().join("bad-preview.json");
        fs::write(
            &bad_manifest,
            r#"{
              "urdf": "../escape.urdf",
              "meshes": ["meshes/part.stl"],
              "binding": "test-robot",
              "joints": {}
            }"#,
        )
        .unwrap();
        assert!(RobotPreview::open(&bad_manifest).is_err());
    }

    #[test]
    fn validates_optional_tactile_mounts_ssot() {
        let dir = tempfile::tempdir().expect("tempdir");
        fs::create_dir_all(dir.path().join("urdf")).unwrap();
        fs::create_dir_all(dir.path().join("meshes")).unwrap();
        fs::write(dir.path().join("urdf/robot.urdf"), b"<robot name=\"r\"/>").unwrap();
        fs::write(dir.path().join("meshes/part.stl"), b"mesh-bytes").unwrap();

        let valid_path = dir.path().join("valid-tactile.json");
        fs::write(
            &valid_path,
            r#"{
              "urdf": "urdf/robot.urdf",
              "meshes": ["meshes/part.stl"],
              "binding": "test-robot",
              "joints": {},
              "tactile_mounts": [
                {
                  "id": "touch-front",
                  "label": "Chest Touch",
                  "kind": "touch",
                  "mount_link": "base_link",
                  "mount_visual": "chest_plate_vis",
                  "mount_face": "+X",
                  "bit_offset": 12,
                  "layout": [[10, 11, 0, 1], [9, 8, 3, 2], [7, 6, 5, 4]],
                  "padding_ratio": 0.08
                },
                {
                  "id": "head-pressure",
                  "label": "Head Pressure",
                  "kind": "pressure",
                  "mount_link": "head_roll_link",
                  "mount_face": "+Y",
                  "padding_ratio": 0.14
                }
              ]
            }"#,
        )
        .unwrap();
        let preview = RobotPreview::open(&valid_path).expect("valid tactile mounts");
        let parsed: RobotPreviewManifest =
            serde_json::from_slice(&preview.manifest_bytes()).expect("roundtrip manifest");
        assert_eq!(parsed.tactile_mounts.len(), 2);
        assert_eq!(parsed.tactile_mounts[0].bit_offset, 12);
        assert_eq!(parsed.tactile_mounts[1].mount_face, "+Y");

        // Invalid face name must be rejected (zero guessing).
        let bad_face = dir.path().join("bad-face.json");
        fs::write(
            &bad_face,
            r#"{
              "urdf": "urdf/robot.urdf",
              "meshes": ["meshes/part.stl"],
              "binding": "test-robot",
              "joints": {},
              "tactile_mounts": [
                {
                  "id": "bad",
                  "kind": "pressure",
                  "mount_link": "base_link",
                  "mount_face": "somewhere"
                }
              ]
            }"#,
        )
        .unwrap();
        assert!(RobotPreview::open(&bad_face).is_err());

        // Out-of-range touch bit (>= 32) must be rejected.
        let bad_bits = dir.path().join("bad-bits.json");
        fs::write(
            &bad_bits,
            r#"{
              "urdf": "urdf/robot.urdf",
              "meshes": ["meshes/part.stl"],
              "binding": "test-robot",
              "joints": {},
              "tactile_mounts": [
                {
                  "id": "bad-touch",
                  "kind": "touch",
                  "mount_link": "base_link",
                  "mount_face": "+X",
                  "bit_offset": 24,
                  "layout": [[0, 8]]
                }
              ]
            }"#,
        )
        .unwrap();
        assert!(RobotPreview::open(&bad_bits).is_err());
    }
}
