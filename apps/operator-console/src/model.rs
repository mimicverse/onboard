// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::{BTreeMap, BTreeSet},
    fmt,
    fs::File,
    io,
    os::{
        fd::{FromRawFd, OwnedFd},
        unix::net::UnixDatagram,
    },
    path::{Component, Path, PathBuf},
    time::Instant,
};

use anyhow::{Context, Result, ensure};
use onboard_robot_control_sdk::ManagementReport;
use serde::{
    Deserialize, Deserializer, Serialize,
    de::{self, MapAccess, Visitor},
};

pub type PoseSocketId = (u64, u64, i64, i64);
pub type PoseSample = (serde_json::Value, Option<PoseSocketId>);

pub struct Model {
    manifest: Manifest,
    pose_socket: Option<PathBuf>,
    files: BTreeMap<String, PathBuf>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Manifest {
    urdf: String,
    meshes: Vec<String>,
    binding: String,
    #[serde(deserialize_with = "joint_map")]
    joints: BTreeMap<String, Joint>,
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    gimbal_joints: BTreeSet<String>,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Joint {
    name: String,
    direction: i8,
    offset_rad: f64,
}

fn joint_map<'de, D: Deserializer<'de>>(input: D) -> Result<BTreeMap<String, Joint>, D::Error> {
    struct JointMap;

    impl<'de> Visitor<'de> for JointMap {
        type Value = BTreeMap<String, Joint>;

        fn expecting(&self, format: &mut fmt::Formatter<'_>) -> fmt::Result {
            format.write_str("a map with unique feedback joints and model joints")
        }

        fn visit_map<M: MapAccess<'de>>(self, mut input: M) -> Result<Self::Value, M::Error> {
            let mut joints = BTreeMap::new();
            let mut targets = BTreeSet::new();
            while let Some((source, joint)) = input.next_entry::<String, Joint>()? {
                if joints.contains_key(&source) {
                    return Err(de::Error::custom(format_args!(
                        "Duplicate feedback joint {source}"
                    )));
                }
                if source.is_empty()
                    || joint.name.is_empty()
                    || !targets.insert(joint.name.clone())
                    || !matches!(joint.direction, -1 | 1)
                    || !joint.offset_rad.is_finite()
                {
                    return Err(de::Error::custom(format_args!(
                        "Invalid robot preview joint mapping for {source}"
                    )));
                }
                joints.insert(source, joint);
            }
            Ok(joints)
        }
    }

    input.deserialize_map(JointMap)
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Pose<'a> {
    binding: &'a str,
    sampled_at_ns: u64,
    root_position_m: [f64; 3],
    root_orientation_wxyz: [f64; 4],
    joint_positions_rad: BTreeMap<&'a str, f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    angular_velocity_rad_s: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    projected_gravity: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ground_contacts_m: Option<Vec<[f64; 3]>>,
}

impl Model {
    pub fn open(manifest: &Path, pose_socket: Option<&Path>) -> Result<Self> {
        let manifest = crate::args::resolve_file_asset_path(manifest, "Robot preview manifest")?;
        Self::open_canonical(manifest, pose_socket)
    }

    #[cfg(test)]
    fn open_in(base: &Path, manifest: &Path, pose_socket: Option<&Path>) -> Result<Self> {
        let manifest =
            crate::args::resolve_file_asset_path_in(base, manifest, "Robot preview manifest")?;
        Self::open_canonical(manifest, pose_socket)
    }

    fn open_canonical(manifest: PathBuf, pose_socket: Option<&Path>) -> Result<Self> {
        let root = manifest
            .parent()
            .context("Robot preview manifest has no asset directory")?;
        let model: Manifest = serde_json::from_reader(File::open(&manifest)?)
            .context("Read installed robot preview manifest")?;
        ensure!(
            !model.binding.is_empty() && !model.meshes.is_empty(),
            "Robot preview requires a binding and meshes"
        );
        let mut files = BTreeMap::new();
        for (name, extension) in std::iter::once((&model.urdf, "urdf"))
            .chain(model.meshes.iter().map(|mesh| (mesh, "stl")))
        {
            let path = Path::new(name);
            ensure!(
                path.extension().and_then(|ext| ext.to_str()) == Some(extension)
                    && path
                        .components()
                        .all(|part| matches!(part, Component::Normal(_)))
                    && name.split('/').all(|part| !part.is_empty() && part != ".")
                    && name
                        .bytes()
                        .all(|ch| ch.is_ascii_alphanumeric() || b"-_./".contains(&ch)),
                "Invalid robot preview asset path"
            );
            let file = root.join(path).canonicalize()?;
            ensure!(
                file.starts_with(root) && file.is_file(),
                "Robot preview asset is outside its root or is not a file"
            );
            ensure!(
                files.insert(name.clone(), file).is_none(),
                "Duplicate robot preview asset"
            );
        }
        Ok(Self {
            manifest: model,
            pose_socket: pose_socket.map(Path::to_owned),
            files,
        })
    }

    fn read_snapshot(path: &Path, request: u8, deadline: Instant) -> Result<Vec<u8>> {
        // A nonblocking Unix connect also bounds the wait for a full listener backlog.
        // SAFETY: socket takes integer arguments and returns a new descriptor on success.
        let fd = unsafe {
            libc::socket(
                libc::AF_UNIX,
                libc::SOCK_SEQPACKET | libc::SOCK_NONBLOCK | libc::SOCK_CLOEXEC,
                0,
            )
        };
        if fd < 0 {
            return Err(io::Error::last_os_error().into());
        }
        // SAFETY: the successful socket call gave us sole ownership of this descriptor.
        let socket = UnixDatagram::from(unsafe { OwnedFd::from_raw_fd(fd) });
        socket.connect(path)?;
        socket.set_nonblocking(false)?;
        let remaining = || {
            deadline
                .checked_duration_since(Instant::now())
                .filter(|left| !left.is_zero())
                .context("Robot pose deadline elapsed")
        };
        socket.set_write_timeout(Some(remaining()?))?;
        ensure!(
            socket.send(&[request])? == 1,
            "Incomplete simulation snapshot request"
        );
        socket.set_read_timeout(Some(remaining()?))?;
        const LIMIT: usize = 64 * 1024;
        let mut bytes = vec![0; LIMIT + 1];
        let size = socket.recv(&mut bytes)?;
        ensure!(
            (1..=LIMIT).contains(&size),
            "Missing or oversized simulation snapshot"
        );
        bytes.truncate(size);
        Ok(bytes)
    }

    pub(super) fn names_previous_world(&self, original: &str) -> bool {
        !original.trim().is_empty() && original != self.manifest.binding
    }

    fn simulation_status(&self, deadline: Instant) -> Option<ManagementReport> {
        // Read the paired snapshot socket. The supervisor's management socket
        // also handles control requests and remains separate.
        let packet = Self::read_snapshot(self.pose_socket.as_deref()?, 3, deadline).ok()?;
        let report: ManagementReport = serde_json::from_slice(&packet).ok()?;
        (report.binding == self.manifest.binding).then_some(report)
    }

    pub(super) fn simulation_ready(&self, deadline: Instant) -> bool {
        self.simulation_status(deadline).is_some_and(|status| {
            status.state == onboard_robot_control_sdk::ManagedState::Standby
                && status.body_feedback_available == Some(true)
        })
    }

    fn read_pose_value(&self, path: &Path, deadline: Instant) -> Result<serde_json::Value> {
        let bytes = Self::read_snapshot(path, 2, deadline)?;
        let pose: Pose<'_> = serde_json::from_slice(&bytes)?;
        let norm_squared: f64 = pose.root_orientation_wxyz.iter().map(|n| n * n).sum();
        ensure!(
            pose.binding == self.manifest.binding
                && pose.sampled_at_ns > 0
                && pose.root_position_m.iter().all(|n| n.is_finite())
                && (norm_squared - 1.0).abs() <= 1e-6
                && pose
                    .angular_velocity_rad_s
                    .iter()
                    .chain(&pose.projected_gravity)
                    .flatten()
                    .all(|n| n.is_finite())
                && pose
                    .ground_contacts_m
                    .iter()
                    .flatten()
                    .flatten()
                    .all(|n| n.is_finite())
                && pose.joint_positions_rad.len() == self.manifest.joints.len()
                && self.manifest.joints.keys().all(|key| pose
                    .joint_positions_rad
                    .get(key.as_str())
                    .is_some_and(|value| value.is_finite())),
            "Robot pose does not match the paired model"
        );
        Ok(serde_json::to_value(&pose)?)
    }

    pub fn binding(&self) -> &str {
        &self.manifest.binding
    }

    pub fn has_pose_socket(&self) -> bool {
        self.pose_socket.is_some()
    }

    pub fn read_pose_sample(&self, deadline: Instant) -> Option<PoseSample> {
        let path = self.pose_socket.as_deref()?;
        let meta = std::fs::metadata(path).ok();
        let value = self.read_pose_value(path, deadline).ok()?;
        #[cfg(unix)]
        let socket_id = meta.map(|m| {
            use std::os::unix::fs::MetadataExt;
            (m.dev(), m.ino(), m.ctime(), m.ctime_nsec())
        });
        #[cfg(not(unix))]
        let socket_id = None;
        Some((value, socket_id))
    }

    pub fn feedback_joints(&self) -> BTreeSet<String> {
        self.manifest.joints.keys().cloned().collect()
    }

    pub fn gimbal_joints(&self) -> &BTreeSet<String> {
        &self.manifest.gimbal_joints
    }

    pub fn asset(&self, name: &str) -> Option<Result<(&'static str, Vec<u8>)>> {
        if name == "manifest" {
            return Some(
                serde_json::to_vec(&self.manifest)
                    .map(|bytes| ("application/json", bytes))
                    .map_err(Into::into),
            );
        }
        let path = self.files.get(name)?;
        Some((|| {
            let metadata = std::fs::metadata(path)?;
            ensure!(metadata.is_file(), "Robot preview asset is not a file");
            Ok(("application/octet-stream", std::fs::read(path)?))
        })())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn unique_temp_dir(prefix: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("{prefix}-{}-{nanos}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn open_in_loads_confined_relative_payload_manifest_and_rejects_escapes() {
        let root = unique_temp_dir("console-model-payload");
        let payload = root.join("payload");
        fs::create_dir_all(payload.join("urdf")).unwrap();
        fs::create_dir_all(payload.join("meshes")).unwrap();
        fs::write(payload.join("urdf/robot.urdf"), b"<robot name=\"robot\"/>").unwrap();
        fs::write(
            payload.join("meshes/body.stl"),
            b"solid body\nendsolid body\n",
        )
        .unwrap();
        let manifest_json = serde_json::json!({
            "urdf": "urdf/robot.urdf",
            "meshes": ["meshes/body.stl"],
            "binding": "test-binding",
            "joints": {
                "hip": {"name": "hip_joint", "direction": 1, "offset_rad": 0.0}
            }
        });
        fs::write(
            payload.join("robot-preview.json"),
            manifest_json.to_string(),
        )
        .unwrap();

        let model = Model::open_in(&root, Path::new("payload/robot-preview.json"), None)
            .expect("relative payload/robot-preview.json should open cleanly");
        assert_eq!(model.binding(), "test-binding");
        assert!(model.asset("urdf/robot.urdf").unwrap().is_ok());
        assert!(model.asset("meshes/body.stl").unwrap().is_ok());

        // Parent traversal and outside-payload paths must fail closed.
        assert!(Model::open_in(&root, Path::new("payload/../outside.json"), None).is_err());
        assert!(Model::open_in(&root, Path::new("other/robot-preview.json"), None).is_err());

        // Symlink inside payload/ pointing outside payload/ must be rejected after canonicalization.
        #[cfg(unix)]
        {
            let outside = root.join("outside-manifest.json");
            fs::write(&outside, manifest_json.to_string()).unwrap();
            let link = payload.join("escape.json");
            std::os::unix::fs::symlink(&outside, &link).unwrap();
            assert!(
                Model::open_in(&root, Path::new("payload/escape.json"), None).is_err(),
                "symlink escaping payload/ must be rejected"
            );
        }

        let _ = fs::remove_dir_all(&root);
    }
}
