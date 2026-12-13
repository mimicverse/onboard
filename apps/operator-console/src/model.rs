// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    collections::{BTreeMap, BTreeSet},
    fmt,
    fs::File,
    io::{self, Cursor},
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

use crate::media::AssetBody;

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

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Pose<'a> {
    binding: &'a str,
    sampled_at_ns: u64,
    root_position_m: [f64; 3],
    root_orientation_wxyz: [f64; 4],
    joint_positions_rad: BTreeMap<&'a str, f64>,
    angular_velocity_rad_s: Option<[f64; 3]>,
    projected_gravity: Option<[f64; 3]>,
    ground_contacts_m: Option<Vec<[f64; 3]>>,
}

fn json_asset(bytes: Vec<u8>) -> (&'static str, AssetBody, usize) {
    let size = bytes.len();
    ("application/json", Box::new(Cursor::new(bytes)), size)
}

impl Model {
    pub fn open(manifest: &Path, pose_socket: Option<&Path>) -> Result<Self> {
        ensure!(
            manifest.is_absolute(),
            "Robot preview manifest path must be absolute"
        );
        let manifest = manifest
            .canonicalize()
            .context("Resolve installed robot preview manifest")?;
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

    fn read_pose(&self, path: &Path, deadline: Instant) -> Result<Vec<u8>> {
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
        Ok(bytes)
    }

    pub fn binding(&self) -> &str {
        &self.manifest.binding
    }

    pub fn has_pose_socket(&self) -> bool {
        self.pose_socket.is_some()
    }

    pub fn read_pose_value(&self, deadline: Instant) -> Option<serde_json::Value> {
        let path = self.pose_socket.as_deref()?;
        let bytes = self.read_pose(path, deadline).ok()?;
        serde_json::from_slice(&bytes).ok()
    }

    pub fn feedback_joints(&self) -> BTreeSet<String> {
        self.manifest.joints.keys().cloned().collect()
    }

    pub fn asset(
        &self,
        name: &str,
        deadline: Instant,
    ) -> Option<Result<(&'static str, AssetBody, usize)>> {
        if name == "pose" {
            return Some(
                self.read_pose(self.pose_socket.as_deref()?, deadline)
                    .map(json_asset),
            );
        }
        if name == "manifest" {
            return Some(
                serde_json::to_vec(&self.manifest)
                    .map(json_asset)
                    .map_err(Into::into),
            );
        }
        let path = self.files.get(name)?;
        Some((|| {
            let file = File::open(path)?;
            let metadata = file.metadata()?;
            ensure!(metadata.is_file(), "Robot preview asset is not a file");
            let size = usize::try_from(metadata.len())?;
            Ok((
                "application/octet-stream",
                Box::new(file) as AssetBody,
                size,
            ))
        })())
    }
}
