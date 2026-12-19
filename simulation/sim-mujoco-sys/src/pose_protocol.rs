// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Simulation-only Req `0x04` compact binary pose snapshot codec, server, and client.
//!
//! Wire format:
//! - Request byte: `0x04`
//! - Header: `<8sQII` = `b"MJW4SNAP"` + `sampled_at_ns: u64 LE` + `nq: u32 LE` + `nmocap: u32 LE`
//! - Payload: `qpos: [f64 LE; nq]` + `mocap_pos: [f64 LE; nmocap * 3]` + `mocap_quat: [f64 LE; nmocap * 4]`

use std::{
    fs,
    io::{ErrorKind, Read, Write},
    os::{
        fd::AsFd,
        unix::{
            fs::PermissionsExt,
            net::{UnixListener, UnixStream},
        },
    },
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex, PoisonError,
        atomic::{AtomicBool, Ordering},
    },
    thread::{self, JoinHandle},
    time::Duration,
};

use anyhow::{Context, Result, bail, ensure};

use crate::os_poll::{
    PollListenerEvent, WakeHandle, WakePipe, path_dev_ino, poll_listener_or_wake,
    remove_socket_if_same_inode,
};

pub const MAX_TOTAL_BODIES: usize = 92;
pub const MAX_TOTAL_NQ: usize = 320;
pub const MAX_WORLD_NMOCAP: usize = 16;

pub const REQ04_REQUEST: &[u8] = &[0x04];
pub const REQ04_MAGIC: &[u8; 8] = b"MJW4SNAP";
pub const REQ04_HEADER_BYTES: usize = 24;
pub const MAX_REQ04_BYTES: usize = 4096;

/// Decoded Req `0x04` compact pose snapshot.
#[derive(Clone, Debug, PartialEq)]
pub struct PoseSnapshot {
    pub sampled_at_ns: u64,
    pub qpos: Vec<f64>,
    pub mocap_pos: Vec<f64>,
    pub mocap_quat: Vec<f64>,
}

impl PoseSnapshot {
    pub fn nq(&self) -> usize {
        self.qpos.len()
    }

    pub fn nmocap(&self) -> usize {
        self.mocap_pos.len() / 3
    }
}

/// Encode and validate a Req `0x04` compact little-endian binary pose snapshot.
pub fn encode_req04_snapshot(
    sampled_at_ns: u64,
    qpos: &[f64],
    mocap_pos: &[f64],
    mocap_quat: &[f64],
) -> Result<Vec<u8>> {
    let nq = qpos.len();
    ensure!(
        mocap_pos.len().is_multiple_of(3) && mocap_quat.len().is_multiple_of(4),
        "pose protocol mocap arrays must have multiples of 3 (pos) and 4 (quat)"
    );
    let nmocap = mocap_pos.len() / 3;
    ensure!(
        mocap_quat.len() / 4 == nmocap,
        "pose protocol mocap_pos and mocap_quat body counts differ"
    );
    ensure!(
        nq <= MAX_TOTAL_NQ && nmocap <= MAX_WORLD_NMOCAP,
        "pose protocol dimensions exceed caps: nq={nq}, nmocap={nmocap}"
    );
    let total_bytes = REQ04_HEADER_BYTES + (nq + nmocap * 7) * 8;
    ensure!(
        total_bytes <= MAX_REQ04_BYTES,
        "pose protocol packet exceeds max bytes: {total_bytes}"
    );

    let mut out = Vec::with_capacity(total_bytes);
    out.extend_from_slice(REQ04_MAGIC);
    out.extend_from_slice(&sampled_at_ns.to_le_bytes());
    out.extend_from_slice(&(nq as u32).to_le_bytes());
    out.extend_from_slice(&(nmocap as u32).to_le_bytes());
    for &v in qpos {
        out.extend_from_slice(&v.to_le_bytes());
    }
    for &v in mocap_pos {
        out.extend_from_slice(&v.to_le_bytes());
    }
    for &v in mocap_quat {
        out.extend_from_slice(&v.to_le_bytes());
    }
    Ok(out)
}

/// Decode and strictly validate a Req `0x04` compact little-endian binary pose snapshot.
pub fn decode_req04_snapshot(raw: &[u8]) -> Result<PoseSnapshot> {
    ensure!(
        raw.len() >= REQ04_HEADER_BYTES && raw.len() <= MAX_REQ04_BYTES,
        "pose protocol snapshot length out of bounds: {}",
        raw.len()
    );
    ensure!(
        &raw[0..8] == REQ04_MAGIC,
        "pose protocol snapshot magic mismatch"
    );
    let sampled_at_ns = u64::from_le_bytes(raw[8..16].try_into().expect("8 bytes"));
    let nq = u32::from_le_bytes(raw[16..20].try_into().expect("4 bytes")) as usize;
    let nmocap = u32::from_le_bytes(raw[20..24].try_into().expect("4 bytes")) as usize;
    ensure!(
        nq <= MAX_TOTAL_NQ && nmocap <= MAX_WORLD_NMOCAP,
        "pose protocol dimensions exceed caps: nq={nq}, nmocap={nmocap}"
    );

    let qpos_bytes = nq * 8;
    let mpos_bytes = nmocap * 3 * 8;
    let mquat_bytes = nmocap * 4 * 8;
    let expected_len = REQ04_HEADER_BYTES + qpos_bytes + mpos_bytes + mquat_bytes;
    ensure!(
        raw.len() == expected_len,
        "pose protocol payload size {} != expected {}",
        raw.len(),
        expected_len
    );

    let read_f64s = |slice: &[u8]| -> Result<Vec<f64>> {
        let mut vals = Vec::with_capacity(slice.len() / 8);
        for chunk in slice.chunks_exact(8) {
            let v = f64::from_le_bytes(chunk.try_into().expect("8 bytes"));
            ensure!(
                v.is_finite(),
                "pose protocol payload contains non-finite values"
            );
            vals.push(v);
        }
        Ok(vals)
    };

    let mut off = REQ04_HEADER_BYTES;
    let qpos = read_f64s(&raw[off..off + qpos_bytes])?;
    off += qpos_bytes;
    let mocap_pos = read_f64s(&raw[off..off + mpos_bytes])?;
    off += mpos_bytes;
    let mocap_quat = read_f64s(&raw[off..off + mquat_bytes])?;

    for idx in 0..nmocap {
        let w = mocap_quat[idx * 4];
        let x = mocap_quat[idx * 4 + 1];
        let y = mocap_quat[idx * 4 + 2];
        let z = mocap_quat[idx * 4 + 3];
        let norm = (w * w + x * x + y * y + z * z).sqrt();
        // Require unit quaternion within 1e-3 relative/absolute tolerance.
        let tol = (1e-3 * norm.abs().max(1.0)).max(1e-3);
        if (norm - 1.0).abs() > tol {
            bail!("pose protocol mocap_quat[{idx}] is not unit-normalized (norm={norm})");
        }
    }

    Ok(PoseSnapshot {
        sampled_at_ns,
        qpos,
        mocap_pos,
        mocap_quat,
    })
}

/// Non-blocking `poll(2)`-driven Unix stream socket server publishing the latest Req `0x04` snapshot.
///
/// Woken immediately on shutdown via an internal wakeup pipe (zero self-connect deadlock).
pub struct PoseSocketServer {
    path: PathBuf,
    inode: Option<(u64, u64)>,
    latest: Arc<Mutex<Vec<u8>>>,
    stop: Arc<AtomicBool>,
    wake: WakeHandle,
    thread: Option<JoinHandle<()>>,
}

impl PoseSocketServer {
    pub fn bind(socket_path: impl AsRef<Path>) -> Result<Self> {
        let path = socket_path.as_ref().to_path_buf();
        if path.exists() {
            let _ = fs::remove_file(&path);
        }
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            fs::create_dir_all(parent)
                .with_context(|| format!("create pose socket dir {}", parent.display()))?;
        }
        let listener = UnixListener::bind(&path)
            .with_context(|| format!("bind pose socket {}", path.display()))?;
        listener
            .set_nonblocking(true)
            .with_context(|| format!("set pose socket nonblocking {}", path.display()))?;
        fs::set_permissions(&path, fs::Permissions::from_mode(0o660))
            .with_context(|| format!("chmod 0660 pose socket {}", path.display()))?;
        let inode = path_dev_ino(&path);

        let wake_pipe = WakePipe::new().context("create pose socket wakeup pipe")?;
        let wake = wake_pipe.handle();
        let latest = Arc::new(Mutex::new(Vec::<u8>::new()));
        let stop = Arc::new(AtomicBool::new(false));
        let latest_bg = Arc::clone(&latest);
        let stop_bg = Arc::clone(&stop);

        let handle = thread::Builder::new()
            .name("sim-pose-server".to_owned())
            .spawn(move || serve_pose_loop(listener, wake_pipe, latest_bg, stop_bg))
            .context("spawn pose socket server thread")?;

        Ok(Self {
            path,
            inode,
            latest,
            stop,
            wake,
            thread: Some(handle),
        })
    }

    pub fn socket_path(&self) -> &Path {
        &self.path
    }

    pub fn publish(&self, packet: Vec<u8>) {
        let mut g = self.latest.lock().unwrap_or_else(PoisonError::into_inner);
        *g = packet;
    }

    pub fn publish_snapshot(
        &self,
        sampled_at_ns: u64,
        qpos: &[f64],
        mocap_pos: &[f64],
        mocap_quat: &[f64],
    ) -> Result<()> {
        let pkt = encode_req04_snapshot(sampled_at_ns, qpos, mocap_pos, mocap_quat)?;
        self.publish(pkt);
        Ok(())
    }

    pub fn close(&mut self) {
        self.stop.store(true, Ordering::Release);
        self.wake.wake();
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
        remove_socket_if_same_inode(&self.path, self.inode.take());
    }
}

impl Drop for PoseSocketServer {
    fn drop(&mut self) {
        self.close();
    }
}

fn read_retry_eintr(stream: &mut UnixStream, buf: &mut [u8]) -> std::io::Result<usize> {
    loop {
        match stream.read(buf) {
            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
            other => return other,
        }
    }
}

fn write_all_retry_eintr(stream: &mut UnixStream, mut data: &[u8]) -> std::io::Result<()> {
    while !data.is_empty() {
        match stream.write(data) {
            Ok(0) => {
                return Err(std::io::Error::new(
                    ErrorKind::WriteZero,
                    "short write on pose socket",
                ));
            }
            Ok(n) => data = &data[n..],
            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

fn serve_pose_loop(
    listener: UnixListener,
    wake_pipe: WakePipe,
    latest: Arc<Mutex<Vec<u8>>>,
    stop: Arc<AtomicBool>,
) {
    while !stop.load(Ordering::Acquire) {
        match poll_listener_or_wake(listener.as_fd(), wake_pipe.read_fd(), -1) {
            Ok(PollListenerEvent::Woken) => {
                wake_pipe.drain();
                break;
            }
            Ok(PollListenerEvent::Timeout) => continue,
            Ok(PollListenerEvent::Readable) => loop {
                if stop.load(Ordering::Acquire) {
                    return;
                }
                match listener.accept() {
                    Ok((mut stream, _)) => {
                        let _ = stream.set_nonblocking(false);
                        let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
                        let _ = stream.set_write_timeout(Some(Duration::from_millis(200)));
                        let mut req = [0u8; 16];
                        if let Ok(n) = read_retry_eintr(&mut stream, &mut req)
                            && n > 0
                            && req[..n].starts_with(REQ04_REQUEST)
                        {
                            let pkt = latest
                                .lock()
                                .unwrap_or_else(PoisonError::into_inner)
                                .clone();
                            if !pkt.is_empty() {
                                let _ = write_all_retry_eintr(&mut stream, &pkt);
                            }
                        }
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => return,
                }
            },
            Err(_) => break,
        }
    }
}

/// Client for reading Req `0x04` binary pose snapshots from `pose.sock`.
#[derive(Clone, Debug)]
pub struct PoseSocketClient {
    path: PathBuf,
    timeout: Duration,
}

impl PoseSocketClient {
    pub fn new(socket_path: impl Into<PathBuf>, timeout: Duration) -> Self {
        Self {
            path: socket_path.into(),
            timeout: timeout.max(Duration::from_millis(50)),
        }
    }

    pub fn socket_path(&self) -> &Path {
        &self.path
    }

    /// Request the latest Req `0x04` pose snapshot.
    ///
    /// Returns `Ok(None)` when the socket is absent, unreachable, or no pose has been published yet.
    pub fn fetch(&self) -> Result<Option<PoseSnapshot>> {
        if !self.path.exists() {
            return Ok(None);
        }
        let mut stream = loop {
            match UnixStream::connect(&self.path) {
                Ok(s) => break s,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(_) => return Ok(None),
            }
        };
        let _ = stream.set_read_timeout(Some(self.timeout));
        let _ = stream.set_write_timeout(Some(self.timeout));
        if write_all_retry_eintr(&mut stream, REQ04_REQUEST).is_err() {
            return Ok(None);
        }
        let mut raw = Vec::with_capacity(512);
        let mut limited = stream.take((MAX_REQ04_BYTES + 1) as u64);
        loop {
            match limited.read_to_end(&mut raw) {
                Ok(_) => break,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(_) => return Ok(None),
            }
        }
        if raw.is_empty() {
            return Ok(None);
        }
        decode_req04_snapshot(&raw).map(Some)
    }
}
