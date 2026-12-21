// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Persistent auto-reconnecting RPC `control.sock` port for synchronous motion control and telemetry.
//!
//! Strictly side-effect-free: NEVER writes into MCAP recording queues or mutates SSE caches!
//! Maintains one mutex-guarded persistent `UnixStream` (eliminating per-request `connect()`
//! overhead when the server supports keepalive, while transparently detecting clean peer close
//! and reconnecting before writing so 1-request-per-connection peers never suffer wasted writes).
//! Always enforces bounded socket read/write timeouts and optional `SO_PEERCRED` peer UID checks.

use std::{
    fmt,
    io::{self, Read},
    os::unix::net::UnixStream,
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::Duration,
};

use anyhow::{Context, Result};
use onboard_robot_control_sdk::{
    ControlRequest, ControlResponse, connect_verified_stream, read_json_frame_with_buf,
    write_json_frame_with_buf,
};

use crate::lock_unpoisoned;

const DEFAULT_CORE_IO_TIMEOUT: Duration = Duration::from_millis(500);
const STEADY_BUF_CAPACITY: usize = 512;
const MAX_RETAINED_BUF_CAPACITY: usize = 64 * 1024;

/// Structured `control.sock` call failure distinguishing clear pre-commit transport
/// errors, pre-write guard cancellations, and post-write reply loss (`Indeterminate`).
#[derive(Debug)]
pub enum CoreCallError {
    NotConfigured,
    /// Pre-write guard rejected execution under the send lock immediately before writing bytes.
    Cancelled(&'static str),
    Transport(anyhow::Error),
    /// Request bytes were written to `robot-core`, but reading the reply failed/EOF'd;
    /// the mutating command may already have been adopted and MUST NOT be silently resent.
    Indeterminate(anyhow::Error),
}

impl CoreCallError {
    pub fn is_indeterminate(&self) -> bool {
        matches!(self, Self::Indeterminate(_))
    }

    pub const fn cancelled_reason(&self) -> Option<&'static str> {
        match self {
            Self::Cancelled(reason) => Some(reason),
            _ => None,
        }
    }
}

impl fmt::Display for CoreCallError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotConfigured => write!(f, "robot-core control socket not configured"),
            Self::Cancelled(reason) => write!(f, "command cancelled before send: {reason}"),
            Self::Transport(e) => write!(f, "{e}"),
            Self::Indeterminate(e) => write!(
                f,
                "command outcome indeterminate (reply lost after request write): {e}"
            ),
        }
    }
}

impl std::error::Error for CoreCallError {}

#[derive(Debug)]
struct PersistentControlConn {
    stream: UnixStream,
    tx_buf: Vec<u8>,
    rx_buf: Vec<u8>,
}

enum FrameCallError {
    Write(io::Error),
    Read(io::Error),
}

impl FrameCallError {
    fn io_kind(&self) -> io::ErrorKind {
        match self {
            Self::Write(e) | Self::Read(e) => e.kind(),
        }
    }

    fn into_core_error(self, path: &Path, req: &ControlRequest) -> CoreCallError {
        match self {
            Self::Write(e) => CoreCallError::Transport(
                anyhow::Error::new(e).context(format!("RPC write on {}", path.display())),
            ),
            Self::Read(e) => {
                let err = anyhow::Error::new(e).context(format!("RPC read on {}", path.display()));
                if is_pure_read_request(req) {
                    CoreCallError::Transport(err)
                } else {
                    CoreCallError::Indeterminate(err)
                }
            }
        }
    }
}

/// Persistent synchronous RPC port to `robot-core` (`control.sock`).
#[derive(Clone, Debug)]
pub struct CorePort {
    socket_path: Option<PathBuf>,
    expected_uid: Option<u32>,
    io_timeout: Duration,
    conn: Arc<Mutex<Option<PersistentControlConn>>>,
}

impl CorePort {
    pub fn new(socket_path: Option<PathBuf>, expected_uid: Option<u32>) -> Self {
        Self {
            socket_path,
            expected_uid,
            io_timeout: DEFAULT_CORE_IO_TIMEOUT,
            conn: Arc::new(Mutex::new(None)),
        }
    }

    pub fn is_configured(&self) -> bool {
        self.socket_path.is_some()
    }

    /// Creates an independent `CorePort` targeting the same socket with its own dedicated
    /// `UnixStream` mutex (used for isolated safety exits).
    pub fn new_independent(&self) -> Self {
        Self {
            socket_path: self.socket_path.clone(),
            expected_uid: self.expected_uid,
            io_timeout: self.io_timeout,
            conn: Arc::new(Mutex::new(None)),
        }
    }

    /// Sends one bounded RPC request to `robot-core` with zero implicit recording side-effects.
    /// Returns [`CoreCallError::Indeterminate`] when a mutating write succeeds on the wire
    /// but reading the reply fails.
    pub fn call(
        &self,
        req: &ControlRequest,
    ) -> std::result::Result<ControlResponse, CoreCallError> {
        self.call_strict_guarded(req, || Ok(()))
    }

    /// Acquires the persistent send lock, establishes/verifies the connection, and invokes
    /// `pre_write_guard()?` **immediately before `write_json_frame_with_buf`** on BOTH the
    /// initial attempt and any reconnect retry, closing queue-wait TOCTOU windows.
    pub fn call_strict_guarded<F>(
        &self,
        req: &ControlRequest,
        mut pre_write_guard: F,
    ) -> std::result::Result<ControlResponse, CoreCallError>
    where
        F: FnMut() -> std::result::Result<(), &'static str>,
    {
        self.call_guarded_built(|| {
            pre_write_guard()?;
            Ok(req.clone())
        })
    }

    /// Acquires the persistent send lock, establishes/verifies the connection, and invokes
    /// `build_under_lock()?` **immediately before `write_json_frame_with_buf`** on BOTH the
    /// initial attempt and any reconnect retry, resolving live Core authority fences atomically
    /// inside the send lock.
    pub fn call_guarded_built<F>(
        &self,
        mut build_under_lock: F,
    ) -> std::result::Result<ControlResponse, CoreCallError>
    where
        F: FnMut() -> std::result::Result<ControlRequest, &'static str>,
    {
        let Some(path) = &self.socket_path else {
            return Err(CoreCallError::NotConfigured);
        };
        let mut slot = lock_unpoisoned(&self.conn);
        let (mut active, reused) = match slot.take() {
            Some(existing) if is_idle_connection_alive(&existing.stream) => (existing, true),
            _ => (
                connect_control_stream(path, self.expected_uid, self.io_timeout)
                    .map_err(CoreCallError::Transport)?,
                false,
            ),
        };

        let req = match build_under_lock() {
            Ok(r) => r,
            Err(reason) => {
                *slot = Some(active);
                return Err(CoreCallError::Cancelled(reason));
            }
        };

        match exchange_frame(&mut active, &req) {
            Ok(resp) => {
                *slot = Some(active);
                Ok(resp)
            }
            Err(first_err) if reused && should_retry_on_reconnect(&req, &first_err) => {
                drop(active);
                let mut fresh = connect_control_stream(path, self.expected_uid, self.io_timeout)
                    .map_err(CoreCallError::Transport)?;
                let retry_req = match build_under_lock() {
                    Ok(r) => r,
                    Err(reason) => {
                        *slot = Some(fresh);
                        return Err(CoreCallError::Cancelled(reason));
                    }
                };
                match exchange_frame(&mut fresh, &retry_req) {
                    Ok(resp) => {
                        *slot = Some(fresh);
                        Ok(resp)
                    }
                    Err(second_err) => Err(second_err.into_core_error(path, &retry_req)),
                }
            }
            Err(err) => Err(err.into_core_error(path, &req)),
        }
    }
}

fn connect_control_stream(
    path: &Path,
    expected_uid: Option<u32>,
    io_timeout: Duration,
) -> Result<PersistentControlConn> {
    let stream = connect_verified_stream(path, expected_uid, io_timeout)
        .with_context(|| format!("connect verified control.sock {}", path.display()))?;
    Ok(PersistentControlConn {
        stream,
        tx_buf: Vec::with_capacity(STEADY_BUF_CAPACITY),
        rx_buf: Vec::with_capacity(STEADY_BUF_CAPACITY),
    })
}

/// Checks non-blockingly whether an idle cached connection is still open and clean.
///
/// - `WouldBlock` => peer is alive and no stray unread bytes exist (reuse!).
/// - `Ok(0)` => peer closed cleanly after previous response (drop & reconnect before writing!).
/// - `Ok(_)` or any other error => desynced or broken socket (drop & reconnect!).
fn is_idle_connection_alive(stream: &UnixStream) -> bool {
    if stream.set_nonblocking(true).is_err() {
        return false;
    }
    let mut probe = [0u8; 1];
    let alive = matches!(
        (&*stream).read(&mut probe),
        Err(ref e) if e.kind() == io::ErrorKind::WouldBlock
    );
    if !alive {
        return false;
    }
    stream.set_nonblocking(false).is_ok()
}

fn exchange_frame(
    conn: &mut PersistentControlConn,
    req: &ControlRequest,
) -> std::result::Result<ControlResponse, FrameCallError> {
    let write_res = write_json_frame_with_buf(&mut conn.stream, &mut conn.tx_buf, req)
        .map_err(FrameCallError::Write);
    if conn.tx_buf.capacity() > MAX_RETAINED_BUF_CAPACITY {
        conn.tx_buf = Vec::with_capacity(STEADY_BUF_CAPACITY);
    }
    write_res?;
    let read_res =
        read_json_frame_with_buf(&mut conn.stream, &mut conn.rx_buf).map_err(FrameCallError::Read);
    if conn.rx_buf.capacity() > MAX_RETAINED_BUF_CAPACITY {
        conn.rx_buf = Vec::with_capacity(STEADY_BUF_CAPACITY);
    }
    read_res
}

fn is_transient_disconnect(kind: io::ErrorKind) -> bool {
    matches!(
        kind,
        io::ErrorKind::BrokenPipe | io::ErrorKind::ConnectionReset | io::ErrorKind::UnexpectedEof
    )
}

fn is_pure_read_request(req: &ControlRequest) -> bool {
    matches!(
        req,
        ControlRequest::GetSnapshot | ControlRequest::GetPlatformInfo
    )
}

fn should_retry_on_reconnect(req: &ControlRequest, err: &FrameCallError) -> bool {
    if !is_transient_disconnect(err.io_kind()) {
        return false;
    }
    match err {
        // Stale idle stream broke BEFORE transmitting bytes: safe to reconnect & send once.
        FrameCallError::Write(_) => true,
        // After write succeeded, ONLY pure read-only GetSnapshot may transparently retry;
        // mutating commands return CoreCallError::Indeterminate.
        FrameCallError::Read(_) => is_pure_read_request(req),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use onboard_robot_control_sdk::{read_frame, write_frame};
    use std::{
        os::unix::net::UnixListener,
        sync::atomic::{AtomicUsize, Ordering},
        thread,
    };

    #[test]
    fn persistent_server_reuses_single_connection_across_multiple_rpcs() {
        let dir = tempfile::tempdir().expect("tempdir");
        let sock = dir.path().join("control-keepalive.sock");
        let listener = UnixListener::bind(&sock).expect("bind");
        let accepts = Arc::new(AtomicUsize::new(0));
        let accepts_srv = Arc::clone(&accepts);

        let srv = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept");
            accepts_srv.fetch_add(1, Ordering::AcqRel);
            for seq in 1..=5u64 {
                let req: ControlRequest = read_frame(&mut stream).expect("read");
                assert!(matches!(req, ControlRequest::GetSnapshot));
                write_frame(&mut stream, &ControlResponse::Accepted { generation: seq })
                    .expect("write");
            }
        });

        let port = CorePort::new(Some(sock), None);
        for seq in 1..=5u64 {
            let resp = port.call(&ControlRequest::GetSnapshot).expect("rpc");
            assert!(matches!(
                resp,
                ControlResponse::Accepted { generation, .. } if generation == seq
            ));
        }
        srv.join().expect("join");
        assert_eq!(
            accepts.load(Ordering::Acquire),
            1,
            "persistent keepalive peer must reuse 1 UnixStream across all RPCs"
        );
    }

    #[test]
    fn one_shot_server_reconnects_cleanly_on_peer_close() {
        let dir = tempfile::tempdir().expect("tempdir");
        let sock = dir.path().join("control-oneshot.sock");
        let listener = UnixListener::bind(&sock).expect("bind");

        let srv = thread::spawn(move || {
            for seq in 1..=4u64 {
                let (mut stream, _) = listener.accept().expect("accept");
                let req: ControlRequest = read_frame(&mut stream).expect("read");
                assert!(matches!(req, ControlRequest::GetSnapshot));
                write_frame(&mut stream, &ControlResponse::Accepted { generation: seq })
                    .expect("write");
                // Drop immediately (matches current 1-request-per-accept server behavior).
            }
        });

        let port = CorePort::new(Some(sock), None);
        for seq in 1..=4u64 {
            let resp = port.call(&ControlRequest::GetSnapshot).expect("rpc");
            assert!(matches!(
                resp,
                ControlResponse::Accepted { generation, .. } if generation == seq
            ));
        }
        srv.join().expect("join");
    }

    #[test]
    fn r3_x08_mutating_write_with_lost_reply_returns_indeterminate_without_resending() {
        use onboard_robot_control_sdk::{GimbalCommandKind, GimbalControlSpec};

        let dir = tempfile::tempdir().expect("tempdir");
        let sock = dir.path().join("control-indeterminate.sock");
        let listener = UnixListener::bind(&sock).expect("bind");
        let received_mutating = Arc::new(AtomicUsize::new(0));
        let received_srv = Arc::clone(&received_mutating);

        let srv = thread::spawn(move || {
            // Establish a keepalive connection with one GetSnapshot, then accept a mutating
            // GimbalControl request and close WITHOUT sending a reply.
            let (mut stream, _) = listener.accept().expect("accept 1");
            let req1: ControlRequest = read_frame(&mut stream).expect("read 1");
            assert!(matches!(req1, ControlRequest::GetSnapshot));
            write_frame(&mut stream, &ControlResponse::Accepted { generation: 1 })
                .expect("write 1");
            let req2: ControlRequest = read_frame(&mut stream).expect("read 2");
            assert!(matches!(req2, ControlRequest::GimbalControl(_)));
            received_srv.fetch_add(1, Ordering::AcqRel);
            drop(stream);
        });

        let port = CorePort::new(Some(sock), None);
        assert!(port.call(&ControlRequest::GetSnapshot).is_ok());

        let err = port
            .call(&ControlRequest::GimbalControl(GimbalControlSpec {
                expected_boot_id: 1,
                expected_gimbal_generation: 1,
                sequence: 7,
                cmd: GimbalCommandKind::Move,
                target_rad: [0.1, 0.0, 0.0],
            }))
            .expect_err("reply EOF after write MUST return Indeterminate");
        assert!(
            err.is_indeterminate(),
            "expected Indeterminate, got {err:?}"
        );
        srv.join().expect("join");
        assert_eq!(
            received_mutating.load(Ordering::Acquire),
            1,
            "mutating command MUST NOT be silently resent on reply EOF"
        );
    }

    #[test]
    fn r5_p0_07_call_strict_guarded_cancels_under_send_lock_before_writing() {
        let dir = tempfile::tempdir().expect("tempdir");
        let sock = dir.path().join("control-guarded.sock");
        let listener = UnixListener::bind(&sock).expect("bind");
        let received = Arc::new(AtomicUsize::new(0));
        let received_srv = Arc::clone(&received);

        let srv = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept");
            let req: ControlRequest = read_frame(&mut stream).expect("read 1");
            assert!(matches!(req, ControlRequest::GetSnapshot));
            received_srv.fetch_add(1, Ordering::AcqRel);
            write_frame(&mut stream, &ControlResponse::Accepted { generation: 1 })
                .expect("write 1");
            // Keep connection open briefly to verify no second frame is written after guard cancels.
            let _ = stream.set_read_timeout(Some(Duration::from_millis(80)));
            if read_frame::<ControlRequest, _>(&mut stream).is_ok() {
                received_srv.fetch_add(1, Ordering::AcqRel);
            }
        });

        let port = CorePort::new(Some(sock), None);
        assert!(port.call(&ControlRequest::GetSnapshot).is_ok());
        let err = port
            .call_strict_guarded(&ControlRequest::GetSnapshot, || {
                Err("estop_latched_locally")
            })
            .expect_err("guard rejection must cancel before wire write");
        assert_eq!(err.cancelled_reason(), Some("estop_latched_locally"));
        srv.join().expect("join");
        assert_eq!(
            received.load(Ordering::Acquire),
            1,
            "cancelled guarded call must write 0 bytes to socket"
        );
    }
}
