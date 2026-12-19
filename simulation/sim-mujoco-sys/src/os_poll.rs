// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Safe Linux `poll(2)` / wakeup-pipe / process-identity helpers for `#[forbid(unsafe_code)]`
//! simulation daemons (`sim-hald`, `sim-mediad`, `sim-launch`, `pose_protocol`).

use std::{
    fs, io,
    os::{
        fd::{AsFd, AsRawFd, BorrowedFd, FromRawFd, OwnedFd},
        unix::fs::MetadataExt,
    },
    path::Path,
    sync::Arc,
    time::Instant,
};

/// Returns the effective Unix UID of the current process.
pub fn current_uid() -> u32 {
    // SAFETY: `geteuid(2)` takes no arguments and does not touch memory.
    unsafe { libc::geteuid() }
}

/// Returns `(st_dev, st_ino)` for an existing filesystem entry (without following symlinks).
pub fn path_dev_ino(path: &Path) -> Option<(u64, u64)> {
    let meta = fs::symlink_metadata(path).ok()?;
    Some((meta.dev(), meta.ino()))
}

/// Removes `path` only if its current `(st_dev, st_ino)` still matches `expected`,
/// preventing a shutting-down server from unlinking a newer server's rebound socket.
pub fn remove_socket_if_same_inode(path: &Path, expected: Option<(u64, u64)>) {
    let Some(exp) = expected else {
        return;
    };
    if path_dev_ino(path) == Some(exp) {
        let _ = fs::remove_file(path);
    }
}

/// Outcome of polling a listening socket alongside a shutdown wakeup pipe.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PollListenerEvent {
    Readable,
    Woken,
    Timeout,
}

/// Cloneable write end of a non-blocking shutdown wakeup pipe.
#[derive(Clone, Debug)]
pub struct WakeHandle {
    write_fd: Arc<OwnedFd>,
}

impl WakeHandle {
    /// Signals any thread blocked in [`poll_listener_or_wake`] to wake immediately.
    pub fn wake(&self) {
        let byte = [1u8; 1];
        let fd = self.write_fd.as_raw_fd();
        loop {
            // SAFETY: `fd` is a valid open pipe write descriptor and `byte` is a 1-byte buffer.
            let rc = unsafe { libc::write(fd, byte.as_ptr().cast::<libc::c_void>(), 1) };
            if rc >= 0 {
                return;
            }
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            // EAGAIN/EWOULDBLOCK means the pipe already holds unread wake bytes; EPIPE means closed.
            return;
        }
    }
}

/// Read end of a non-blocking shutdown wakeup pipe, owned by the polling thread.
#[derive(Debug)]
pub struct WakePipe {
    read_fd: OwnedFd,
    handle: WakeHandle,
}

impl WakePipe {
    /// Creates a `CLOEXEC | NONBLOCK` Unix pipe pair for deadlock-free thread wakeup.
    pub fn new() -> io::Result<Self> {
        let mut fds = [-1 as libc::c_int; 2];
        // SAFETY: `fds` is a valid 2-element `c_int` array writable by `pipe2(2)`.
        let rc = unsafe { libc::pipe2(fds.as_mut_ptr(), libc::O_CLOEXEC | libc::O_NONBLOCK) };
        if rc != 0 {
            return Err(io::Error::last_os_error());
        }
        // SAFETY: `pipe2(2)` succeeded and returned two freshly opened distinct descriptors.
        let (read_fd, write_fd) =
            unsafe { (OwnedFd::from_raw_fd(fds[0]), OwnedFd::from_raw_fd(fds[1])) };
        Ok(Self {
            read_fd,
            handle: WakeHandle {
                write_fd: Arc::new(write_fd),
            },
        })
    }

    /// Returns a cloneable [`WakeHandle`] that can wake this pipe from any thread.
    pub fn handle(&self) -> WakeHandle {
        self.handle.clone()
    }

    /// Signals this pipe directly.
    pub fn wake(&self) {
        self.handle.wake();
    }

    /// Borrows the read file descriptor for use with [`poll_listener_or_wake`].
    pub fn read_fd(&self) -> BorrowedFd<'_> {
        self.read_fd.as_fd()
    }

    /// Drains any queued wake bytes without blocking.
    pub fn drain(&self) {
        let mut buf = [0u8; 64];
        let fd = self.read_fd.as_raw_fd();
        loop {
            // SAFETY: `fd` is a valid open non-blocking pipe read descriptor and `buf` is writable.
            let rc = unsafe { libc::read(fd, buf.as_mut_ptr().cast::<libc::c_void>(), buf.len()) };
            if rc > 0 {
                continue;
            }
            if rc == 0 {
                return;
            }
            if io::Error::last_os_error().kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return;
        }
    }
}

/// Polls `listener_fd` for incoming connections or `wake_fd` for shutdown wakeup.
///
/// Retries `EINTR` cleanly while honoring `timeout_ms` (`< 0` waits indefinitely).
/// Wakeup events take precedence over `listener_fd` readiness when both fire simultaneously.
pub fn poll_listener_or_wake(
    listener_fd: BorrowedFd<'_>,
    wake_fd: BorrowedFd<'_>,
    timeout_ms: i32,
) -> io::Result<PollListenerEvent> {
    let deadline = (timeout_ms >= 0)
        .then(|| Instant::now() + std::time::Duration::from_millis(timeout_ms as u64));
    loop {
        let rem_ms = match deadline {
            None => -1,
            Some(dl) => {
                let now = Instant::now();
                if now >= dl {
                    0
                } else {
                    let ms = dl.saturating_duration_since(now).as_millis();
                    i32::try_from(ms.max(1)).unwrap_or(i32::MAX)
                }
            }
        };
        let mut pfds = [
            libc::pollfd {
                fd: listener_fd.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: wake_fd.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            },
        ];
        // SAFETY: `pfds` points to 2 valid `libc::pollfd` structs for the duration of `poll(2)`.
        let rc = unsafe { libc::poll(pfds.as_mut_ptr(), 2, rem_ms) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                if deadline.is_some_and(|dl| Instant::now() >= dl) {
                    return Ok(PollListenerEvent::Timeout);
                }
                continue;
            }
            return Err(err);
        }
        if rc == 0 {
            return Ok(PollListenerEvent::Timeout);
        }
        if pfds[1].revents != 0 {
            return Ok(PollListenerEvent::Woken);
        }
        if pfds[0].revents != 0 {
            return Ok(PollListenerEvent::Readable);
        }
    }
}

/// Polls `fd` for readability (`writable = false`) or writability (`writable = true`) until
/// `deadline`, retrying `EINTR`. Returns `Ok(true)` when ready (including `POLLERR`/`POLLHUP`
/// so the caller immediately observes EOF/error) and `Ok(false)` on timeout.
pub fn poll_fd_deadline(fd: BorrowedFd<'_>, writable: bool, deadline: Instant) -> io::Result<bool> {
    let events = if writable {
        libc::POLLOUT
    } else {
        libc::POLLIN
    };
    loop {
        let now = Instant::now();
        if now >= deadline {
            return Ok(false);
        }
        let rem_ms = deadline.saturating_duration_since(now).as_millis();
        let timeout_ms = i32::try_from(rem_ms.max(1)).unwrap_or(i32::MAX);
        let mut pfd = libc::pollfd {
            fd: fd.as_raw_fd(),
            events,
            revents: 0,
        };
        // SAFETY: `pfd` points to 1 valid `libc::pollfd` struct for the duration of `poll(2)`.
        let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return Err(err);
        }
        if rc == 0 {
            return Ok(false);
        }
        if pfd.revents != 0 {
            return Ok(true);
        }
    }
}
