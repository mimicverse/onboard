// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    io::{self, Read, Write},
    mem::offset_of,
    os::{
        fd::{AsFd, AsRawFd, BorrowedFd, FromRawFd, OwnedFd},
        unix::{ffi::OsStrExt, net::UnixStream},
    },
    path::Path,
    time::Instant,
};

use anyhow::{Result, bail, ensure};

pub fn peer_uid(socket: &UnixStream) -> io::Result<u32> {
    Ok(peer_credentials(socket)?.uid)
}

pub(crate) fn peer_credentials(socket: &UnixStream) -> io::Result<libc::ucred> {
    let mut credentials = libc::ucred {
        pid: 0,
        uid: 0,
        gid: 0,
    };
    let mut size = size_of::<libc::ucred>() as libc::socklen_t;
    // SAFETY: credentials and size point to writable, initialized values.
    let result = unsafe {
        libc::getsockopt(
            socket.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_PEERCRED,
            (&raw mut credentials).cast(),
            &raw mut size,
        )
    };
    if result != 0 {
        return Err(io::Error::last_os_error());
    }
    if size as usize != size_of::<libc::ucred>()
        || credentials.pid <= 0
        || credentials.uid == u32::MAX
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "Invalid Unix peer credentials",
        ));
    }
    Ok(credentials)
}

pub fn connect(path: &Path) -> io::Result<UnixStream> {
    let path = path.as_os_str().as_bytes();
    // SAFETY: sockaddr_un consists of integer fields, all valid when zeroed.
    let mut address: libc::sockaddr_un = unsafe { std::mem::zeroed() };
    if path.len() >= address.sun_path.len() || path.contains(&0) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "Invalid Unix socket path",
        ));
    }
    address.sun_family = libc::AF_UNIX as libc::sa_family_t;
    let length = (offset_of!(libc::sockaddr_un, sun_path) + path.len() + 1) as libc::socklen_t;
    for (destination, &byte) in address.sun_path.iter_mut().zip(path) {
        *destination = byte as libc::c_char;
    }
    // SAFETY: Socket creation has no borrowed memory. Success yields one owned descriptor.
    let fd = unsafe {
        libc::socket(
            libc::AF_UNIX,
            libc::SOCK_STREAM | libc::SOCK_CLOEXEC | libc::SOCK_NONBLOCK,
            0,
        )
    };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: fd is a newly created, unowned socket descriptor.
    let socket = unsafe { OwnedFd::from_raw_fd(fd) };
    loop {
        // SAFETY: address is initialized for `length` bytes and fd is a valid open socket.
        if unsafe { libc::connect(fd, (&raw const address).cast(), length) } == 0 {
            break;
        }
        let error = io::Error::last_os_error();
        if error.kind() != io::ErrorKind::Interrupted {
            return Err(error);
        }
    }
    Ok(UnixStream::from(socket))
}

pub fn read_until(socket: &mut UnixStream, deadline: Instant, mut bytes: &mut [u8]) -> Result<()> {
    while !bytes.is_empty() {
        let timeout = remaining_ms(Some(deadline), "Unix response timed out")?;
        match socket.read(bytes) {
            Ok(0) => bail!("Incomplete Unix response"),
            Ok(size) => bytes = &mut bytes[size..],
            Err(error) if error.kind() == io::ErrorKind::Interrupted => {}
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                poll_stream(socket.as_fd(), libc::POLLIN, None, timeout)?;
            }
            Err(error) => return Err(error.into()),
        }
    }
    Ok(())
}

pub fn write_until(socket: &mut UnixStream, deadline: Instant, mut bytes: &[u8]) -> Result<()> {
    while !bytes.is_empty() {
        let timeout = remaining_ms(Some(deadline), "Unix request timed out")?;
        match socket.write(bytes) {
            Ok(0) => bail!("Unix connection closed"),
            Ok(size) => bytes = &bytes[size..],
            Err(error) if error.kind() == io::ErrorKind::Interrupted => {}
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                poll_stream(socket.as_fd(), libc::POLLOUT, None, timeout)?;
            }
            Err(error) => return Err(error.into()),
        }
    }
    Ok(())
}

pub(crate) fn remaining_ms(deadline: Option<Instant>, error: &str) -> Result<i32> {
    match deadline {
        Some(deadline) => {
            let left = deadline.saturating_duration_since(Instant::now());
            ensure!(!left.is_zero(), "{error}");
            Ok(i32::try_from(left.as_millis().max(1)).unwrap_or(i32::MAX))
        }
        None => Ok(-1),
    }
}

pub(crate) fn poll_stream(
    input: BorrowedFd<'_>,
    events: libc::c_short,
    stop: Option<BorrowedFd<'_>>,
    timeout: i32,
) -> io::Result<bool> {
    let mut fds = [
        libc::pollfd {
            fd: input.as_raw_fd(),
            events,
            revents: 0,
        },
        libc::pollfd {
            fd: stop.map_or(-1, |fd| fd.as_raw_fd()),
            events: libc::POLLIN,
            revents: 0,
        },
    ];
    // SAFETY: poll receives a valid two-element array and borrows the open descriptors.
    if unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as _, timeout) } < 0 {
        let error = io::Error::last_os_error();
        if error.kind() != io::ErrorKind::Interrupted {
            return Err(error);
        }
    }
    Ok(fds[1].revents != 0)
}
