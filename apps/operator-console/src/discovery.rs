// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Lightweight LAN + loopback UDP discovery for Onboard Web Console targets.
//!
//! Each running Console joins a local-scope multicast responder (`239.255.109.105:18087`)
//! with `SO_REUSEADDR` (without `SO_REUSEPORT`, so Linux fans out multicast packets to every
//! co-located instance rather than load-balancing to a single socket).

use std::{
    collections::BTreeMap,
    io,
    net::{IpAddr, Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket},
    os::fd::{AsRawFd, FromRawFd},
    sync::Mutex,
    thread,
    time::{Duration, Instant},
};

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

const MULTICAST_GROUP: Ipv4Addr = Ipv4Addr::new(239, 255, 109, 105);
const DISCOVERY_PORT: u16 = 18087;
const PROBE_MAGIC: &[u8] = b"ONBOARD-DISCOVER-V1";
const SCAN_WINDOW: Duration = Duration::from_millis(250);
const SCAN_CACHE_TTL: Duration = Duration::from_millis(1500);
const MAX_TARGETS: usize = 32;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct TargetInfo {
    pub kind: String,
    pub label: String,
    pub origin: String,
}

#[derive(Serialize, Deserialize)]
struct Packet {
    v: u8,
    kind: String,
    label: String,
    origin: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    instance_id: Option<String>,
}

pub struct Discovery {
    self_instance: String,
    self_origin: String,
    behind_proxy: bool,
    port: u16,
    cache: Mutex<Option<(Instant, Option<IpAddr>, Value)>>,
}

impl Discovery {
    pub fn start(
        instance_id: &str,
        kind: &str,
        label: &str,
        origin: &str,
        behind_proxy: bool,
        advertise: bool,
    ) -> Self {
        Self::start_on_port(
            instance_id,
            kind,
            label,
            origin,
            behind_proxy,
            advertise,
            DISCOVERY_PORT,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn start_on_port(
        instance_id: &str,
        kind: &str,
        label: &str,
        origin: &str,
        behind_proxy: bool,
        advertise: bool,
        port: u16,
    ) -> Self {
        if advertise {
            let payload = serde_json::to_vec(&Packet {
                v: 1,
                kind: kind.to_owned(),
                label: label.to_owned(),
                origin: origin.to_owned(),
                instance_id: (!instance_id.is_empty()).then(|| instance_id.to_owned()),
            })
            .unwrap_or_default();
            match bind_responder(port) {
                Ok(socket) => {
                    if let Err(error) = thread::Builder::new()
                        .name("console-discovery".into())
                        .spawn(move || serve_responder(socket, &payload))
                    {
                        eprintln!("Discovery responder thread failed on port {port}: {error}");
                    }
                }
                Err(error) => {
                    eprintln!("Discovery responder disabled on port {port}: {error}");
                }
            }
        }
        Self {
            self_instance: instance_id.to_owned(),
            self_origin: origin.to_owned(),
            behind_proxy,
            port,
            cache: Mutex::new(None),
        }
    }

    pub fn scan(&self, peer_ip: Option<IpAddr>, deadline: Instant) -> Value {
        let effective_peer = if self.behind_proxy && peer_ip.is_some_and(|ip| ip.is_loopback()) {
            None
        } else {
            peer_ip
        };
        {
            let guard = self
                .cache
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            if let Some((at, cached_peer, value)) = guard.as_ref()
                && *cached_peer == effective_peer
                && at.elapsed() < SCAN_CACHE_TTL
            {
                return value.clone();
            }
        }
        let targets = scan_targets(
            self.port,
            effective_peer,
            !self.behind_proxy,
            &self.self_instance,
            &self.self_origin,
            deadline,
        );
        let value = json!({
            "targets": targets.into_iter().map(|(target, current)| {
                json!({
                    "kind": target.kind,
                    "label": target.label,
                    "origin": target.origin,
                    "current": current,
                })
            }).collect::<Vec<_>>(),
        });
        *self
            .cache
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner()) =
            Some((Instant::now(), effective_peer, value.clone()));
        value
    }
}

fn bind_responder(port: u16) -> io::Result<UdpSocket> {
    // SAFETY: Standard POSIX socket creation and configuration for an IPv4 UDP socket.
    let fd = unsafe { libc::socket(libc::AF_INET, libc::SOCK_DGRAM | libc::SOCK_CLOEXEC, 0) };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    let one: libc::c_int = 1;
    // SAFETY: `fd` is an owned socket descriptor and `one` is a valid c_int option value.
    // Deliberately use `SO_REUSEADDR` without `SO_REUSEPORT` so Linux fans out multicast
    // packets to every co-located Console instance instead of load-balancing to one socket.
    unsafe {
        libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            libc::SO_REUSEADDR,
            (&raw const one).cast(),
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
    }
    let addr = libc::sockaddr_in {
        sin_family: libc::AF_INET as libc::sa_family_t,
        sin_port: port.to_be(),
        sin_addr: libc::in_addr { s_addr: 0 },
        sin_zero: [0; 8],
    };
    // SAFETY: `fd` is a valid IPv4 UDP socket and `addr` is properly initialized.
    let bound = unsafe {
        libc::bind(
            fd,
            (&raw const addr).cast(),
            std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
        )
    };
    if bound < 0 {
        let err = io::Error::last_os_error();
        // SAFETY: Closing the newly created descriptor on bind failure.
        unsafe { libc::close(fd) };
        return Err(err);
    }
    // SAFETY: Ownership of `fd` is transferred cleanly to `UdpSocket`.
    let socket = unsafe { UdpSocket::from_raw_fd(fd) };
    if let Err(error) = socket.join_multicast_v4(&MULTICAST_GROUP, &Ipv4Addr::UNSPECIFIED) {
        eprintln!("Discovery multicast join (LAN) failed on port {port}: {error}");
    }
    if let Err(error) = socket.join_multicast_v4(&MULTICAST_GROUP, &Ipv4Addr::LOCALHOST) {
        eprintln!("Discovery multicast join (loopback) failed on port {port}: {error}");
    }
    let _ = socket.set_multicast_loop_v4(true);
    Ok(socket)
}

fn serve_responder(socket: UdpSocket, payload: &[u8]) {
    let mut buf = [0u8; 64];
    while let Ok((size, sender)) = socket.recv_from(&mut buf) {
        if &buf[..size] == PROBE_MAGIC {
            let _ = socket.send_to(payload, sender);
        }
    }
}

fn scan_targets(
    port: u16,
    peer_ip: Option<IpAddr>,
    allow_loopback_sim: bool,
    self_instance: &str,
    self_origin: &str,
    deadline: Instant,
) -> Vec<(TargetInfo, bool)> {
    let Ok(socket) = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, 0)) else {
        return Vec::new();
    };
    let _ = socket.set_broadcast(true);
    let _ = socket.set_multicast_ttl_v4(1);
    let _ = socket.set_multicast_loop_v4(true);

    // Send discovery probe on LAN multicast/broadcast, loopback multicast, and peer unicast.
    let multicast_dest = SocketAddr::V4(SocketAddrV4::new(MULTICAST_GROUP, port));
    let _ = socket.send_to(PROBE_MAGIC, multicast_dest);
    let _ = socket.send_to(
        PROBE_MAGIC,
        SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::BROADCAST, port)),
    );
    let lo_addr = libc::in_addr {
        s_addr: u32::from(Ipv4Addr::LOCALHOST).to_be(),
    };
    // SAFETY: `socket` is a valid IPv4 UDP descriptor and `lo_addr` is a valid `in_addr`.
    let set_lo = unsafe {
        libc::setsockopt(
            socket.as_raw_fd(),
            libc::IPPROTO_IP,
            libc::IP_MULTICAST_IF,
            (&raw const lo_addr).cast(),
            std::mem::size_of::<libc::in_addr>() as libc::socklen_t,
        )
    };
    if set_lo == 0 {
        let _ = socket.send_to(PROBE_MAGIC, multicast_dest);
    }
    if let Some(IpAddr::V4(v4)) = peer_ip
        && !v4.is_loopback()
    {
        let _ = socket.send_to(PROBE_MAGIC, SocketAddr::V4(SocketAddrV4::new(v4, port)));
    }

    let window_end = Instant::now() + SCAN_WINDOW;
    let end = window_end.min(deadline);
    let mut found: BTreeMap<String, (TargetInfo, bool)> = BTreeMap::new();
    let mut buf = [0u8; 1024];

    while found.len() < MAX_TARGETS {
        let remaining = end.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            break;
        }
        let _ = socket.set_read_timeout(Some(remaining));
        let Ok((size, sender)) = socket.recv_from(&mut buf) else {
            break;
        };
        let Ok(packet) = serde_json::from_slice::<Packet>(&buf[..size]) else {
            continue;
        };
        if packet.v != 1
            || packet.label.is_empty()
            || packet.label.len() > 80
            || packet.label.bytes().any(|b| b < 0x20 || b == 0x7f)
        {
            continue;
        }
        let is_self_instance = packet
            .instance_id
            .as_deref()
            .filter(|id| !id.is_empty())
            .is_some_and(|id| !self_instance.is_empty() && id == self_instance);
        let origin =
            if let Some(normalized) = normalize_origin(&packet.origin, sender.ip(), &packet.kind) {
                normalized
            } else if is_self_instance
                && sender.ip().is_loopback()
                && packet.origin == self_origin
                && is_trusted_self_https_origin(&packet.origin)
            {
                self_origin.to_owned()
            } else {
                continue;
            };
        match packet.kind.as_str() {
            "robot" => {}
            "simulation" => {
                if !is_loopback_origin(&origin)
                    || !simulation_belongs_to_peer(sender.ip(), peer_ip, allow_loopback_sim)
                {
                    continue;
                }
            }
            _ => continue,
        }
        let is_current = match packet.instance_id.as_deref().filter(|id| !id.is_empty()) {
            Some(id) if !self_instance.is_empty() => id == self_instance,
            _ => origin == self_origin,
        };
        let entry = found.entry(origin.clone()).or_insert_with(|| {
            (
                TargetInfo {
                    kind: packet.kind,
                    label: packet.label,
                    origin,
                },
                is_current,
            )
        });
        entry.1 |= is_current;
    }

    let mut list: Vec<(TargetInfo, bool)> = found.into_values().collect();
    list.sort_by(|(a, a_cur), (b, b_cur)| {
        a_cur
            .cmp(b_cur)
            .then_with(|| a.kind.cmp(&b.kind))
            .then_with(|| a.label.cmp(&b.label))
            .then_with(|| a.origin.cmp(&b.origin))
    });
    list
}

fn simulation_belongs_to_peer(
    sender: IpAddr,
    peer: Option<IpAddr>,
    allow_loopback_sim: bool,
) -> bool {
    match peer {
        None => allow_loopback_sim && sender.is_loopback(),
        Some(peer_ip) if peer_ip.is_loopback() => allow_loopback_sim && sender.is_loopback(),
        Some(peer_ip) => sender == peer_ip,
    }
}

fn is_loopback_origin(origin: &str) -> bool {
    let authority = origin
        .strip_prefix("http://")
        .or_else(|| origin.strip_prefix("https://"));
    authority
        .and_then(|a| crate::server::split_authority(a, 80))
        .is_some_and(|(host, _)| host == "127.0.0.1" || host == "[::1]")
}

fn format_origin(scheme: &str, host: &str, port: u16) -> String {
    let default_port = if scheme == "https" { 443 } else { 80 };
    if port == default_port {
        format!("{scheme}://{host}")
    } else {
        format!("{scheme}://{host}:{port}")
    }
}

fn is_trusted_self_https_origin(raw: &str) -> bool {
    let Some(authority) = raw.strip_prefix("https://") else {
        return false;
    };
    authority.len() <= 128
        && crate::server::split_authority(authority, 443)
            .is_some_and(|(host, _)| crate::server::is_canonical_dns_host(host))
}

fn normalize_origin(raw: &str, sender: IpAddr, kind: &str) -> Option<String> {
    let (scheme, authority) = raw
        .strip_prefix("http://")
        .map(|rest| ("http", rest))
        .or_else(|| raw.strip_prefix("https://").map(|rest| ("https", rest)))?;
    if authority.len() > 128 {
        return None;
    }
    let default_port = if scheme == "https" { 443 } else { 80 };
    let (host, port) = crate::server::split_authority(authority, default_port)?;
    let parsed_ip = if let Some(inner) = host.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
        inner.parse::<std::net::Ipv6Addr>().ok().map(IpAddr::V6)
    } else {
        host.parse::<Ipv4Addr>()
            .ok()
            .filter(|ip| ip.to_string() == host)
            .map(IpAddr::V4)
    };
    if let Some(ip) = parsed_ip {
        let resolved_ip = if ip.is_unspecified() {
            sender
        } else if kind == "robot" && ip != sender {
            // Prevent untrusted LAN packets from advertising arbitrary third-party IPs.
            return None;
        } else {
            ip
        };
        let host_text = match resolved_ip {
            IpAddr::V4(v4) => v4.to_string(),
            IpAddr::V6(v6) => format!("[{v6}]"),
        };
        return Some(format_origin(scheme, &host_text, port));
    }
    // Untrusted LAN discovery packets may only advertise local mDNS `.local` hostnames
    // matching the frontend target allowlist — never arbitrary external public DNS names.
    if scheme == "https" && kind == "robot" && crate::server::is_local_mdns_host(host) {
        return Some(format_origin(scheme, host, port));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discovery_finds_arbitrary_port_simulation_and_robot_with_peer_isolation() {
        let probe = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0)).unwrap();
        let test_port = probe.local_addr().unwrap().port();
        drop(probe);

        let _sim = Discovery::start_on_port(
            "inst-sim",
            "simulation",
            "MuJoCo simulation",
            "http://127.0.0.1:54877",
            false,
            true,
            test_port,
        );
        let _robot = Discovery::start_on_port(
            "inst-robot",
            "robot",
            "Robot runtime",
            "http://0.0.0.0:8088",
            false,
            true,
            test_port,
        );
        let _blank = Discovery::start_on_port(
            "inst-blank",
            "robot",
            "Blank switcher",
            "http://127.0.0.1:9999",
            false,
            false,
            test_port,
        );
        thread::sleep(Duration::from_millis(30));

        // Even when bound to 0.0.0.0:8088, matching by instance_id marks the robot as current.
        let local_scan = scan_targets(
            test_port,
            Some(IpAddr::V4(Ipv4Addr::LOCALHOST)),
            true,
            "inst-robot",
            "http://0.0.0.0:8088",
            Instant::now() + Duration::from_secs(1),
        );
        assert!(
            local_scan.iter().any(|(t, cur)| t.kind == "simulation"
                && t.origin == "http://127.0.0.1:54877"
                && !cur),
            "expected local simulation in {local_scan:?}"
        );
        assert!(
            local_scan
                .iter()
                .any(|(t, cur)| t.kind == "robot" && t.origin == "http://127.0.0.1:8088" && *cur),
            "expected robot marked current via instance_id in {local_scan:?}"
        );
        assert!(
            !local_scan
                .iter()
                .any(|(t, _)| t.origin == "http://127.0.0.1:9999"),
            "non-advertising blank console must not answer discovery probes: {local_scan:?}"
        );

        // A browser on a different LAN host must NOT see loopback simulations from another machine.
        let remote_peer_scan = scan_targets(
            test_port,
            Some(IpAddr::V4(Ipv4Addr::new(192, 0, 2, 99))),
            true,
            "inst-robot",
            "http://0.0.0.0:8088",
            Instant::now() + Duration::from_secs(1),
        );
        assert!(
            !remote_peer_scan.iter().any(|(t, _)| t.kind == "simulation"),
            "remote peer must not see another host's loopback sim: {remote_peer_scan:?}"
        );
    }

    #[test]
    fn normalizes_wildcard_origin_local_mdns_and_rejects_external_dns_and_spoofed_ip() {
        assert_eq!(
            normalize_origin(
                "http://0.0.0.0:8088",
                IpAddr::V4(Ipv4Addr::new(192, 0, 2, 10)),
                "robot",
            ),
            Some("http://192.0.2.10:8088".into())
        );
        assert_eq!(
            normalize_origin(
                "https://robot-unit.local",
                IpAddr::V4(Ipv4Addr::new(192, 0, 2, 10)),
                "robot",
            ),
            Some("https://robot-unit.local".into())
        );
        assert_eq!(
            normalize_origin(
                "https://robot-unit.local:8443",
                IpAddr::V4(Ipv4Addr::new(192, 0, 2, 10)),
                "robot",
            ),
            Some("https://robot-unit.local:8443".into())
        );
        // Untrusted UDP packets MUST NOT advertise external public DNS HTTPS origins.
        assert_eq!(
            normalize_origin(
                "https://m32.example.com",
                IpAddr::V4(Ipv4Addr::new(192, 0, 2, 10)),
                "robot",
            ),
            None
        );
        assert_eq!(
            normalize_origin(
                "https://m32.example.com:8443",
                IpAddr::V4(Ipv4Addr::new(192, 0, 2, 10)),
                "robot",
            ),
            None
        );
        assert_eq!(
            normalize_origin(
                "http://198.51.100.77:8088",
                IpAddr::V4(Ipv4Addr::new(192, 0, 2, 10)),
                "robot",
            ),
            None
        );
        assert_eq!(
            normalize_origin(
                "http://192.0.2.10:8088/bad",
                IpAddr::V4(Ipv4Addr::LOCALHOST),
                "robot",
            ),
            None
        );
    }
}
