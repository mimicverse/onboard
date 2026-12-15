// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Single-port async HTTP/1.1, streaming (NDJSON / fMP4 / MJPEG), and WebSocket server.
//! Replaces legacy multi-port blocking lanes, CORS preflights, and hand-rolled HTTP parsers.

use std::{
    convert::Infallible,
    net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr},
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    time::{Duration, Instant},
};

use base64::{Engine, engine::general_purpose::STANDARD};
use bytes::Bytes;
use http::{HeaderMap, HeaderName, HeaderValue, StatusCode};
use http_body_util::{BodyExt, Full, StreamBody, combinators::BoxBody};
use hyper::{
    body::{Frame, Incoming},
    server::conn::http1,
    service::service_fn,
};
use hyper_util::rt::{TokioIo, TokioTimer};
use serde_json::json;
use sha1::{Digest as _, Sha1};
use tokio::{net::TcpListener, sync::mpsc};
use tokio_tungstenite::{
    WebSocketStream,
    tungstenite::protocol::{Role, WebSocketConfig},
};

pub(super) const OBSERVATIONS_STREAM_PATH: &str = "/api/control/observations/stream";
pub(super) const TARGETS_PATH: &str = "/api/targets";
pub(super) const CAMERA_PATH: &str = "/api/media/camera";
pub(super) const CAMERA_FMP4_PATH: &str = "/api/media/camera/video.mp4";
pub(super) const CAMERA_HEALTH_PATH: &str = "/api/media/camera/health";
pub(super) const TACTILE_CAMERA_PREFIX: &str = "/tactile/";
pub(super) const TACTILE_STATE_PREFIX: &str = "/tactile-state/";
pub(super) const REALTIME_WS_PATH: &str = "/api/realtime/ws";
pub(super) const MODEL_PATH: &str = "/api/media/robot/";
pub(super) const TACTILE_PREFIX: &str = "/api/tactile/";
pub(super) const RECORDER_PATH: &str = "/api/recorder/";
pub(super) const ORIGINAL_SUBMISSION: &str = "/api/original/submission";
pub(super) const ORIGINAL_AMENDMENT: &str = "/api/original/amendment";

const MAX_ACTIVE_STREAMS: usize = 16;
const WS_GUID: &str = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

static ACTIVE_STREAMS: AtomicUsize = AtomicUsize::new(0);

pub(crate) type WsStream = WebSocketStream<TokioIo<hyper::upgrade::Upgraded>>;

pub(crate) struct StreamSlot;

impl StreamSlot {
    pub(crate) fn try_acquire() -> Option<Self> {
        ACTIVE_STREAMS
            .fetch_update(Ordering::AcqRel, Ordering::Acquire, |current| {
                (current < MAX_ACTIVE_STREAMS).then_some(current + 1)
            })
            .ok()
            .map(|_| Self)
    }
}

impl Drop for StreamSlot {
    fn drop(&mut self) {
        ACTIVE_STREAMS.fetch_sub(1, Ordering::AcqRel);
    }
}

pub(crate) struct Request {
    pub method: String,
    pub path: String,
    pub body: Vec<u8>,
    pub peer_ip: Option<IpAddr>,
    headers: HeaderMap,
}

impl Request {
    pub fn header(&self, name: &str) -> Option<&str> {
        self.headers.get(name)?.to_str().ok()
    }

    #[cfg(test)]
    pub fn for_test(method: &str, path: &str, headers: &[(&str, &str)], body: Vec<u8>) -> Self {
        let mut map = HeaderMap::new();
        for (name, value) in headers {
            map.insert(
                hyper::header::HeaderName::from_bytes(name.as_bytes()).unwrap(),
                hyper::header::HeaderValue::from_str(value).unwrap(),
            );
        }
        Self {
            method: method.to_owned(),
            path: path.to_owned(),
            body,
            peer_ip: None,
            headers: map,
        }
    }
}

pub(crate) struct HttpResponse {
    pub status: u16,
    pub content_type: &'static str,
    pub headers: Vec<(String, String)>,
    pub body: Vec<u8>,
}

impl HttpResponse {
    pub fn with_header(mut self, name: impl Into<String>, value: impl Into<String>) -> Self {
        self.headers.push((name.into(), value.into()));
        self
    }
}

pub(crate) enum ResponseAction {
    Reply(HttpResponse),
    Stream {
        content_type: String,
        headers: Vec<(String, String)>,
        rx: mpsc::Receiver<Bytes>,
    },
    WebSocket(Box<dyn FnOnce(WsStream) + Send + 'static>),
}

pub(crate) fn reply(status: u16, content_type: &'static str, body: Vec<u8>) -> HttpResponse {
    HttpResponse {
        status,
        content_type,
        headers: Vec::new(),
        body,
    }
}

pub(crate) fn json_reply(status: u16, value: impl serde::Serialize) -> HttpResponse {
    let mut bytes = serde_json::to_vec(&value).unwrap_or_else(|_| b"{}".to_vec());
    bytes.push(b'\n');
    reply(status, "application/json", bytes)
}

pub(crate) fn problem(status: u16, detail: &str) -> HttpResponse {
    json_reply(status, json!({ "detail": detail }))
}

pub(crate) fn authority(address: SocketAddr) -> String {
    let address = address.to_string();
    address.strip_suffix(":80").unwrap_or(&address).to_owned()
}

fn format_host_port(host: &str, port: u16) -> String {
    if port == 80 {
        host.to_owned()
    } else {
        format!("{host}:{port}")
    }
}

pub(crate) fn split_authority(authority: &str, default_port: u16) -> Option<(&str, u16)> {
    if authority.is_empty()
        || authority
            .bytes()
            .any(|b| b <= 0x20 || matches!(b, b'/' | b'?' | b'#' | b'@' | b'\\'))
    {
        return None;
    }
    if let Some(rest) = authority.strip_prefix('[') {
        let (addr, tail) = rest.split_once(']')?;
        let port = if tail.is_empty() {
            default_port
        } else {
            let p = tail.strip_prefix(':')?;
            let parsed: u16 = p.parse().ok()?;
            if parsed == 0 || parsed.to_string() != p {
                return None;
            }
            parsed
        };
        Some((&authority[..addr.len() + 2], port))
    } else if let Some((host, p)) = authority.rsplit_once(':') {
        let parsed: u16 = p.parse().ok()?;
        if host.is_empty() || parsed == 0 || parsed.to_string() != p {
            return None;
        }
        Some((host, parsed))
    } else {
        Some((authority, default_port))
    }
}

pub(crate) fn is_canonical_dns_host(host: &str) -> bool {
    let domain = host.strip_suffix('.').unwrap_or(host);
    if domain.is_empty() || domain.len() > 253 {
        return false;
    }
    let last = domain.rsplit('.').next().unwrap_or_default();
    let numeric = last.bytes().all(|b| b.is_ascii_digit())
        || last
            .strip_prefix("0x")
            .is_some_and(|s| s.bytes().all(|b| b.is_ascii_hexdigit()));
    !numeric
        && domain.split('.').all(|label| {
            !label.is_empty()
                && label.len() <= 63
                && !label.starts_with('-')
                && !label.ends_with('-')
                && label
                    .bytes()
                    .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
        })
}

pub(crate) fn is_local_mdns_host(host: &str) -> bool {
    host.strip_suffix(".local")
        .is_some_and(|prefix| !prefix.is_empty())
        && is_canonical_dns_host(host)
}

fn local_interface_ips() -> Vec<IpAddr> {
    let mut result = Vec::new();
    let mut head: *mut libc::ifaddrs = std::ptr::null_mut();
    // SAFETY: `getifaddrs` allocates and populates a linked list of interface addresses freed below.
    if unsafe { libc::getifaddrs(&mut head) } != 0 {
        return result;
    }
    let mut cursor = head;
    while !cursor.is_null() {
        // SAFETY: `cursor` points to a live node in the `getifaddrs` list.
        let node = unsafe { &*cursor };
        if !node.ifa_addr.is_null() {
            // SAFETY: `ifa_addr` points to a valid `sockaddr` whose `sa_family` tags its concrete layout.
            let family = i32::from(unsafe { (*node.ifa_addr).sa_family });
            if family == libc::AF_INET {
                // SAFETY: `sa_family == AF_INET` guarantees `sockaddr_in` layout.
                let sin = unsafe { &*(node.ifa_addr as *const libc::sockaddr_in) };
                let ip = Ipv4Addr::from(u32::from_be(sin.sin_addr.s_addr));
                if !ip.is_unspecified() && !ip.is_multicast() && !ip.is_broadcast() {
                    result.push(IpAddr::V4(ip));
                }
            } else if family == libc::AF_INET6 {
                // SAFETY: `sa_family == AF_INET6` guarantees `sockaddr_in6` layout.
                let sin6 = unsafe { &*(node.ifa_addr as *const libc::sockaddr_in6) };
                let ip = Ipv6Addr::from(sin6.sin6_addr.s6_addr);
                if !ip.is_unspecified() && !ip.is_multicast() {
                    result.push(IpAddr::V6(ip));
                }
            }
        }
        cursor = node.ifa_next;
    }
    // SAFETY: `head` was returned by `getifaddrs` and is freed exactly once here.
    unsafe { libc::freeifaddrs(head) };
    result
}

fn local_mdns_hostname() -> Option<String> {
    let raw = std::fs::read_to_string("/proc/sys/kernel/hostname").ok()?;
    let trimmed = raw.trim().to_ascii_lowercase();
    let base = trimmed.strip_suffix(".local").unwrap_or(&trimmed);
    let candidate = format!("{base}.local");
    is_local_mdns_host(&candidate).then_some(candidate)
}

fn parse_allowed_ip(host: &str) -> Option<IpAddr> {
    if let Some(inner) = host.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
        let ip = inner.parse::<Ipv6Addr>().ok()?;
        return (!ip.is_unspecified() && !ip.is_multicast()).then_some(IpAddr::V6(ip));
    }
    let ip = host.parse::<Ipv4Addr>().ok()?;
    (ip.to_string() == host && !ip.is_unspecified() && !ip.is_multicast() && !ip.is_broadcast())
        .then_some(IpAddr::V4(ip))
}

#[derive(Clone, Debug)]
pub(crate) struct OriginPolicy {
    listen_addr: SocketAddr,
    public_origin: Option<String>,
    authority: String,
    own_mdns_host: Option<String>,
    #[cfg(test)]
    test_identities: Option<(Vec<IpAddr>, Option<String>)>,
}

impl OriginPolicy {
    pub(crate) fn new(listen_addr: SocketAddr, public_origin: Option<String>) -> Self {
        Self {
            listen_addr,
            public_origin,
            authority: authority(listen_addr),
            own_mdns_host: local_mdns_hostname(),
            #[cfg(test)]
            test_identities: None,
        }
    }

    #[cfg(test)]
    pub(crate) fn with_local_identities_for_test(
        mut self,
        ips: Vec<IpAddr>,
        mdns_host: Option<String>,
    ) -> Self {
        self.test_identities = Some((ips, mdns_host));
        self
    }

    fn is_own_host(&self, hostname: &str) -> bool {
        let lower = hostname.to_ascii_lowercase();
        if lower == "localhost" {
            return true;
        }
        #[cfg(test)]
        let mdns = self
            .test_identities
            .as_ref()
            .map_or(self.own_mdns_host.as_deref(), |(_, m)| m.as_deref());
        #[cfg(not(test))]
        let mdns = self.own_mdns_host.as_deref();
        if mdns.is_some_and(|own| lower == own) {
            return true;
        }
        let Some(ip) = parse_allowed_ip(&lower) else {
            return false;
        };
        #[cfg(test)]
        if let Some((ips, _)) = &self.test_identities {
            return ips.contains(&ip);
        }
        local_interface_ips().contains(&ip)
    }

    pub(crate) fn host_allowed(&self, host: Option<&str>) -> bool {
        let Some(host) = host else {
            return false;
        };
        if self.public_origin.is_some() {
            return host == self.authority;
        }
        if host == self.authority {
            return !self.listen_addr.ip().is_unspecified();
        }
        let port = self.listen_addr.port();
        if self.listen_addr.ip().is_loopback() {
            return host == format_host_port("localhost", port);
        }
        if self.listen_addr.ip().is_unspecified() {
            return split_authority(host, 80).is_some_and(|(hostname, host_port)| {
                host_port == port && self.is_own_host(hostname)
            });
        }
        false
    }

    pub(crate) fn origin_allowed(&self, origin: Option<&str>, host: Option<&str>) -> bool {
        let Some(origin) = origin else {
            return false;
        };
        if let Some(public) = &self.public_origin {
            return origin == public;
        }
        if let Some(req_host) = host {
            return self.host_allowed(Some(req_host))
                && origin
                    .strip_prefix("http://")
                    .is_some_and(|origin_host| origin_host == req_host);
        }
        origin
            .strip_prefix("http://")
            .is_some_and(|origin_host| self.host_allowed(Some(origin_host)))
    }
}

pub(crate) struct ServerConfig {
    pub origin_policy: OriginPolicy,
    pub instance: Arc<str>,
    pub timeout: Duration,
    pub max_body: usize,
    pub csp: String,
}

type BoxedBody = BoxBody<Bytes, Infallible>;

pub(crate) async fn serve<F, Fut>(
    listener: TcpListener,
    config: Arc<ServerConfig>,
    dispatch: Arc<F>,
) where
    F: Fn(Request, Instant) -> Fut + Send + Sync + 'static,
    Fut: std::future::Future<Output = ResponseAction> + Send + 'static,
{
    loop {
        let (stream, peer) = match listener.accept().await {
            Ok(pair) => pair,
            Err(error) => {
                if !matches!(
                    error.kind(),
                    std::io::ErrorKind::Interrupted
                        | std::io::ErrorKind::ConnectionAborted
                        | std::io::ErrorKind::ConnectionReset
                ) {
                    tokio::time::sleep(Duration::from_millis(20)).await;
                }
                continue;
            }
        };
        let _ = stream.set_nodelay(true);
        let config = Arc::clone(&config);
        let dispatch = Arc::clone(&dispatch);
        let peer_ip = Some(peer.ip());
        tokio::spawn(async move {
            let io = TokioIo::new(stream);
            let header_timeout = config.timeout;
            let service = service_fn(move |req: hyper::Request<Incoming>| {
                handle_http(req, peer_ip, Arc::clone(&config), Arc::clone(&dispatch))
            });
            let _ = http1::Builder::new()
                .timer(TokioTimer::new())
                .keep_alive(true)
                .header_read_timeout(header_timeout)
                .serve_connection(io, service)
                .with_upgrades()
                .await;
        });
    }
}

async fn handle_http<F, Fut>(
    req: hyper::Request<Incoming>,
    peer_ip: Option<IpAddr>,
    config: Arc<ServerConfig>,
    dispatch: Arc<F>,
) -> Result<hyper::Response<BoxedBody>, Infallible>
where
    F: Fn(Request, Instant) -> Fut + Send + Sync + 'static,
    Fut: std::future::Future<Output = ResponseAction> + Send + 'static,
{
    let method = req.method().as_str().to_owned();
    let path = req.uri().path().to_owned();
    let query = req.uri().query().map(str::to_owned);
    let headers = req.headers().clone();
    let get = |name: &str| headers.get(name).and_then(|v| v.to_str().ok());

    let deadline = Instant::now() + config.timeout;
    let is_ws = method == "GET"
        && path == REALTIME_WS_PATH
        && get("upgrade").is_some_and(|v| v.eq_ignore_ascii_case("websocket"));
    let is_stream =
        method == "GET" && (path == OBSERVATIONS_STREAM_PATH || path == CAMERA_FMP4_PATH);

    // Host & Origin verification (same-origin enforcement with loopback localhost & dynamic 0.0.0.0 IP/mDNS support)
    let host = get("host");
    let host_ok = config.origin_policy.host_allowed(host);
    let origin = get("origin");
    let accepted_origin = config.origin_policy.origin_allowed(origin, host);
    let no_origin = origin.is_none();
    let cross_site_stream = (is_stream || is_ws)
        && get("sec-fetch-site").is_some_and(|value| !value.eq_ignore_ascii_case("same-origin"));
    let allowed = !cross_site_stream
        && host_ok
        && (accepted_origin || (method == "GET" && no_origin && !is_ws));

    if !allowed {
        return Ok(build_hyper_response(
            problem(403, "The request must come from this console."),
            &config.csp,
            false,
        ));
    }

    // Console instance verification
    let read_only = matches!(
        (method.as_str(), path.as_str()),
        ("GET", _) | ("POST", ORIGINAL_SUBMISSION | ORIGINAL_AMENDMENT)
    );
    let supplied_instance = get("x-console-instance").or_else(|| {
        (is_ws || is_stream).then(|| {
            query
                .as_deref()
                .and_then(|q| q.split('&').find_map(|p| p.strip_prefix("instance=")))
        })?
    });
    let checks_instance =
        !read_only || is_stream || is_ws || headers.contains_key("x-console-instance");
    if checks_instance && supplied_instance != Some(config.instance.as_ref()) {
        return Ok(build_hyper_response(
            problem(
                409,
                "The Console restarted. Reload this tab and check any unfinished run.",
            ),
            &config.csp,
            true,
        ));
    }

    // Body limit (allow up to 16 MiB for explicit audio WAV upload, ORIGINAL_ID_LIMIT elsewhere)
    let body_limit = if method == "POST" && path == "/api/audio/upload" {
        crate::audio::MAX_UPLOAD_BYTES
    } else {
        config.max_body
    };

    if is_ws {
        let Some(ws_key) = get("sec-websocket-key").map(str::to_owned) else {
            return Ok(build_hyper_response(
                problem(400, "Missing Sec-WebSocket-Key header."),
                &config.csp,
                false,
            ));
        };
        let request = Request {
            method,
            path,
            body: Vec::new(),
            peer_ip,
            headers,
        };
        let action = dispatch(request, deadline).await;
        return match action {
            ResponseAction::WebSocket(handler) => {
                let accept = ws_accept_key(&ws_key);
                tokio::spawn(async move {
                    if let Ok(upgraded) = hyper::upgrade::on(req).await {
                        let ws_cfg = WebSocketConfig::default()
                            .max_message_size(Some(512 * 1024))
                            .max_frame_size(Some(256 * 1024));
                        let ws = WebSocketStream::from_raw_socket(
                            TokioIo::new(upgraded),
                            Role::Server,
                            Some(ws_cfg),
                        )
                        .await;
                        handler(ws);
                    }
                });
                let mut res = hyper::Response::builder()
                    .status(StatusCode::SWITCHING_PROTOCOLS)
                    .header("Upgrade", "websocket")
                    .header("Connection", "Upgrade")
                    .header("Sec-WebSocket-Accept", accept)
                    .body(full_body(Bytes::new()))
                    .expect("valid upgrade response");
                apply_security_headers(res.headers_mut(), &config.csp, false);
                Ok(res)
            }
            ResponseAction::Reply(resp) => Ok(build_hyper_response(resp, &config.csp, false)),
            ResponseAction::Stream { .. } => Ok(build_hyper_response(
                problem(500, "Unexpected stream action for WebSocket route."),
                &config.csp,
                false,
            )),
        };
    }

    let body = match read_bounded_body(req.into_body(), body_limit, deadline).await {
        Ok(bytes) => bytes,
        Err(status) => {
            let msg = if status == 413 {
                "Request body exceeds the Console limit."
            } else {
                "Request body could not be read before timeout."
            };
            return Ok(build_hyper_response(
                problem(status, msg),
                &config.csp,
                false,
            ));
        }
    };

    let request = Request {
        method,
        path,
        body,
        peer_ip,
        headers,
    };
    let action = dispatch(request, deadline).await;
    match action {
        ResponseAction::Reply(resp) => Ok(build_hyper_response(resp, &config.csp, false)),
        ResponseAction::Stream {
            content_type,
            headers: extra_headers,
            rx,
        } => {
            let stream = futures_util::stream::unfold(rx, |mut rx| async move {
                let chunk = rx.recv().await?;
                Some((Ok::<Frame<Bytes>, Infallible>(Frame::data(chunk)), rx))
            });
            let body = BoxBody::new(StreamBody::new(stream));
            let mut builder = hyper::Response::builder()
                .status(StatusCode::OK)
                .header("Content-Type", content_type);
            for (k, v) in extra_headers {
                builder = builder.header(k, v);
            }
            let mut res = builder.body(body).expect("valid stream response");
            apply_security_headers(res.headers_mut(), &config.csp, false);
            Ok(res)
        }
        ResponseAction::WebSocket(_) => Ok(build_hyper_response(
            problem(426, "WebSocket upgrade required."),
            &config.csp,
            false,
        )),
    }
}

async fn read_bounded_body(
    mut body: Incoming,
    limit: usize,
    deadline: Instant,
) -> Result<Vec<u8>, u16> {
    let mut out = Vec::new();
    loop {
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return Err(408);
        }
        let next = tokio::time::timeout(remaining, body.frame())
            .await
            .map_err(|_| 408u16)?;
        match next {
            None => return Ok(out),
            Some(Ok(frame)) => {
                if let Some(data) = frame.data_ref() {
                    if out.len() + data.len() > limit {
                        return Err(413);
                    }
                    out.extend_from_slice(data);
                }
            }
            Some(Err(_)) => return Err(400),
        }
    }
}

fn ws_accept_key(client_key: &str) -> String {
    let mut hasher = Sha1::new();
    hasher.update(client_key.as_bytes());
    hasher.update(WS_GUID.as_bytes());
    STANDARD.encode(hasher.finalize())
}

fn full_body(bytes: Bytes) -> BoxedBody {
    Full::new(bytes).boxed()
}

fn build_hyper_response(
    resp: HttpResponse,
    csp: &str,
    console_changed: bool,
) -> hyper::Response<BoxedBody> {
    let status = StatusCode::from_u16(resp.status).unwrap_or(StatusCode::INTERNAL_SERVER_ERROR);
    let mut builder = hyper::Response::builder()
        .status(status)
        .header("Content-Type", resp.content_type);
    for (name, value) in resp.headers {
        if let (Ok(k), Ok(v)) = (
            HeaderName::from_bytes(name.as_bytes()),
            HeaderValue::from_str(&value),
        ) {
            builder = builder.header(k, v);
        }
    }
    let mut res = builder
        .body(full_body(Bytes::from(resp.body)))
        .expect("valid HTTP response");
    apply_security_headers(res.headers_mut(), csp, console_changed);
    res
}

fn apply_security_headers(headers: &mut HeaderMap, csp: &str, console_changed: bool) {
    headers.insert(
        HeaderName::from_static("cache-control"),
        HeaderValue::from_static("no-store"),
    );
    headers.insert(
        HeaderName::from_static("x-content-type-options"),
        HeaderValue::from_static("nosniff"),
    );
    headers.insert(
        HeaderName::from_static("x-frame-options"),
        HeaderValue::from_static("DENY"),
    );
    headers.insert(
        HeaderName::from_static("referrer-policy"),
        HeaderValue::from_static("no-referrer"),
    );
    if let Ok(val) = HeaderValue::from_str(csp) {
        headers.insert(HeaderName::from_static("content-security-policy"), val);
    }
    if console_changed {
        headers.insert(
            HeaderName::from_static("x-console-changed"),
            HeaderValue::from_static("true"),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_header_lookup_is_case_insensitive() {
        let mut headers = HeaderMap::new();
        headers.insert("content-type", HeaderValue::from_static("application/json"));
        headers.insert("x-motion-session", HeaderValue::from_static("abc123"));
        let req = Request {
            method: "POST".into(),
            path: "/api/test".into(),
            body: Vec::new(),
            peer_ip: None,
            headers,
        };
        assert_eq!(req.header("Content-Type"), Some("application/json"));
        assert_eq!(req.header("X-Motion-Session"), Some("abc123"));
        assert_eq!(req.header("Missing"), None);
    }

    #[tokio::test]
    async fn live_http1_server_serves_get_and_websocket_upgrade_without_panicking() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let authority = format!("127.0.0.1:{}", addr.port());
        let origin = format!("http://{authority}");
        let instance = "test-instance-1234";
        let config = Arc::new(ServerConfig {
            origin_policy: OriginPolicy::new(addr, None),
            instance: Arc::from(instance),
            timeout: Duration::from_secs(5),
            max_body: 64 * 1024,
            csp: "default-src 'self'".into(),
        });
        let dispatch = Arc::new(|req: Request, _deadline: Instant| async move {
            if req.path == REALTIME_WS_PATH {
                return ResponseAction::WebSocket(Box::new(|mut ws| {
                    tokio::spawn(async move {
                        let _ = ws.close(None).await;
                    });
                }));
            }
            ResponseAction::Reply(reply(200, "text/plain", b"hello-console".to_vec()))
        });
        let server_task = tokio::spawn(serve(listener, config, dispatch));

        // 1. Plain HTTP/1.1 GET / must succeed with 200 OK (regression for missing TokioTimer panic).
        let mut client = tokio::net::TcpStream::connect(addr).await.unwrap();
        let req = format!("GET / HTTP/1.1\r\nHost: {authority}\r\nConnection: close\r\n\r\n");
        client.write_all(req.as_bytes()).await.unwrap();
        let mut resp = Vec::new();
        client.read_to_end(&mut resp).await.unwrap();
        let text = String::from_utf8_lossy(&resp);
        assert!(
            text.starts_with("HTTP/1.1 200 OK"),
            "expected HTTP 200 OK, got: {text}"
        );
        assert!(text.ends_with("hello-console"));

        // 2. WebSocket upgrade handshake on /api/realtime/ws must return 101 Switching Protocols.
        let mut ws_client = tokio::net::TcpStream::connect(addr).await.unwrap();
        let ws_req = format!(
            "GET {REALTIME_WS_PATH}?instance={instance} HTTP/1.1\r\n\
             Host: {authority}\r\n\
             Origin: {origin}\r\n\
             Sec-Fetch-Site: same-origin\r\n\
             Upgrade: websocket\r\n\
             Connection: Upgrade\r\n\
             Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\
             Sec-WebSocket-Version: 13\r\n\r\n"
        );
        ws_client.write_all(ws_req.as_bytes()).await.unwrap();
        let mut ws_buf = [0u8; 512];
        let n = ws_client.read(&mut ws_buf).await.unwrap();
        let ws_resp = String::from_utf8_lossy(&ws_buf[..n]);
        assert!(
            ws_resp.starts_with("HTTP/1.1 101 Switching Protocols"),
            "expected HTTP 101 Switching Protocols, got: {ws_resp}"
        );
        assert!(ws_resp.contains("s3pPLMBiTxaQ9kYGzzhZRbK+xOo="));

        server_task.abort();
    }

    #[test]
    fn origin_policy_allows_localhost_on_loopback_and_blocks_cross_origin() {
        let policy = OriginPolicy::new("127.0.0.1:8080".parse().unwrap(), None);
        assert!(policy.host_allowed(Some("127.0.0.1:8080")));
        assert!(policy.host_allowed(Some("localhost:8080")));
        assert!(!policy.host_allowed(Some("localhost:9999")));
        assert!(!policy.host_allowed(Some("evil.example:8080")));

        assert!(policy.origin_allowed(Some("http://127.0.0.1:8080"), Some("127.0.0.1:8080")));
        assert!(policy.origin_allowed(Some("http://localhost:8080"), Some("localhost:8080")));
        assert!(!policy.origin_allowed(Some("http://127.0.0.1:8080"), Some("localhost:8080")));
        assert!(!policy.origin_allowed(Some("http://evil.example:8080"), Some("localhost:8080")));
    }

    #[test]
    fn origin_policy_allows_own_lan_ip_and_hostname_on_unspecified_bind_and_blocks_foreign_hosts() {
        let policy = OriginPolicy::new("0.0.0.0:8088".parse().unwrap(), None)
            .with_local_identities_for_test(
                vec![
                    "127.0.0.1".parse().unwrap(),
                    "198.51.100.2".parse().unwrap(),
                    "fe80::1".parse().unwrap(),
                ],
                Some("robot-unit.local".into()),
            );
        assert!(policy.host_allowed(Some("198.51.100.2:8088")));
        assert!(policy.host_allowed(Some("127.0.0.1:8088")));
        assert!(policy.host_allowed(Some("localhost:8088")));
        assert!(policy.host_allowed(Some("LOCALHOST:8088")));
        assert!(policy.host_allowed(Some("robot-unit.local:8088")));
        assert!(policy.host_allowed(Some("ROBOT-UNIT.LOCAL:8088")));
        assert!(policy.host_allowed(Some("[fe80::1]:8088")));
        assert!(!policy.host_allowed(Some("0.0.0.0:8088")));
        assert!(!policy.host_allowed(Some("198.51.100.2:9999")));
        assert!(!policy.host_allowed(Some("attacker.com:8088")));
        // Foreign `.local` names and non-local IPs MUST be rejected!
        assert!(!policy.host_allowed(Some("attacker.local:8088")));
        assert!(!policy.host_allowed(Some("203.0.113.99:8088")));
        assert!(!policy.host_allowed(Some("224.0.0.1:8088")));

        assert!(policy.origin_allowed(Some("http://198.51.100.2:8088"), Some("198.51.100.2:8088")));
        assert!(policy.origin_allowed(
            Some("http://robot-unit.local:8088"),
            Some("robot-unit.local:8088")
        ));
        assert!(!policy.origin_allowed(Some("http://203.0.113.5:8088"), Some("198.51.100.2:8088")));
        assert!(
            !policy.origin_allowed(Some("https://198.51.100.2:8088"), Some("198.51.100.2:8088"))
        );
        assert!(
            !policy.origin_allowed(Some("http://attacker.com:8088"), Some("attacker.com:8088"))
        );
        assert!(!policy.origin_allowed(
            Some("http://attacker.local:8088"),
            Some("attacker.local:8088")
        ));
    }

    #[test]
    fn origin_policy_enforces_exact_public_origin() {
        let policy = OriginPolicy::new(
            "127.0.0.1:8088".parse().unwrap(),
            Some("https://robot.example:8443".into()),
        );
        assert!(policy.host_allowed(Some("127.0.0.1:8088")));
        assert!(!policy.host_allowed(Some("localhost:8088")));
        assert!(policy.origin_allowed(Some("https://robot.example:8443"), Some("127.0.0.1:8088")));
        assert!(!policy.origin_allowed(Some("http://127.0.0.1:8088"), Some("127.0.0.1:8088")));
    }
}
