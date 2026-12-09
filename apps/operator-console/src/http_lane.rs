// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

use std::{
    io::{self, Cursor, Read, Write},
    net::{SocketAddr, TcpListener, TcpStream},
    os::fd::AsRawFd,
    thread,
    time::{Duration, Instant},
};

use anyhow::{Context, Result};
use tiny_http::{HTTPVersion, Header, Response, ResponseBox};

use serde_json::{Value, json};

pub(super) type HttpResponse = Response<Cursor<Vec<u8>>>;

const MAX_REPLY_RESERVE: Duration = Duration::from_millis(25);
pub(super) const CAMERA_PATH: &str = "/api/media/camera";
pub(super) const REALTIME_IMAGE_PATH: &str = "/api/realtime/image";
pub(super) const MODEL_PATH: &str = "/api/media/robot/";
pub(super) const TACTILE_PATH: &str = "/api/tactile";
pub(super) const RECORDER_PATH: &str = "/api/recorder/";
pub(super) const ORIGINAL_SUBMISSION: &str = "/api/original/submission";
pub(super) const ORIGINAL_AMENDMENT: &str = "/api/original/amendment";

#[derive(Clone, Copy)]
pub(super) enum Lane {
    Camera,
    Model,
    CameraAndModel,
    Tactile,
    Recorder,
}

impl Lane {
    fn paths(self) -> &'static [&'static str] {
        match self {
            Self::Camera => &[CAMERA_PATH],
            Self::Model => &[MODEL_PATH],
            Self::CameraAndModel => &[CAMERA_PATH, MODEL_PATH],
            Self::Tactile => &[TACTILE_PATH],
            Self::Recorder => &[RECORDER_PATH],
        }
    }

    fn methods(self) -> &'static [&'static str] {
        match self {
            Self::Recorder => &["GET", "POST", "DELETE"],
            _ => &["GET"],
        }
    }

    fn headers(self) -> &'static [&'static str] {
        match self {
            Self::Recorder => &["X-Console-Instance", "X-Control-Session"],
            _ => &["X-Console-Instance"],
        }
    }

    fn accepts(self, path: &str) -> bool {
        self.paths().iter().any(|route| {
            if route.ends_with('/') {
                path.starts_with(route)
            } else {
                path == *route
            }
        })
    }
}

pub struct Request<'a> {
    pub method: &'a str,
    pub path: &'a str,
    pub body: Vec<u8>,
    headers: &'a [httparse::Header<'a>],
}

impl<'a> Request<'a> {
    pub fn header(&self, name: &str) -> Option<&'a str> {
        header(self.headers, name)
    }
}

pub(super) struct Binding {
    pub address: SocketAddr,
    pub lane: Lane,
    pub public: bool,
}

impl Binding {
    fn prefix(&self) -> String {
        format!("/lanes/{}", self.address.port())
    }

    pub fn projection(&self) -> Value {
        json!({
            "prefix": self.prefix(),
            "upstream_address": self.address,
            "upstream_host": authority(self.address),
            "paths": self.lane.paths(),
            "methods": self.lane.methods(),
        })
    }
}

pub fn start(
    name: &'static str,
    binding: Binding,
    console_origin: String,
    instance: std::sync::Arc<str>,
    timeout: Duration,
    dispatch: impl FnMut(Request<'_>, Instant) -> ResponseBox + Send + 'static,
) -> Result<String> {
    let listener = TcpListener::bind(binding.address)
        .with_context(|| format!("Bind console HTTP address {}", binding.address))?;
    // SAFETY: This live listener has only one dedicated worker.
    if unsafe { libc::listen(listener.as_raw_fd(), 1) } == -1 {
        return Err(io::Error::last_os_error()).context("Set console HTTP backlog");
    }
    let authority = authority(listener.local_addr()?);
    let origin = if binding.public {
        format!("{console_origin}{}", binding.prefix())
    } else {
        format!("http://{authority}")
    };
    thread::Builder::new().name(name.into()).spawn(move || {
        run(
            &listener,
            ListenerConfig {
                name,
                authority: &authority,
                console_origin: &console_origin,
                instance: &instance,
                lane: Some(binding.lane),
                same_origin: binding.public,
                timeout,
                max_body: 0,
            },
            dispatch,
        );
    })?;
    Ok(origin)
}

#[derive(Clone, Copy)]
pub struct ListenerConfig<'a> {
    pub name: &'static str,
    pub authority: &'a str,
    pub console_origin: &'a str,
    pub instance: &'a str,
    pub lane: Option<Lane>,
    pub same_origin: bool,
    pub timeout: Duration,
    pub max_body: usize,
}

pub fn run(
    listener: &TcpListener,
    context: ListenerConfig<'_>,
    mut dispatch: impl FnMut(Request<'_>, Instant) -> ResponseBox,
) {
    for stream in listener.incoming() {
        let result = stream.and_then(|stream| serve(stream, context, &mut dispatch));
        if let Err(error) = result
            && !matches!(
                error.kind(),
                io::ErrorKind::BrokenPipe | io::ErrorKind::ConnectionReset
            )
        {
            eprintln!("{}: {error}", context.name);
        }
    }
}

pub fn authority(address: SocketAddr) -> String {
    let address = address.to_string();
    address.strip_suffix(":80").unwrap_or(&address).to_owned()
}

fn serve(
    stream: TcpStream,
    context: ListenerConfig<'_>,
    dispatch: &mut impl FnMut(Request<'_>, Instant) -> ResponseBox,
) -> io::Result<()> {
    let end = Instant::now()
        .checked_add(context.timeout)
        .ok_or_else(|| io::Error::other("Console HTTP timeout out of range"))?;
    // Keep the connection deadline and reserve local reply time from the body and handler budget.
    let work_end = end - MAX_REPLY_RESERVE.min(context.timeout / 8);
    let mut connection = Connection {
        stream,
        read_end: end,
        write_end: end,
    };
    let mut bytes = [0; 8192];
    let mut size = 0;
    loop {
        if size == bytes.len() {
            return problem(431, "Request headers exceed the Console limit.")
                .boxed()
                .raw_print(&mut connection, HTTPVersion(1, 0), &[], false, None);
        }
        let previous = size;
        let length = connection.read(&mut bytes[size..])?;
        if length == 0 {
            return Ok(());
        }
        size += length;
        if bytes[previous.saturating_sub(3)..size]
            .windows(4)
            .any(|part| part == b"\r\n\r\n")
        {
            break;
        }
    }
    let mut headers = [httparse::EMPTY_HEADER; 64];
    let mut request = httparse::Request::new(&mut headers);
    let header_end = match request.parse(&bytes[..size]) {
        Ok(httparse::Status::Complete(header_end)) => header_end,
        Err(httparse::Error::TooManyHeaders) => {
            return problem(431, "Request has too many headers.")
                .boxed()
                .raw_print(&mut connection, HTTPVersion(1, 0), &[], false, None);
        }
        _ => {
            return problem(400, "Malformed HTTP request.").boxed().raw_print(
                &mut connection,
                HTTPVersion(1, 0),
                &[],
                false,
                None,
            );
        }
    };
    let (Some(method), Some(path)) = (request.method, request.path) else {
        return Ok(());
    };
    let get = |name| header(request.headers, name);
    let has = |name| {
        request
            .headers
            .iter()
            .any(|field| field.name.eq_ignore_ascii_case(name))
    };
    let accepted_origin = get("Origin") == Some(context.console_origin);
    let no_origin = !has("Origin");
    let read_only = matches!(
        (method, path),
        ("GET" | "OPTIONS", _) | ("POST", ORIGINAL_SUBMISSION | ORIGINAL_AMENDMENT)
    );
    let checks_instance = !read_only || has("X-Console-Instance");
    let allowed = get("Host") == Some(context.authority)
        && (accepted_origin
            || (method == "GET" && no_origin && (context.lane.is_none() || context.same_origin)));
    let mut response = if !allowed {
        problem(403, "The request must come from this console.").boxed()
    } else if context.lane.is_some_and(|lane| !lane.accepts(path)) {
        problem(404, "This route is unavailable on this listener.").boxed()
    } else if let Some(lane) = context.lane.filter(|_| method == "OPTIONS") {
        preflight(lane, request.headers)
    } else if context
        .lane
        .is_some_and(|lane| !lane.methods().contains(&method))
    {
        problem(405, "This HTTP method is unavailable.").boxed()
    } else if checks_instance && get("X-Console-Instance") != Some(context.instance) {
        problem(409, "The Console restarted. Reload this tab to continue.")
            .with_header(http_header("X-Console-Changed", "true"))
            .with_header(http_header(
                "Access-Control-Expose-Headers",
                "X-Console-Changed",
            ))
            .boxed()
    } else {
        let maximum = match (method, path, context.lane) {
            ("POST", REALTIME_IMAGE_PATH, None) => onboard_realtime_wire::IMAGE_FRAME_LIMIT,
            ("POST", "/api/realtime", None) => onboard_realtime_wire::FRAME_LIMIT,
            ("POST", path, _) if path.starts_with("/api/") => context.max_body,
            _ => 0,
        };
        match body_length(request.headers, maximum) {
            Ok(length) => {
                let buffered = (size - header_end).min(length);
                let mut body = vec![0; length];
                body[..buffered].copy_from_slice(&bytes[header_end..header_end + buffered]);
                connection.read_end = work_end;
                match connection
                    .read_exact(&mut body[buffered..])
                    .and_then(|()| Connection::remaining(work_end))
                {
                    Ok(_) => dispatch(
                        Request {
                            method,
                            path,
                            body,
                            headers: request.headers,
                        },
                        work_end,
                    ),
                    Err(error)
                        if matches!(
                            error.kind(),
                            io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock
                        ) =>
                    {
                        problem(408, "The console request deadline elapsed.").boxed()
                    }
                    Err(error) => return Err(error),
                }
            }
            Err(response) => response,
        }
    };
    if allowed && accepted_origin && context.lane.is_some() {
        response.add_header(http_header(
            "Access-Control-Allow-Origin",
            context.console_origin,
        ));
    }
    // Send one response and close the connection. No pipelined request is dispatched.
    response.raw_print(&mut connection, HTTPVersion(1, 0), &[], false, None)
}

fn preflight(lane: Lane, headers: &[httparse::Header<'_>]) -> ResponseBox {
    if header(headers, "Access-Control-Request-Method")
        .is_some_and(|method| lane.methods().contains(&method))
        && header(headers, "Access-Control-Request-Headers").is_none_or(|requested| {
            requested.split(',').map(str::trim).all(|name| {
                lane.headers()
                    .iter()
                    .any(|allowed| allowed.eq_ignore_ascii_case(name))
            })
        })
    {
        Response::empty(204)
            .with_header(http_header(
                "Access-Control-Allow-Methods",
                &lane.methods().join(", "),
            ))
            .with_header(http_header(
                "Access-Control-Allow-Headers",
                &lane.headers().join(", "),
            ))
            .boxed()
    } else {
        problem(405, "This HTTP method is unavailable.").boxed()
    }
}

fn body_length(headers: &[httparse::Header<'_>], maximum: usize) -> Result<usize, ResponseBox> {
    let has = |name| {
        headers
            .iter()
            .any(|field| field.name.eq_ignore_ascii_case(name))
    };
    if has("Transfer-Encoding") || has("Expect") {
        return Err(problem(400, "The console requires a fixed-length request body.").boxed());
    }
    if !has("Content-Length") {
        return Ok(0);
    }
    let length = header(headers, "Content-Length")
        .filter(|text| text.bytes().all(|byte| byte.is_ascii_digit()))
        .and_then(|text| text.parse::<usize>().ok())
        .ok_or_else(|| problem(400, "Invalid Content-Length.").boxed())?;
    if length > maximum {
        return Err(problem(413, "The request body is too large.").boxed());
    }
    Ok(length)
}

fn header<'a>(headers: &[httparse::Header<'a>], name: &str) -> Option<&'a str> {
    let mut matching = headers
        .iter()
        .filter(|header| header.name.eq_ignore_ascii_case(name));
    let value = std::str::from_utf8(matching.next()?.value).ok()?;
    matching.next().is_none().then_some(value)
}

pub fn http_header(name: &str, value: &str) -> Header {
    Header::from_bytes(name, value).expect("Console HTTP header")
}

struct Connection {
    stream: TcpStream,
    read_end: Instant,
    write_end: Instant,
}

impl Connection {
    fn remaining(end: Instant) -> io::Result<Duration> {
        let remaining = end.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "Console HTTP deadline elapsed",
            ));
        }
        Ok(remaining)
    }
}

impl Read for Connection {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        self.stream
            .set_read_timeout(Some(Self::remaining(self.read_end)?))?;
        self.stream.read(bytes)
    }
}

impl Write for Connection {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.stream
            .set_write_timeout(Some(Self::remaining(self.write_end)?))?;
        self.stream.write(bytes)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.stream.flush()
    }
}

pub(super) fn problem(code: u16, detail: &str) -> HttpResponse {
    json_reply(code, json!({ "detail": detail }))
}

pub(super) fn json_reply(code: u16, body: Value) -> HttpResponse {
    reply(code, "application/json", body.to_string().into_bytes())
}

pub(super) fn reply(code: u16, content_type: &'static str, body: Vec<u8>) -> HttpResponse {
    let mut response = Response::from_data(body).with_status_code(code);
    for header in response_headers(content_type) {
        response.add_header(header);
    }
    response
}

pub(super) fn response_headers(content_type: &'static str) -> Vec<Header> {
    [
        ("Content-Type", content_type),
        ("Cache-Control", "no-store"),
        ("X-Content-Type-Options", "nosniff"),
    ]
    .map(|(name, value)| Header::from_bytes(name, value).expect("Static console header"))
    .into()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_a_complete_reply_after_the_handler_deadline() -> io::Result<()> {
        let listener = TcpListener::bind("127.0.0.1:0")?;
        let address = listener.local_addr()?;
        let timeout = Duration::from_secs(1);
        let worker = thread::spawn(move || {
            serve(
                listener.accept()?.0,
                ListenerConfig {
                    name: "deadline test",
                    authority: &address.to_string(),
                    console_origin: "",
                    instance: "deadline-test",
                    lane: None,
                    same_origin: false,
                    timeout,
                    max_body: 0,
                },
                &mut |_, deadline| {
                    thread::sleep(deadline.saturating_duration_since(Instant::now()));
                    problem(503, "Upstream timed out.").boxed()
                },
            )
        });
        let mut client = TcpStream::connect(address)?;
        client.set_read_timeout(Some(timeout + timeout))?;
        write!(client, "GET / HTTP/1.0\r\nHost: {address}\r\n\r\n")?;
        let mut response = String::new();
        client.read_to_string(&mut response)?;
        worker.join().expect("HTTP worker")?;
        assert!(response.starts_with("HTTP/1.0 503 "), "{response}");
        assert!(response.ends_with(r#"{"detail":"Upstream timed out."}"#));
        Ok(())
    }
}
