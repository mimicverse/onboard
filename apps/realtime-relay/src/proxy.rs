// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Stateless `ONBRTS04` Unix stream <-> upstream `wss://` Realtime bridge (`onboard-realtime-relay`).

use std::{fs, os::unix::fs::PermissionsExt, sync::Arc, time::Duration};

use anyhow::{Context, Result, bail, ensure};
use base64::{Engine as _, engine::general_purpose::STANDARD as B64};
use futures_util::{SinkExt, StreamExt, future::select_ok};
use onboard_realtime_wire::{
    FRAME_CLIENT_JSON, FRAME_CLIENT_PCM16, FRAME_SERVER_JSON, FRAME_SERVER_PCM16_TAGGED,
    STREAM_VERSION, StreamFrameDecoder, encode_stream_header, encode_tagged_pcm16,
};
use serde_json::{Value, json};
use tokio::{
    io::{AsyncReadExt, AsyncWrite, AsyncWriteExt},
    net::{TcpStream, UnixListener, UnixStream, lookup_host},
    sync::{Semaphore, mpsc},
    time::timeout,
};
use tokio_tungstenite::{
    client_async_tls_with_config,
    tungstenite::{Message, client::IntoClientRequest, http::HeaderValue},
};

use crate::{config::Profile, credential::load_private_credential};

/// Backoff after transient listener accept errors.
const ACCEPT_RETRY_BACKOFF: Duration = Duration::from_millis(20);

struct RelayUpstream {
    endpoint: String,
    secret: String,
    io: Duration,
}

async fn write_unix_frame<W: AsyncWrite + Unpin>(
    stream: &mut W,
    kind: u8,
    payload: &[u8],
    io: Duration,
) -> Result<()> {
    let hdr = encode_stream_header(kind, payload.len())
        .ok_or_else(|| anyhow::anyhow!("frame exceeds maximum allowed size"))?;
    timeout(io, async {
        stream.write_all(&hdr).await?;
        stream.write_all(payload).await?;
        stream.flush().await
    })
    .await??;
    Ok(())
}

pub async fn validate_stream_handshake(stream: &mut UnixStream, io: Duration) -> Result<()> {
    let mut version = [0u8; STREAM_VERSION.len()];
    timeout(io, stream.read_exact(&mut version)).await??;
    ensure!(
        &version == STREAM_VERSION,
        "Unsupported Realtime relay protocol version"
    );
    Ok(())
}

fn sanitize_error_message(err: &anyhow::Error, secret: &str) -> String {
    let raw = format!("{err:#}");
    if !secret.is_empty() && raw.contains(secret) {
        raw.replace(secret, "[REDACTED]")
    } else {
        raw
    }
}

/// Extracts a non-empty response identifier from an upstream `response.audio.delta` event,
/// supporting both top-level `response_id` and nested `/response/id`.
pub fn extract_audio_delta_response_id(val: &Value) -> &str {
    val.get("response_id")
        .or_else(|| val.pointer("/response/id"))
        .and_then(|v| v.as_str())
        .map(str::trim)
        .unwrap_or("")
}

/// Encodes an upstream `response.audio.delta` PCM chunk into a `FRAME_SERVER_PCM16_TAGGED`
/// payload, returning `None` (fail-closed drop) when `response_id` is missing/empty.
pub fn encode_audio_delta_frame(val: &Value, pcm: &[u8]) -> Option<Vec<u8>> {
    let response_id = extract_audio_delta_response_id(val);
    if response_id.is_empty() {
        return None;
    }
    encode_tagged_pcm16(response_id, pcm)
}

/// Races all DNS-resolved addresses (IPv4 + IPv6) so a blackholed AAAA record never
/// stalls connection establishment behind `io_timeout_ms`.
async fn connect_tcp_dual_stack(
    uri: &tokio_tungstenite::tungstenite::http::Uri,
) -> Result<TcpStream> {
    let host = uri.host().context("upstream WSS URI missing host")?;
    let port = uri.port_u16().unwrap_or_else(|| match uri.scheme_str() {
        Some("wss") => 443,
        _ => 80,
    });
    let addrs: Vec<_> = lookup_host((host, port))
        .await
        .with_context(|| format!("DNS lookup failed for {host}:{port}"))?
        .collect();
    ensure!(
        !addrs.is_empty(),
        "DNS returned no addresses for {host}:{port}"
    );
    let attempts: Vec<_> = addrs
        .into_iter()
        .map(|addr| Box::pin(TcpStream::connect(addr)))
        .collect();
    let (stream, _) = select_ok(attempts)
        .await
        .with_context(|| format!("TCP connect failed for all addresses of {host}:{port}"))?;
    let _ = stream.set_nodelay(true);
    Ok(stream)
}

fn client_frame_to_message(kind: u8, payload: Vec<u8>) -> Result<Message> {
    match kind {
        FRAME_CLIENT_JSON => {
            let text = String::from_utf8(payload).context("non-UTF8 client JSON frame")?;
            Ok(Message::Text(text.into()))
        }
        FRAME_CLIENT_PCM16 => {
            let msg = json!({
                "type": "input_audio_buffer.append",
                "audio": B64.encode(&payload),
            })
            .to_string();
            Ok(Message::Text(msg.into()))
        }
        _ => bail!("unsupported client frame kind {kind}"),
    }
}

async fn forward_upstream_text<W: AsyncWrite + Unpin>(
    client: &mut W,
    text: &str,
    io: Duration,
) -> Result<()> {
    if let Ok(val) = serde_json::from_str::<Value>(text)
        && val.get("type").and_then(|v| v.as_str()) == Some("response.audio.delta")
        && let Some(delta_b64) = val.get("delta").and_then(|v| v.as_str())
        && let Ok(pcm) = B64.decode(delta_b64)
    {
        if let Some(tagged) = encode_audio_delta_frame(&val, &pcm) {
            write_unix_frame(client, FRAME_SERVER_PCM16_TAGGED, &tagged, io).await?;
        }
        return Ok(());
    }
    write_unix_frame(client, FRAME_SERVER_JSON, text.as_bytes(), io).await
}

async fn proxy_connection(client: &mut UnixStream, upstream: &RelayUpstream) -> Result<()> {
    validate_stream_handshake(client, upstream.io).await?;

    let mut req = upstream.endpoint.as_str().into_client_request()?;
    let bearer = HeaderValue::from_str(&format!("Bearer {}", upstream.secret))
        .context("format Authorization header")?;
    req.headers_mut().insert("Authorization", bearer);
    let uri = req.uri().clone();
    let (ws, _) = timeout(upstream.io, async {
        let tcp = connect_tcp_dual_stack(&uri).await?;
        client_async_tls_with_config(req, tcp, None, None)
            .await
            .context("upstream WSS TLS handshake failed")
    })
    .await
    .context("upstream WSS connect timeout")??;

    // Split BOTH WebSocket and UnixStream into independent full-duplex halves so uplink
    // audio backpressure / TCP Send-Q congestion NEVER head-of-line blocks downlink TTS reads.
    let (mut ws_tx, mut ws_rx) = ws.split();
    let (mut client_rx, mut client_tx) = client.split();
    let (pong_tx, mut pong_rx) = mpsc::channel::<Vec<u8>>(8);
    let io_timeout = upstream.io;

    let uplink = async move {
        let mut decoder = StreamFrameDecoder::new();
        let mut buf = [0u8; 8192];
        loop {
            tokio::select! {
                biased;
                Some(pong) = pong_rx.recv() => {
                    timeout(io_timeout, ws_tx.send(Message::Pong(pong.into()))).await??;
                }
                n_res = client_rx.read(&mut buf) => {
                    let n = n_res?;
                    if n == 0 {
                        let _ = timeout(io_timeout, ws_tx.send(Message::Close(None))).await;
                        let _ = timeout(io_timeout, ws_tx.close()).await;
                        return Ok::<(), anyhow::Error>(());
                    }
                    decoder.push(&buf[..n]);
                    while let Some((kind, payload)) =
                        decoder.next_frame().map_err(anyhow::Error::msg)?
                    {
                        let msg = client_frame_to_message(kind, payload)?;
                        timeout(io_timeout, ws_tx.send(msg)).await??;
                    }
                }
            }
        }
    };

    let downlink = async move {
        while let Some(ws_item) = ws_rx.next().await {
            match ws_item {
                Ok(Message::Text(text)) => {
                    forward_upstream_text(&mut client_tx, &text, io_timeout).await?;
                }
                Ok(Message::Ping(p)) => {
                    let _ = pong_tx.try_send(p.to_vec());
                }
                Ok(Message::Close(_)) => break,
                Err(e) => return Err(e.into()),
                _ => {}
            }
        }
        Ok::<(), anyhow::Error>(())
    };

    tokio::select! {
        res = uplink => res,
        res = downlink => res,
    }
}

async fn handle_client_session(mut client: UnixStream, upstream: Arc<RelayUpstream>) {
    if let Err(err) = proxy_connection(&mut client, &upstream).await {
        let msg = sanitize_error_message(&err, &upstream.secret);
        eprintln!("onboard-realtime-relay: session error: {msg}");
        let err_frame = json!({
            "type": "error",
            "error": {
                "message": msg,
            }
        });
        if let Ok(bytes) = serde_json::to_vec(&err_frame) {
            let _ = write_unix_frame(&mut client, FRAME_SERVER_JSON, &bytes, upstream.io).await;
        }
    }
}

pub async fn run(profile: Profile) -> Result<()> {
    let console_uid = profile.resolve_console_uid()?;
    // SAFETY: geteuid has no arguments or writable memory.
    let euid = unsafe { libc::geteuid() };
    let secret = load_private_credential(&profile, euid)?;
    let upstream = Arc::new(RelayUpstream {
        endpoint: profile.endpoint,
        secret,
        io: Duration::from_millis(profile.io_timeout_ms),
    });
    if profile.socket.exists() {
        let _ = fs::remove_file(&profile.socket);
    }
    let listener = UnixListener::bind(&profile.socket).context("bind Realtime relay socket")?;
    fs::set_permissions(&profile.socket, fs::Permissions::from_mode(0o660))?;
    let slots = Arc::new(Semaphore::new(profile.max_connections));

    loop {
        let (socket, _) = match listener.accept().await {
            Ok(accepted) => accepted,
            Err(err)
                if matches!(
                    err.kind(),
                    std::io::ErrorKind::Interrupted
                        | std::io::ErrorKind::WouldBlock
                        | std::io::ErrorKind::ConnectionAborted
                        | std::io::ErrorKind::ConnectionReset
                ) =>
            {
                tokio::time::sleep(ACCEPT_RETRY_BACKOFF).await;
                continue;
            }
            Err(err) => return Err(err.into()),
        };
        if socket
            .peer_cred()
            .is_ok_and(|peer| peer.uid() == console_uid)
            && let Ok(permit) = slots.clone().try_acquire_owned()
        {
            let up = Arc::clone(&upstream);
            tokio::spawn(async move {
                let _permit = permit;
                handle_client_session(socket, up).await;
            });
        }
    }
}
