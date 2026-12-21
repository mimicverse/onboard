// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Integration tests for `onboard-realtime-relay` protocol handshake and profile validation.

use std::{path::PathBuf, time::Duration};

use onboard_realtime_relay::{
    config::{Profile, resolve_os_user_uid_from_passwd_str},
    credential::validate_credential_metadata,
    proxy::{encode_audio_delta_frame, extract_audio_delta_response_id, validate_stream_handshake},
};
use onboard_realtime_wire::{STREAM_VERSION, decode_tagged_pcm16};
use serde_json::json;
use tokio::{io::AsyncWriteExt, net::UnixStream};

#[tokio::test]
async fn rejects_legacy_protocol_versions_and_accepts_onbrts04() {
    for legacy in [b"ONBRTS01", b"ONBRTS02", b"ONBRTS03"] {
        let (mut cli, mut srv) = UnixStream::pair().unwrap();
        cli.write_all(legacy).await.unwrap();
        assert!(
            validate_stream_handshake(&mut srv, Duration::from_millis(200))
                .await
                .is_err()
        );
    }
    let (mut cli, mut srv) = UnixStream::pair().unwrap();
    cli.write_all(STREAM_VERSION).await.unwrap();
    validate_stream_handshake(&mut srv, Duration::from_millis(200))
        .await
        .expect("ONBRTS04 handshake");
}

#[test]
fn profile_validates_uids_and_wss_scheme() {
    let mut p = Profile {
        version: 1,
        socket: PathBuf::from("/run/onboard-relay/relay.sock"),
        console_uid: Some(1000),
        console_user: None,
        endpoint: "wss://realtime.example/v1".into(),
        credential_name: None,
        io_timeout_ms: 5000,
        max_connections: 8,
    };
    assert!(p.validate(1001).is_ok());
    assert!(p.validate(1000).is_ok());
    // Distinct-UID enforcement on real hardware rejects same-UID fail-closed.
    assert!(p.validate_with_options(1001, true).is_ok());
    assert!(p.validate_with_options(1000, true).is_err());
    assert!(p.validate(u32::MAX).is_err());
    p.console_uid = Some(u32::MAX);
    assert!(p.validate(1001).is_err());
    // Mutually exclusive console_uid vs console_user.
    p.console_uid = Some(1000);
    p.console_user = Some("root".into());
    assert!(p.validate(1001).is_err());
    p.console_uid = None;
    p.console_user = None;
    assert!(p.validate(1001).is_err());
    p.console_user = Some("root".into());
    assert_eq!(p.validate_with_options(1001, true).unwrap(), 0);
    p.console_user = None;
    p.console_uid = Some(1000);
    p.endpoint = "ws://insecure.example/v1".into();
    assert!(p.validate(1001).is_err());

    // Round 5 per-field validation errors (no opaque single error string).
    p.endpoint = "wss://realtime.example/v1".into();
    p.version = 2;
    assert!(
        p.validate(1001)
            .unwrap_err()
            .to_string()
            .contains("version")
    );
    p.version = 1;
    p.max_connections = 0;
    assert!(
        p.validate(1001)
            .unwrap_err()
            .to_string()
            .contains("max_connections")
    );
    p.max_connections = 8;
    p.io_timeout_ms = 0;
    assert!(
        p.validate(1001)
            .unwrap_err()
            .to_string()
            .contains("io_timeout_ms")
    );
    p.io_timeout_ms = 5000;
    p.socket = PathBuf::from("relative/relay.sock");
    assert!(
        p.validate(1001)
            .unwrap_err()
            .to_string()
            .contains("absolute")
    );
}

#[test]
fn version_flag_prints_single_version_without_duplication() {
    let bin = env!("CARGO_BIN_EXE_onboard-realtime-relay");
    let out = std::process::Command::new(bin)
        .arg("--version")
        .output()
        .expect("run --version");
    assert!(out.status.success());
    let stdout = String::from_utf8_lossy(&out.stdout);
    let expected = format!("onboard-realtime-relay {}", env!("CARGO_PKG_VERSION"));
    assert_eq!(stdout.trim(), expected);
}

#[test]
fn audio_delta_encodes_tagged_response_id_and_drops_untagged_fail_closed() {
    let top = json!({
        "type": "response.audio.delta",
        "response_id": " resp-top ",
        "delta": "AAAA"
    });
    assert_eq!(extract_audio_delta_response_id(&top), "resp-top");
    let encoded_top = encode_audio_delta_frame(&top, b"\x01\x02\x03\x04").expect("tagged");
    assert_eq!(
        decode_tagged_pcm16(&encoded_top),
        Some(("resp-top", &b"\x01\x02\x03\x04"[..]))
    );

    let nested = json!({
        "type": "response.audio.delta",
        "response": { "id": "resp-nested" },
        "delta": "AAAA"
    });
    assert_eq!(extract_audio_delta_response_id(&nested), "resp-nested");
    let encoded_nested = encode_audio_delta_frame(&nested, b"\x05\x06").expect("tagged");
    assert_eq!(
        decode_tagged_pcm16(&encoded_nested),
        Some(("resp-nested", &b"\x05\x06"[..]))
    );

    let untagged = json!({
        "type": "response.audio.delta",
        "delta": "AAAA"
    });
    assert_eq!(extract_audio_delta_response_id(&untagged), "");
    assert_eq!(encode_audio_delta_frame(&untagged, b"\x01\x02"), None);
}

#[test]
fn credential_metadata_accepts_systemd_root_readonly_and_owner_private_and_rejects_unsafe_modes() {
    // Owner-private 0700 / 0600 accepted anywhere.
    assert!(validate_credential_metadata(false, 1002, 1002, 0o40700, "dir").is_ok());
    assert!(validate_credential_metadata(false, 1002, 1002, 0o100600, "file").is_ok());
    // Owner with group/world bits rejected.
    assert!(validate_credential_metadata(false, 1002, 1002, 0o100640, "file").is_err());
    assert!(validate_credential_metadata(false, 1002, 1002, 0o40750, "dir").is_err());

    // Real systemd LoadCredential= root:root read-only 0550/0440 under /run/credentials/ accepted!
    assert!(validate_credential_metadata(true, 1002, 0, 0o40550, "dir").is_ok());
    assert!(validate_credential_metadata(true, 1002, 0, 0o100440, "file").is_ok());
    assert!(validate_credential_metadata(true, 1002, 0, 0o100400, "file").is_ok());

    // World-accessible or writable root-owned credentials rejected fail-closed!
    assert!(validate_credential_metadata(true, 1002, 0, 0o100444, "file").is_err());
    assert!(validate_credential_metadata(true, 1002, 0, 0o100640, "file").is_err());
    assert!(validate_credential_metadata(true, 1002, 0, 0o40750, "dir").is_err());
    // Root-owned outside /run/credentials/ rejected fail-closed!
    assert!(validate_credential_metadata(false, 1002, 0, 0o100440, "file").is_err());
    // Foreign non-root UID always rejected.
    assert!(validate_credential_metadata(true, 1002, 1003, 0o100400, "file").is_err());

    // Pure /etc/passwd lookup sanity check.
    let passwd = "root:x:0:0:root:/root:/bin/bash\nonboard-app:x:991:991::/:/sbin/nologin\n";
    assert_eq!(
        resolve_os_user_uid_from_passwd_str(passwd, "onboard-app").unwrap(),
        991
    );
    assert!(resolve_os_user_uid_from_passwd_str(passwd, "missing").is_err());
}
