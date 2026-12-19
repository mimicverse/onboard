// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Thin `robot-app` (`v0.6.0`) entrypoint:
//! - Sole ordinary motion submitter (`App -> Core`) + embedded in-process `onboard-skill-sdk`
//!   catalog verification + dedicated pre-established `EmergencyTrip`-only direct HAL client.
//! - Fail-closed startup when `--hal-socket` cannot pre-establish `EmergencyOnly`.
//! - Zero simulation bytes in `--no-default-features` real ARM64 binary!

use std::sync::Arc;

use anyhow::{Context, Result};
use hyper::{server::conn::http1, service::service_fn};
use hyper_util::rt::TokioIo;
use onboard_hardware_sdk::release::load_active_release;
use onboard_robot_app::{
    agent::spawn_agent_uds_server,
    bootstrap::{AppArgs, AppContext, AppContextConfig},
    ingress::routes::handle_http,
    media::RobotPreview,
    ports::RobotTopology,
    safety::estop::DirectEStopClient,
    voice::process_boot_nonce_hex,
};
use onboard_skill_sdk::{load_skill_catalog, load_skill_catalog_verified};
use serde_json::json;
use tokio::net::TcpListener;

fn load_configured_catalog(
    args: &AppArgs,
) -> Result<Option<onboard_skill_sdk::RuntimeSkillCatalog>> {
    let Some(skills_dir) = args.skills_dir.as_deref() else {
        return Ok(None);
    };
    let catalog = if let Some(rel_path) = args.active_release_path.as_deref() {
        let rel = load_active_release(rel_path)
            .with_context(|| format!("load active release {}", rel_path.display()))?;
        load_skill_catalog_verified(skills_dir, &rel.catalog_digest, rel.catalog_generation)
            .with_context(|| {
                format!(
                    "verify skill catalog {} against ActiveRelease",
                    skills_dir.display()
                )
            })?
    } else {
        load_skill_catalog(skills_dir)
            .with_context(|| format!("load skill catalog {}", skills_dir.display()))?
    };
    Ok(Some(catalog.into_runtime_catalog()))
}

#[tokio::main]
async fn main() -> Result<()> {
    let args = AppArgs::parse_from_env()?;
    args.validate_safety_config()?;
    let topology = RobotTopology::load(args.topology_path.as_deref(), args.limits_path.as_deref())?;
    let resolved_preview_path = args.robot_preview_path.clone().or_else(|| {
        args.topology_path
            .as_deref()
            .and_then(|p| p.parent())
            .map(|dir| dir.join("robot-preview.json"))
            .filter(|candidate| candidate.is_file())
    });
    let robot_preview = resolved_preview_path
        .as_deref()
        .map(RobotPreview::open)
        .transpose()?
        .map(Arc::new);

    if args.check_config {
        let skill_count = load_configured_catalog(&args)?.map_or(0, |c| c.len());
        let base = json!({
            "ok": true,
            "service": "robot-app",
            "version": env!("CARGO_PKG_VERSION"),
            "bind": args.bind.to_string(),
            "read_only": args.read_only,
            "control_hz": topology.control_hz,
            "topology_trusted": topology.trusted,
            "body_joint_count": topology.body_joint_names.len(),
            "gimbal_axis_count": topology.gimbal_axis_count(),
            "skill_count": skill_count,
            "hal_socket_configured": args.hal_socket.is_some(),
            "media_socket_configured": args.media_socket.is_some(),
            "control_socket_configured": args.control_socket.is_some(),
            "relay_socket_configured": args.relay_socket.is_some(),
            "agent_socket_configured": args.agent_socket.is_some(),
            "robot_preview_configured": robot_preview.is_some(),
        });
        let out = args.scene.enrich_check_config(base);
        println!("{out}");
        return Ok(());
    }

    let skill_catalog = load_configured_catalog(&args)?;

    // When --hal-socket is configured, fail startup if pre-established EmergencyOnly fails.
    let estop = match &args.hal_socket {
        Some(path) => DirectEStopClient::connect_preestablished(path, args.expected_hal_uid)?,
        None => DirectEStopClient::disconnected(None),
    };

    let instance_id = format!("robot-app-{}", process_boot_nonce_hex());
    let scene = args.scene.into_gateway();
    let agent_socket = args.agent_socket;
    let expected_agent_uid = args.expected_agent_uid;
    let ctx = AppContext::build(AppContextConfig {
        instance_id,
        estop,
        control_socket: args.control_socket,
        expected_core_uid: args.expected_core_uid,
        media_socket: args.media_socket,
        expected_media_uid: args.expected_media_uid,
        relay_socket: args.relay_socket,
        active_release_path: args.active_release_path,
        skill_catalog,
        topology,
        robot_preview,
        recordings_dir: args.recordings_dir,
        voice_config: args.voice_config,
        scene,
        read_only: args.read_only,
    });
    ctx.spawn_background_loops();
    if let Some(sock_path) = agent_socket {
        spawn_agent_uds_server(
            ctx.agent_server_deps(),
            sock_path.clone(),
            expected_agent_uid,
        )?;
        eprintln!("robot-app agent UDS listening on {}", sock_path.display());
    }

    let listener = TcpListener::bind(args.bind).await?;
    eprintln!(
        "robot-app v{} listening on http://{}",
        env!("CARGO_PKG_VERSION"),
        args.bind
    );

    loop {
        let (stream, peer_addr) = listener.accept().await?;
        let c = Arc::clone(&ctx);
        tokio::spawn(async move {
            let io = TokioIo::new(stream);
            let svc = service_fn(move |req| handle_http(Arc::clone(&c), req, peer_addr));
            let _ = http1::Builder::new()
                .serve_connection(io, svc)
                .with_upgrades()
                .await;
        });
    }
}
