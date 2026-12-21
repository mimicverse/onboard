<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Realtime Voice (`v0.6.0`)

Voice separates credential isolation (`onboard-realtime-relay`, `User=onboard-relay`, stateless `ONBRTS04` TLS/WSS proxy with zero HAL/core/recordings access) from robot safety enforcement (`robot-app`, `User=onboard-app`, same-origin `GET /api/voice/ws`, in-process `onboard-skill-sdk` catalog projection, and 16 kHz mono PCM16 `/voice-capture.js` AudioWorklet capture).

## Quickstart

1. Provision `/etc/onboard/relay-config.json` (see [Relay Configuration](#relay-configuration-onbrts04) below) and the provider API key (`root`-owned `0700` dir / `0600` file, injected via systemd `LoadCredential=realtime-api-token`):
   ```sh
   sudo install -d -m 0700 /etc/onboard/credentials
   printf '%s' "$REALTIME_API_KEY" | sudo install -m 0600 /dev/stdin /etc/onboard/credentials/realtime-api-token
   ```
2. Restart services:
   ```sh
   sudo systemctl restart onboard-realtime-relay.service robot-app.service
   ```
3. Open the Web UI (`http://127.0.0.1:8088` or HTTPS origin), open **Agent**, toggle **Microphone** / **Speaker** / **Camera** as desired, and click **Connect**.

## Safety & Media Boundaries

- **Hardware-First E-Stop**: Voice `emergency_stop` dispatches directly over `PeerRole::EmergencyOnly` to the HAL daemon before WebSocket notification, guard persistence, or logging.
- **Bounded Turn Budget**: Each user turn caps write steps and reasoning rounds, supports terminal cancellation, and latches E-Stop while keeping `emergency_stop`, `stop_motion`, `skill_stop`, and `skill_cancel` unconditionally reachable.
- **Immutable Turn Binding & Manual Takeover**: Responses bind to `(subject_id, user_turn_id, response_id, context_revision)`; any manual control (`Start`, `Stop`, `Release torque`, `Body joints`, `E-Stop`) immediately preempts all active/in-flight voice turns via `AuthorityGate`.
- **Opt-In Media Streams**: `web_preview`, `ai_vision` (validated by capture-time `camera_gen`), `recorder`, `mic_enabled`, and `speaker_enabled` default off (`POST /api/media/streams`); camera frames come strictly from `hal-media.sock`.

## Relay Configuration (`ONBRTS04`)

Validate `/etc/onboard/relay-config.json` offline before starting (keys: `version` `1`, `socket` `/run/onboard-relay/relay.sock`, mutually exclusive `console_user` or `console_uid` distinct from relay UID, `endpoint` `wss://...`, `credential_name` `realtime-api-token`, `io_timeout_ms`, `max_connections`):

```sh
/opt/onboard/current/bin/onboard-realtime-relay check-config \
  --config /etc/onboard/relay-config.json \
  --service-uid "$(id -u onboard-relay)" \
  --enforce-distinct-uid
```

Licensed under [GPL-3.0-only](../../LICENSE).
