<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Use Assistant voice in the Web Console

Assistant voice is optional. It requires a configured Realtime relay, network access from the relay to its provider, and provider credentials stored by the relay service. Open the Web Console on localhost or over HTTPS and grant browser access to a microphone. Local simulation controls work offline.

## 3-step Voice Quickstart

On a deployed robot with `onboard-realtime-relay` included in the profile, all endpoint, model, voice, socket, and UID settings are pre-wired — you only supply **one API key**:

1. **Provision the API key** (stored strictly outside the profile and browser):
   ```sh
   sudo install -d -m 0700 /etc/onboard/credentials
   printf '%s' "$REALTIME_API_KEY" | sudo install -m 0600 /dev/stdin /etc/onboard/credentials/realtime-api-token
   ```
2. **Start or reload the relay and Console**:
   ```sh
   sudo systemctl restart onboard-realtime-relay.service onboard-console.service
   ```
3. **Open the Web Console in a secure context** (`http://localhost:8088` via SSH/ADB forward, or your configured `https://` origin), select **Assistant → Voice**, allow microphone access, and wait for **Listening**.

<a id="use-assistant-voice"></a>

## Full-duplex voice, barge-in, and playback

1. Open the Console on loopback or at its configured HTTPS origin. Select **Voice**, allow microphone access, and wait for **Listening**.
2. Speak naturally over the single full-duplex WebSocket stream (`/api/realtime/ws`). The Console streams 16 kHz mono PCM16 audio up to the relay and plays 24 kHz mono PCM16 assistant audio back as it arrives.
3. Speaking while the assistant is replying triggers instant barge-in: the Console stops local playback immediately and the relay cancels the active upstream response.
4. **You** shows what the provider heard. **Assistant** shows its reply. Open **Voice details** to mute or unmute **Monitor audio**, send an optional text message over the same live stream, and inspect the latest **Model action** and **Execution feedback**.

Turning off **Monitor audio** mutes local speaker playback while keeping the microphone and live stream active. Turning off **Voice** closes the WebSocket session, releases the microphone, retires pending voice tickets, and releases any voice-held motor or gimbal control lease.

If the browser denies microphone access, allow it in site settings and select **Voice** again. If local audio playback fails, check your output device or read the **Assistant** reply in the transcript.

## Closed-loop tools and safety boundaries

Conversation works even when the Skill Runtime is offline. On session open and whenever motion state changes, the Console sends a fresh context update fitting within the relay's 16 KiB command frame. Active runs and their protective controls (`Stop`, `Cancel`, and status) are reserved first, followed by eligible skills in selection ID order (up to 32 per update), with body observations and the previous turn using remaining space.

When authorized by the deployment, the single full-duplex stream supports closed-loop execution and `function_call_output` feedback for:

- **Skill and locomotion tools** (dispatched through the browser's authorized motion session with the same task permissions and device checks as the Skill panel): start an authorized skill, adjust walk velocity within active walk bounds, stop a walk (zero velocity while staying active), query active skill status, or cancel the active skill.
- **Direct hardware and console tools** (executed on the Console server with automatic feedback to both the assistant and the **Voice details** panel): `emergency_stop`, `read_system_status`, `read_tactile`, `camera_snapshot` (exposed only when a deployment server camera is configured; captures a live JPEG frame from MJPEG server camera streams—hardware H.264/H.265 preview is fMP4-only—and dispatches it to the active Realtime stream while surfacing explicit snapshot errors, without claiming synchronous provider image acceptance), `motor_jog`, `motor_release`, `gimbal_point`, `gimbal_home`, and `gimbal_calibrate`. Motor and gimbal voice actions respect Emergency Stop latching, configured joint limits, and active operator control grants without preempting manual control.

### What the camera shares

Select **Camera** to preview the configured main stream. That stream uses the deployment’s camera-reader permission. If local simulation has no main stream, the browser asks for permission to use this computer’s camera. To recover from a denial, allow access in the browser and select **Camera** again.

With **Voice** off, the camera preview stays in the browser. While Voice is active, **Camera sharing on** indicates that the displayed camera is being sampled and sent over the active Voice WebSocket. The relay prioritizes audio and forwards up to one JPEG per second. Turning off **Camera** or **Voice** immediately stops browser frame capture, advances the stream's camera generation (or marks the stream closed), and blocks queued, cross-batch, or send-waiting frames and snapshots in the Console and relay before WebSocket frame queuing (`start_send`)—continuously draining client revocations ahead of outbound queue backpressure and failing closed if control backlog prevents confirming freshness; bytes already written into the upstream TLS/TCP socket buffer before revocation arrives cannot be un-sent.

The provider can also receive available skill descriptions, a summary of the active run, body pose and gravity direction, and the previous turn’s text. Motion session tokens, device request IDs, raw device denial reasons, and internal diagnostics stay local to the Console and are never forwarded to external Realtime providers.

## Build for your target

- **Linux x86-64 simulator.** The standard runtime includes `onboard-realtime-relay`. Pass `--voice-config /path/to/voice.json` to the launcher and supply your provider credential separately. See [Realtime voice settings](../../docs/simulation.md#realtime-voice).

## Configure a directly managed relay

Run `onboard-realtime-relay serve --config <profile.json>` under its dedicated service UID. The version 1 profile requires `socket`, `console_uid`, `endpoint`, `model`, `voice`, `io_timeout_ms`, and `max_turns`.

Supply the approved Realtime WebSocket endpoint (`wss://...`), model, voice, and optional ASR model in the profile. The relay appends the `model` query parameter and uses the deployment's TLS trust store. Provide the API token through the service manager's `realtime-api-token` credential in `$CREDENTIALS_DIRECTORY`. Keep it out of the profile and browser.

Keep the runtime directory private. Give the Console group access to the socket and have the service manager remove the old listener after shutdown. On connection, the Console and relay verify each other’s peer UID and perform the `ONBRTS02` full-duplex stream handshake.

Before startup, run `onboard-realtime-relay check-config --config <profile.json> --service-uid <approved-uid>`. Record the relay’s `config_sha256`. Match its socket path and protocol (`ONBRTS02`) to the Console’s `realtime_relay` settings. Verify that each service expects the other service’s UID and that the two UIDs are distinct. The offline check reads neither the socket nor the credential.

Connect the Console to the relay in its `console-config-v1` JSON config (`realtime.relay_socket` and `realtime.relay_uid`). This opens full-duplex voice conversation and any configured direct hardware tools. To also enable voice control of skills, configure `task.socket`, `task.motion_actions`, `task.assistant_descriptions`, and `realtime.history` (`directory`, `capacity`, `retention_ms`). Give the Console a private, pre-existing state directory for retained skill requests so it can query the Task Runtime after a lost reply.

The provider must confirm voice activity detection and mono PCM at 16 kHz input and 24 kHz output. The relay checks the reported output format on every response start and completion, suppresses tool calls from superseded or barge-in-cancelled responses, and forwards only validated tool calls matching the active context.
