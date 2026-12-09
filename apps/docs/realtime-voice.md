<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Use Assistant voice in the Web Console

Assistant voice is optional. It requires a configured Realtime relay, network access from the relay to its provider, and provider credentials stored by the relay service. Open the Web Console on localhost or over HTTPS and grant browser access to a microphone. The local simulation controls work offline.

<a id="use-assistant-voice"></a>

## Microphone and playback

1. Open the Console on loopback or at its configured HTTPS origin. Turn on **Voice**, allow microphone access and wait for **Listening**.
2. Speak to the assistant and read its reply. When an authorized skill is available, you can also ask to run it. During a walk, ask to change speed, check progress or cancel the run. **You** shows what the provider heard. **Assistant** shows its reply. Open **Voice details** to see which action ran.
3. To hear replies, turn on **Monitor audio** in **Voice details**.

Turning off **Monitor audio** silences playback and leaves the microphone active. Turning off **Voice** releases the microphone and withdraws a pending voice selection. Select **Cancel** to end the current skill. In simulation, **Reset** restores the selected skill’s configured initial pose.

If the browser denies microphone access, allow it in the site settings and select **Voice** again. If local playback fails, check your output device or read the **Assistant** reply in the transcript.

The provider detects when you finish speaking. The last exchange stays on screen until the next turn. Conversation works with the Skill Runtime offline. The Console fits each turn into the relay's 16 KiB command frame. It reserves the active run and its authorized controls first. When the full active description cannot fit, it retains the warning and the available Stop, Cancel and status controls. If this information exceeds the limit, the Console reports the problem and directs you to the Skill panel. Other eligible skills are added in selection ID order up to 32 entries per turn. Body observations and the previous exchange use the remaining space. The Skill panel shows the full local selection. Conversation remains available when Voice has no authorized skills. Voice commands use the same task permissions and device checks as the Skill panel. A zero-speed command keeps the walk active. Check **Run details** for the outcome of a cancellation request.

### What the camera shares

Select **Camera** to preview the configured main stream. That stream uses the deployment’s camera-reader permission. If the local simulation has no main stream, the browser asks for permission to use this computer’s camera. To recover from a denial, allow access in the browser and select **Camera** again.

With **Voice** off, the camera preview stays in the browser. While Voice is listening, **Camera sharing on** shows that the displayed camera is available to the configured voice provider. The relay sends audio first and can then send up to one JPEG per second. Turn off **Camera** for audio only. Turning off Camera or Voice stops new frames from being captured for sharing. Frames already sent can reach the provider.

The provider can also receive available skill descriptions, a summary of the active run, body pose and gravity direction, and the previous turn’s text. The motion session token and device request IDs stay local.

## Build for your target

- **Linux x86-64 simulator.** The standard runtime includes the relay. Pass `--voice-config /path/to/voice.json` to the launcher and supply your provider credential separately. See [Realtime voice settings](../../docs/simulation.md#realtime-voice).

## Configure a directly managed relay

Run `onboard-realtime-relay serve --config <profile.json>` under its dedicated service UID. The version 1 profile requires `socket`, `console_uid`, `endpoint`, `model`, `voice`, `io_timeout_ms`, `turn_timeout_ms` and `max_turns`.

For Alibaba Cloud Model Studio, supply the WSS endpoint approved for the workspace, including `/api-ws/v1/realtime`, and select the model separately. The relay appends the model query parameter and uses the deployment's TLS trust store. Provide the token through the service manager's `qwen-realtime` credential in `$CREDENTIALS_DIRECTORY`. Keep it out of the profile and browser.

Keep the runtime directory private. Give the Console group access to the socket and have the service manager remove the old listener after shutdown. On connection, the Console and relay each verify the other’s UID.

Before startup, run `onboard-realtime-relay check-config --config <profile.json> --service-uid <approved-uid>`. Record the relay’s `config_sha256`. Match its socket path and protocol to the Console’s `realtime_relay` settings. Verify that each service expects the other service’s UID and that the two UIDs are distinct. The offline check reads neither the socket nor the credential.

Connect the Console to the relay with `--realtime-turns <absolute-relay-socket> <relay-uid>`. This opens voice conversation. To enable voice control of skills, configure the authorized Task endpoint and motion actions, then append `<absolute-state-directory> <retained-turns> <retention-ms>` to that option. Give the Console a private, pre-existing state directory for these requests. Retained skill requests let it query the Task Runtime after a lost reply. Once capacity is exhausted, new preparations wait for an entry to age out and for the relay to confirm that its ticket can no longer resolve.

The provider must confirm voice activity detection and mono PCM at 16 kHz input and 24 kHz output. The relay checks the reported output format when the response starts and ends. Dispatch requires a final transcript and a single completed tool call with a supported operation and valid arguments.
