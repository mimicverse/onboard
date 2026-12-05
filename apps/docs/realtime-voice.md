<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Use Assistant voice in the Web Console

Assistant voice connects the Web Console to a Realtime provider through a local relay. It needs a network connection and provider credentials. Keyboard and motion controls also work offline.

<a id="use-assistant-voice"></a>

## Microphone and playback

1. Open the Console on loopback or at its configured HTTPS origin. Turn on **Voice**, allow microphone access and wait for **Listening**.
2. Ask to run an available skill. During a walk, ask to change speed, check progress or cancel the run. **You** shows what the provider heard. **Assistant** shows its reply. Open **Voice details** to see which action ran.
3. To hear replies, turn on **Monitor audio** in **Voice details**.

Turning off **Monitor audio** silences playback and leaves the microphone active. Turning off **Voice** releases the microphone and withdraws a pending voice selection. To end an active skill, select **Cancel skill**.

The provider detects when you finish speaking. The last exchange stays on screen until the next turn. Voice uses the installed skill and the current run. Robot Control checks the starting pose. A zero-speed command keeps the walk active. Check **Run details** for the outcome of a cancellation request.

### What the camera shares

A preview stays in the tab until you enable both voice and the Assistant camera. Look for **Camera sharing on**. During that turn, the relay can send microphone audio and up to one JPEG per second from the camera on screen. It sends audio first and discards stale frames. Turning either control off or losing the feed clears unsent images. Simulation sensor previews are separate.

## Build for your target

- **Linux x86-64 simulator.** Build the relay from the Console’s source revision. In an extracted runtime, read `executables.console.source_commit` in `release.json`. For a new installation, use the revision on the [current Onboard release](https://github.com/mimicverse/onboard/releases/latest). Configure the [Realtime voice profile](../../docs/simulation.md#realtime-voice) so the launcher starts the relay under its assigned UID.
- **RK3576 board.** Build `onboard-realtime-relay` with `apps/build/arm64.sh`, using the same linker and sysroot as the Console.

## Configure a directly managed relay

Run `onboard-realtime-relay serve --config <profile.json>` under its dedicated service UID. The version 1 profile requires `socket`, `console_uid`, `endpoint`, `model`, `voice`, `io_timeout_ms`, `turn_timeout_ms` and `max_turns`.

For Alibaba Cloud Model Studio, supply the WSS endpoint approved for the workspace, including `/api-ws/v1/realtime`, and select the model separately. The relay appends the model query parameter and uses the deployment's TLS trust store. Provide the token through the service manager's `qwen-realtime` credential in `$CREDENTIALS_DIRECTORY`. Keep it out of the profile and browser.

Keep the runtime directory private. Give the Console group access to the socket and have the service manager remove the old listener after shutdown. On connection, the Console and relay each verify the other’s UID.

Before startup, run `onboard-realtime-relay check-config --config <profile.json> --service-uid <approved-uid>`. Record the relay’s `config_sha256`. Match its socket path and protocol to the Console’s `realtime_relay` settings. Verify that each service expects the other service’s UID and that the two UIDs are distinct. The offline check reads neither the socket nor the credential.

Enable the Console panel with `--motion-actions <absolute-profile>` and `--realtime-turns <absolute-relay-socket> <relay-uid> <absolute-state-directory> <retained-turns> <retention-ms>`. Give the Console a private, pre-existing state directory. Retained requests let it query the Task Runtime after a lost reply. Once capacity is exhausted, new preparations wait for an entry to age out and for the relay to confirm that its ticket can no longer resolve.

The provider must confirm voice activity detection and mono PCM at 16 kHz input and 24 kHz output. The relay checks the reported output format when the response starts and ends. Dispatch requires a final transcript and a single completed tool call with a supported operation and valid arguments.
