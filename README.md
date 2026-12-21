<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Onboard (`v0.6.0`)

Onboard assembles the `v0.6.0` runtime, pure-Rust desktop MuJoCo simulation, atomic offline deployer, and operator applications of the Gorino Robotics Suite. Real-robot builds package four hardware-neutral binaries (`robot-core`, `robot-app`, `onboard-realtime-relay`, `onboard-deploy`, plus optional isolated `agent-host`) with zero simulation bytes verified across all five layers of [`build/verify_zero_sim.py`](build/verify_zero_sim.py).

## Quick Links

| Goal | Document |
| --- | --- |
| Run pure-Rust MuJoCo desktop simulation (`sim-launch`) | [`docs/simulation.md`](docs/simulation.md#quickstart) |
| Test `.skill` bundles locally & deploy offline board releases | [`docs/adding-skills.md`](docs/adding-skills.md) |
| Applications, IPC sockets, 3D layers & Zero-Sim packaging | [`apps/README.md`](apps/README.md) |
| Configure Realtime Voice (`onboard-realtime-relay`) | [`apps/docs/realtime-voice.md`](apps/docs/realtime-voice.md) |
| Run end-to-end software acceptance checks | [`apps/docs/software-acceptance.md`](apps/docs/software-acceptance.md) |

## Suite Topology

`onboard` builds cleanly against the four locked `v0.6.0` SDK crate archives published on [Onboard Releases](https://github.com/mimicverse/onboard/releases) (`onboard-hardware-sdk`, `onboard-skill-sdk`, `onboard-robot-control-sdk`, `onboard-robot-control-policy`); `robot-app` loads `.skill` catalogs directly in-process via `onboard-skill-sdk`.

Standalone clones without private sibling checkouts first download the five `v0.6.0` Release files (four `.crate` archives + `SHA256SUMS`) and unpack them into a gitignored `.cargo/config.toml`:

```sh
python3 -B build/package_sdks.py unpack \
  --sdk-dir <SDK_RELEASE_DIR> \
  --dest .sdk-cache \
  --write-cargo-config .cargo/config.toml
```

| Component | License | Role |
| --- | --- | --- |
| [`onboard`](https://github.com/mimicverse/onboard) | `GPL-3.0-only` | Operator app (`robot-app`), Realtime Voice relay, offline deployer (`onboard-deploy`), and pure-Rust MuJoCo simulation |
| [`onboard-robot-control`](https://github.com/mimicverse/onboard-robot-control) | `GPL-3.0-only` | Hardware-neutral 50 Hz hard real-time motion controller (`robot-core`), safety supervisor, and ONNX policy engine |
| `onboard-hardware-sdk` (`v0.6.0` crate) | `GPL-3.0-only` | Hardware-neutral wire contracts (`hal_rt`, `hal_media`, `ActiveRelease`, transport, clocks) |
| `onboard-skill-sdk` (`v0.6.0` crate) | `GPL-3.0-only` | Open `.skill` bundle format, declarative policy schema, and in-process catalog loader |
| Board HAL / Media services (`onboard-hal.service`, `onboard-media.service`) | `GPL-3.0-only` | Target-board HAL and media daemons implementing the `hal_rt` / `hal_media` wire contracts |

## License & Contributing

Licensed under [GPL-3.0-only](LICENSE) (third-party runtimes carry their own licenses). See [CONTRIBUTING.md](CONTRIBUTING.md) for cross-repository submission rules.
