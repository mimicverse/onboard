<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# MimicVerse Onboard

Onboard provides the M3.2 Web Console and the tools to assemble a Linux MuJoCo
simulation or an RK3576 board runtime. The Console connects to one target at a time.

[Build the Console and Task CLI](apps/README.md#reference-task-client) using the
[SDK archives included in this repository](build/inputs). [Robot Control](https://github.com/mimicverse/onboard-robot-control)
runs the policies and controls the joints. [Skill Execution](https://github.com/mimicverse/onboard-skill-execution)
runs tasks and manages their lifecycle.

To assemble a custom target, supply matching runtime executables, a deployment
profile, a Skill Library, and the referenced models and geometry. See the
[Linux simulation guide](docs/simulation.md) or the [RK3576 assembly guide](docs/assembly.md).

## Linux MuJoCo

- [Run on Linux](https://github.com/mimicverse/onboard/releases/latest) to use the prebuilt x86-64 runtime with four start profiles and a local Web Console.
- [Standalone models](https://github.com/mimicverse/onboard/releases/tag/m3-linux-v0.1.0) for URDF, MJCF, and ONNX archives.
- [Build from source](docs/simulation.md#build-from-source) to compile the matching programs and launch the simulator with approved inputs.

Onboard is licensed under [GPL-3.0-only](LICENSE). The bundled SDK archives include
their own licenses.

## Contributing

[Contribution guide](CONTRIBUTING.md)
