<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Onboard

<a id="onboard"></a>

Onboard assembles the runtime and applications of the Gorino Robotics Suite. A target profile connects Skill Execution and Robot Control to a device backend. The public Linux x86-64 runtime uses MuJoCo.

<a id="linux-mujoco"></a>

- [Run Onboard](docs/simulation.md#run-on-linux) in MuJoCo. Download the runtime and its matching instructions from [Onboard Releases](https://github.com/mimicverse/onboard/releases).
- [Add or replace a skill](docs/adding-skills.md) using `--models-dir` or pure profile configuration.
- [See how Onboard fits together](#where-to-work).

<a id="working-on-onboard"></a>

## Where to work

### Onboard

The [target profile](docs/simulation.md#simulation-profile) selects services and permissions. The Web Console and Task CLI use the same Task API. The Console also shows motion controls and sensor readings for the selected target. The [application integration guide](apps/README.md) covers additional applications and configurations.

### Robot Control

Robot Control grants access to a device, enforces motion limits and deadlines, and records when the device is handed back. [Robot Control repository](https://github.com/mimicverse/onboard-robot-control)

### Skill Execution

Skill Execution owns tasks and their revisions. Each run records the program’s output and an independent verdict on its observed effect. [Skill Execution repository](https://github.com/mimicverse/onboard-skill-execution)

### Hardware Interface SDK

The hardware-agnostic Rust observation, command, and local provider wire contracts (`onboard-hardware-sdk`, licensed under Apache-2.0) are published as a versioned `.crate` archive with each [Onboard Release](https://github.com/mimicverse/onboard/releases).

Onboard is licensed under [GPL-3.0-only](LICENSE). SDK archives carry their own licenses.

## Contributing

[Contribution guide](CONTRIBUTING.md)
