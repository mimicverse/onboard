<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Onboard

<a id="m32-onboard"></a>

Onboard assembles the runtime and applications of the Gorino Robotics Suite. A target profile binds Skill Execution and Robot Control to the device backend, permissions and sensors for a MuJoCo simulation or a physical robot. Applications use the same Task API across targets.

<a id="linux-mujoco"></a>

Check [Onboard releases](https://github.com/mimicverse/onboard/releases/latest) for available downloads. If you have the Linux runtime, [run a skill from the Web Console](docs/simulation.md#use-the-web-console).

<a id="working-on-m32"></a>

## Where to work

### Onboard

The [Web Console, Task CLI and Recorder](apps/README.md) connect to the services selected for a target. Choose a [simulation profile](docs/simulation.md#simulation-profile) for MuJoCo or use the [board assembly guide](docs/assembly.md) with approved RK3576 inputs.

### Robot Control

Robot Control grants access to a device, enforces motion limits and deadlines, and records when the device is handed back. [Robot Control repository](https://github.com/mimicverse/onboard-robot-control)

### Skill Execution

Skill Execution owns tasks and their revisions. Each run records the program’s output and an independent verdict on its observed effect. [Skill Execution repository](https://github.com/mimicverse/onboard-skill-execution)

Onboard is licensed under [GPL-3.0-only](LICENSE). The bundled SDK archives include
their own licenses.
