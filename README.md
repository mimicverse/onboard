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

To run the robot or simulator, supply matching runtime executables, a deployment
profile, a Skill Library, and the models and geometry it references. See the
[Linux simulation guide](docs/simulation.md) or the [RK3576 assembly guide](docs/assembly.md).

Onboard is licensed under [GPL-3.0-only](LICENSE). The bundled SDK archives include
their own licenses.
