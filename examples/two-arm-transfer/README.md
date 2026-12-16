<!--
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
-->

# Two-arm transfer in MuJoCo

A fixed-base robot must lift a free 65 g parcel between its wrists and release
it inside the green zone. Contact friction supports the parcel. This standalone
example uses [Onboard v0.5.0](https://github.com/mimicverse/onboard/releases/tag/v0.5.0)
geometry and Python libraries. It starts no services and has no device connection.

## Run the regression

On Linux x86-64, verify and extract the release archive. From this directory run

```sh
export ONBOARD_RUNTIME=/path/to/onboard-simulation
PYTHONPATH="$ONBOARD_RUNTIME/python" OPENBLAS_NUM_THREADS=1 python3.12 -B regression.py
```

Both starting sides must pass at three input cadences and after a correction.
Pushing, dropping, retaining the grip, returning to the start and slipping must fail.

## Desktop integration

Import `Transfer` from `transfer`. Create `task = Transfer(side=1)` or use
`side=-1` to mirror the goal.
A viewer can render `task.m` and `task.d` with the `eyes`, `wide` and
`plan` cameras. Call `task.move(key, draw)` once per input. W/S, A/D and E/Q move
both wrists by 15 mm along forward, left and up axes and their opposites.
F closes and R opens. Pass lowercase keys. Call `task.advance(50)` between
inputs for 50 ms of physics.

For a Skydive trial, expose only the camera image and controls to the operator.
Verify desktop interaction separately from `task.delivered`. The regression exercises
physics only and does not invoke Skydive.

Delivery requires both wrists in contact above 10 mm for 300 ms, a peak above
25 mm and at least 60 mm of travel toward the goal during that lift. Land fully
inside the zone before opening. The box must stay upright and still for 500 ms
with only the table touching it. Times use the simulation clock.
