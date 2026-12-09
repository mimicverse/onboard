/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { initControlPanel } from "./control/panel.js";
import { initMedia } from "./media.js";
import { initObservations } from "./observations.js";
import { initRecorder } from "./recorder.js";
import { initResetPanel } from "./reset.js";
import { initRobot } from "./robot.js";
import { initRuntimeSupport } from "./runtime.js";
import { initSkillPanel } from "./skill/panel.js";
import { initTargetPicker } from "./target.js";
import { initVoice } from "./voice.js";

initTargetPicker();
initResetPanel();
initSkillPanel();
initControlPanel();
initRecorder();
initObservations();
initRuntimeSupport();
initMedia();
initVoice();
initRobot();
