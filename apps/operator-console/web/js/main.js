/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { initMachineAudio } from "./audio.js";
import { initControlPanel } from "./control/panel.js";
import { initMotorCurves } from "./curves.js";
import { initMedia } from "./media.js";
import { initObservations } from "./observations.js";
import { initRecorder } from "./recorder.js";
import { initResetPanel } from "./reset.js";
import { initRobot } from "./robot.js";
import { initRuntimeSupport } from "./runtime.js";
import { initSkillPanel } from "./skill/panel.js";
import { initSystemMonitor } from "./system.js";
import { initTargetPicker } from "./target.js";
import { initVoice } from "./voice.js";

initTargetPicker();
initSystemMonitor();
initResetPanel();
initSkillPanel();
initControlPanel();
initRecorder();
initObservations();
initMotorCurves();
initMachineAudio();
initRuntimeSupport();
initMedia();
initVoice();
initRobot();
