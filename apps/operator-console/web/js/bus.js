/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Explicit cross-panel service registry replacing implicit global callbacks.
 * Every slot carries a safe default so module initialization order cannot throw.
 */
export const services = {
  // Skill panel hooks
  updateSkillActions: () => {},
  hasUnreadableSkillRecord: () => false,
  finishWorldReset: () => {},
  resetOwnedSkill: () => {},
  checkMotionBeforeSwitch: async () => {},
  voiceMotionContext: () => ({ startAvailable: false }),
  runVoiceMotion: () => undefined,

  // Idle simulation reset hooks
  hasResetPanel: () => false,
  updateIdleReset: () => false,
  resetIdleSimulation: null,
  isIdleResetBusy: () => false,
  resetBlocksStart: () => false,

  // Control panel hooks
  controlInUse: () => false,
  getControlSession: () => undefined,
  getJointMode: () => undefined,
  getGimbalMode: () => undefined,
  getObservedBinding: () => undefined,
  hasSelectableMotor: () => false,
  updateObservedJoints: () => {},
  showGimbalMeasurements: () => {},

  // Observation & viewport hooks
  voiceBody: undefined,

  // Media & voice hooks
  stopMainCamera: () => {},
  sampleRobotCamera: null,
  voiceSwitchBlocker: () => undefined,
  showVoiceExecution: () => {},

  // Runtime connection hook
  setConnection: () => {},
};
