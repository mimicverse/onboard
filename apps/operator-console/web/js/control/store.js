/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import { element } from "../api.js";

export const HEAD_AXIS_SPECS = Object.freeze([
  Object.freeze({ joint: "head_yaw_joint", axis: "Yaw", rangeKey: "yaw_deg" }),
  Object.freeze({ joint: "head_pitch_joint", axis: "Pitch", rangeKey: "pitch_deg" }),
  Object.freeze({ joint: "head_roll_joint", axis: "Roll", rangeKey: "roll_deg" }),
]);
export const HEAD_JOINT_NAMES = new Set(HEAD_AXIS_SPECS.map((spec) => spec.joint));

export const DEG_TO_RAD = Math.PI / 180;
export const RAD_TO_DEG = 180 / Math.PI;

export function headSpecForJoint(joint) {
  return HEAD_AXIS_SPECS.find((spec) => spec.joint === joint);
}

export function applyGimbalModeToStore(store, value, resetInputs = false) {
  store.gimbalMode = value;
  const gc = value?.gimbal_control;
  if (!gc) return;
  const resource = element("gimbal-resource");
  if (resource) resource.textContent = gc.resource;
  const settings = element("gimbal-settings");
  if (settings) settings.open = !gc.roll_deg;
  if (store.dom.gimbalYaw) [store.dom.gimbalYaw.min, store.dom.gimbalYaw.max] = gc.yaw_deg;
  if (store.dom.gimbalPitch) [store.dom.gimbalPitch.min, store.dom.gimbalPitch.max] = gc.pitch_deg;
  if (resetInputs) {
    if (store.dom.gimbalYaw) store.dom.gimbalYaw.value = "";
    if (store.dom.gimbalPitch) store.dom.gimbalPitch.value = "";
  }
}

/**
 * Parse observed joints from either Robot Control `samples` arrays (`[id, name, reading]`)
 * or world-pose `{ [joint]: position_rad }` maps without constructing synthetic tuples.
 */
export function parseObservedJointSamples(samples) {
  const names = [];
  const angles = new Map();
  if (Array.isArray(samples)) {
    for (const sample of samples) {
      if (!Array.isArray(sample)) continue;
      const [, name, reading] = sample;
      if (!name) continue;
      names.push(name);
      const pos = reading?.Measured?.position_rad;
      if (Number.isFinite(pos)) angles.set(name, pos);
    }
  } else if (samples && typeof samples === "object") {
    for (const [name, pos] of Object.entries(samples)) {
      if (!name) continue;
      names.push(name);
      if (Number.isFinite(pos)) angles.set(name, pos);
    }
  }
  return { names, angles };
}

/**
 * Build the single unified motor catalog shown in `#jog-joint` across BOTH simulation
 * (23 body + 3 head axes) and real hardware (23 body + 3 head axes, or read-only body + 3 head axes).
 */
export function buildUnifiedMotorCatalog({ jointMode, gimbalMode, observedJoints = [] }) {
  const entries = [];
  const seen = new Set();

  for (const limit of jointMode?.joint_limits ?? []) {
    if (!limit?.joint || seen.has(limit.joint)) continue;
    seen.add(limit.joint);
    entries.push({
      joint: limit.joint,
      label: limit.joint,
      scope: "joint",
      writable: true,
      min_rad: limit.min_rad,
      max_rad: limit.max_rad,
    });
  }

  const gc = gimbalMode?.gimbal_control;
  if (gc?.roll_deg) {
    for (const spec of HEAD_AXIS_SPECS) {
      const degRange = gc[spec.rangeKey];
      if (!Array.isArray(degRange) || degRange.length !== 2 || seen.has(spec.joint)) continue;
      seen.add(spec.joint);
      entries.push({
        joint: spec.joint,
        label: spec.joint,
        scope: "gimbal",
        axis: spec.axis,
        writable: true,
        min_rad: degRange[0] * DEG_TO_RAD,
        max_rad: degRange[1] * DEG_TO_RAD,
        min_deg: degRange[0],
        max_deg: degRange[1],
      });
    }
  }

  for (const joint of observedJoints) {
    if (!joint || seen.has(joint)) continue;
    seen.add(joint);
    entries.push({
      joint,
      label: `${joint} (read-only)`,
      scope: "observe",
      writable: false,
    });
  }

  return entries;
}

export class ControlStore {
  constructor() {
    this._session = undefined;
    this.availableScopes = [];
    this.scopeStates = {};
    this.jointMode = undefined;
    this.gimbalMode = undefined;
    this.observedBinding = undefined;
    this.observedJoints = [];
    this.observedAngles = new Map();
    this.motorCatalog = [];
    this._gimbalReading = undefined;
    this._gimbalWaiters = new Set();
    this.busy = false;
    this.stopping = false;
    this.opening = false;
    this.loadingCatalog = false;
    this.selectedJoint = undefined;
    this.jointChange = undefined;
    this.sliderRun = undefined;
    this.sliderEpoch = 0;
    this.nextPosition = undefined;
    this.sliderPaused = false;

    this.dom = {
      releaseForm: element("control-release"),
      connect: element("control-connect"),
      send: element("control-send"),
      status: element("control-status"),
      scope: element("control-scope"),
      controlAccess: element("control-scope")?.closest(".control-access"),
      controlSupport: element("control-support"),
      jogJoint: element("jog-joint"),
      jogPosition: element("jog-position"),
      jogTarget: element("jog-target"),
      gimbalTools: element("gimbal-tools"),
      gimbalYaw: element("gimbal-yaw"),
      gimbalPitch: element("gimbal-pitch"),
      teachingAcquire: element("teaching-acquire"),
      gimbalAcquire: element("gimbal-acquire"),
    };
  }

  get session() {
    return this._session;
  }

  set session(value) {
    this._session = value;
    this.notifyGimbalWaiters();
  }

  get gimbalReading() {
    return this._gimbalReading;
  }

  set gimbalReading(value) {
    this._gimbalReading = value;
    this.notifyGimbalWaiters();
  }

  notifyGimbalWaiters() {
    for (const check of [...this._gimbalWaiters]) {
      check();
    }
  }

  /**
   * Event-driven wait for a matching gimbal observation frame (resolves immediately on
   * frame arrival, session change, or preemption without 60 ms polling).
   */
  waitForGimbal(current, predicate, timeoutMs, keepWaiting = () => true) {
    if (this.session !== current || !keepWaiting()) return Promise.resolve(undefined);
    const immediate = this.matchingGimbal(current);
    if (immediate && predicate(immediate)) return Promise.resolve(immediate);
    return new Promise((resolve) => {
      let timer;
      const finish = (value) => {
        clearTimeout(timer);
        this._gimbalWaiters.delete(check);
        resolve(value);
      };
      const check = () => {
        if (this.session !== current || !keepWaiting()) {
          finish(undefined);
          return;
        }
        const frame = this.matchingGimbal(current);
        if (frame && predicate(frame)) finish(frame);
      };
      this._gimbalWaiters.add(check);
      timer = setTimeout(() => finish(undefined), Math.max(0, timeoutMs));
    });
  }

  inUse() {
    return Boolean(
      this.session || this.busy || this.stopping || this.opening || this.jointChange || this.sliderRun,
    );
  }

  hasThreeAxisGimbal() {
    return Boolean(
      this.gimbalMode?.gimbal_control?.roll_deg || this.session?.gimbal_control?.roll_deg,
    );
  }

  isLegacyTwoAxisGimbal() {
    return (
      this.dom.scope?.value === "gimbal" &&
      !this.hasThreeAxisGimbal() &&
      this.scopeStates?.gimbal !== "unavailable"
    );
  }

  isUnifiedMotorView() {
    const selectedScope = this.dom.scope?.value;
    if (!selectedScope || selectedScope === "joint") return true;
    return selectedScope === "gimbal" && !this.isLegacyTwoAxisGimbal();
  }

  motorEntry(joint = this.selectedJoint) {
    return this.motorCatalog.find((entry) => entry.joint === joint);
  }

  jointLimit(mode = this.jointMode, joint = this.selectedJoint) {
    return mode?.joint_limits?.find((limit) => limit.joint === joint);
  }

  sessionHeaders(current) {
    return { "X-Control-Scope": current.scope, "X-Control-Session": current.session };
  }

  matchingGimbal(current) {
    return current?.grant &&
      !current.closing &&
      this.gimbalReading &&
      this.gimbalReading.binding === current.binding &&
      String(this.gimbalReading.frame.grant) === current.grant &&
      String(this.gimbalReading.frame.device_generation) === current.gimbalGeneration
      ? this.gimbalReading.frame
      : undefined;
  }

  freshBoundGimbalFrame(current) {
    const frame = this.matchingGimbal(current);
    return frame &&
      !frame.fault &&
      frame.body_joints &&
      this.gimbalReading.expires > performance.now()
      ? frame
      : undefined;
  }

  boundGimbal(current) {
    return current?.gimbalBindState === "bound" ? this.freshBoundGimbalFrame(current) : undefined;
  }

  gimbalAngle(frame, axis) {
    return axis === "Roll"
      ? frame?.body_joints?.roll_deg
      : frame?.estimate?.[`${axis.toLowerCase()}_deg`];
  }

  canSubmitMotion(current = this.session) {
    return Boolean(current && !current.closing && !current.settlementPending);
  }

  canSubmitPlayback(current = this.session) {
    return Boolean(
      this.canSubmitMotion(current) &&
        current.scope === "playback" &&
        current.playbackEnabled,
    );
  }

  canBindGimbal(current) {
    return (
      this.canSubmitMotion(current) &&
      current?.gimbal_control?.roll_deg &&
      current.gimbalEnabled &&
      this.matchingGimbal(current)?.body_joints_supported === true
    );
  }

  cancelSlider() {
    ++this.sliderEpoch;
    this.nextPosition = undefined;
    this.notifyGimbalWaiters();
  }

  clearGrant(current) {
    if (["joint", "gimbal"].includes(current.scope)) this.cancelSlider();
    const grantInput = element("control-grant");
    if (grantInput && grantInput.value === current.grant) grantInput.value = "";
    current.grant = undefined;
    current.releaseNumber = undefined;
    current.jointEnabled = false;
    current.gimbalEnabled = false;
    current.gimbalBindState = "unbound";
    current.gimbalGeneration = undefined;
    current.playbackEnabled = false;
    this.notifyGimbalWaiters();
  }
}
