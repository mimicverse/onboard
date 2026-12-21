/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Multi-body pose interpolation and interactive object manipulation controller.
 */

import { formatApiError } from "../js/dom.js";
import { normalizeQuat } from "../js/render-core.js";

/**
 * Decode flat `body_poses` (`(nbody - 1) * 7` floats for `body_id = 1..nbody-1`).
 * Body 0 (static world) is strictly fixed at identity.
 */
export function decodeBodyPoses(bodyPosesFlat, nbody) {
  if (!Number.isInteger(nbody) || nbody < 1) return null;
  if (!Array.isArray(bodyPosesFlat) || bodyPosesFlat.length !== (nbody - 1) * 7) return null;
  const poses = new Array(nbody);
  poses[0] = { pos: [0, 0, 0], quat: [1, 0, 0, 0] };
  for (let b = 1; b < nbody; b++) {
    const off = (b - 1) * 7;
    const x = bodyPosesFlat[off];
    const y = bodyPosesFlat[off + 1];
    const z = bodyPosesFlat[off + 2];
    const qw = bodyPosesFlat[off + 3];
    const qx = bodyPosesFlat[off + 4];
    const qy = bodyPosesFlat[off + 5];
    const qz = bodyPosesFlat[off + 6];
    if (![x, y, z, qw, qx, qy, qz].every(Number.isFinite)) return null;
    const quat = normalizeQuat([qw, qx, qy, qz]);
    if (!quat) return null;
    poses[b] = { pos: [x, y, z], quat };
  }
  return poses;
}

function clonePoses(poses) {
  return poses.map((p) => ({ pos: p.pos.slice(), quat: p.quat.slice() }));
}

const DEFAULT_INTERP_DURATION_MS = 16;
const MIN_INTERP_DURATION_MS = 6;

/**
 * Low-latency single-interval linear/nlerp multi-body pose interpolator with strict
 * `world_epoch` snap and Interact-mode pause. Reaches exact target poses within 1 tick
 * interval (<= 16 ms) with zero exponential tail lag behind live slider drags.
 */
export class WorldPoseInterpolator {
  constructor(nbody, maxDurationMs = DEFAULT_INTERP_DURATION_MS) {
    this.nbody = nbody;
    this.maxDurationMs = Math.max(MIN_INTERP_DURATION_MS, Number(maxDurationMs) || DEFAULT_INTERP_DURATION_MS);
    this.activeDurationMs = this.maxDurationMs;
    this.elapsedMs = 0;
    this.lastIngestMs = NaN;
    this.worldEpoch = null;
    this.displayedFrameSeq = 0;
    this.stateRevision = 0;
    this.paused = false;
    this.currentPoses = Array.from({ length: nbody }, () => ({
      pos: [0, 0, 0],
      quat: [1, 0, 0, 0],
    }));
    this.startPoses = null;
    this.targetPoses = null;
    this.hasPose = false;
  }

  setPaused(paused) {
    this.paused = Boolean(paused);
    if (this.paused && this.targetPoses) {
      this.currentPoses = clonePoses(this.targetPoses);
      this.startPoses = clonePoses(this.targetPoses);
      this.elapsedMs = this.activeDurationMs;
    }
  }

  ingest({ worldEpoch, frameSeq, stateRevision, bodyPosesFlat, nowMs }) {
    const decoded = decodeBodyPoses(bodyPosesFlat, this.nbody);
    if (!decoded) return { accepted: false, snapped: false };
    const hasEpoch = Number.isFinite(worldEpoch);
    if (this.worldEpoch !== null && hasEpoch && worldEpoch < this.worldEpoch) {
      return { accepted: false, snapped: false, stale: true };
    }
    const nextEpoch = hasEpoch ? worldEpoch : (this.worldEpoch ?? 0);
    const epochChanged = this.worldEpoch === null || nextEpoch !== this.worldEpoch;
    if (!epochChanged && this.hasPose && Number.isFinite(frameSeq) && frameSeq < this.displayedFrameSeq) {
      return { accepted: false, snapped: false, stale: true };
    }
    this.worldEpoch = nextEpoch;
    if (Number.isFinite(frameSeq)) this.displayedFrameSeq = frameSeq;
    if (Number.isFinite(stateRevision)) this.stateRevision = stateRevision;

    const sampleMs = Number.isFinite(nowMs)
      ? nowMs
      : typeof performance !== "undefined"
        ? performance.now()
        : Date.now();
    if (Number.isFinite(this.lastIngestMs) && sampleMs > this.lastIngestMs) {
      const observedDt = sampleMs - this.lastIngestMs;
      this.activeDurationMs = Math.min(this.maxDurationMs, Math.max(MIN_INTERP_DURATION_MS, observedDt));
    } else {
      this.activeDurationMs = this.maxDurationMs;
    }
    this.lastIngestMs = sampleMs;

    const shouldSnap = !this.hasPose || epochChanged || this.paused;
    this.targetPoses = decoded;
    this.hasPose = true;
    if (shouldSnap) {
      this.currentPoses = clonePoses(decoded);
      this.startPoses = clonePoses(decoded);
      this.elapsedMs = this.activeDurationMs;
      return { accepted: true, snapped: true, epochChanged };
    }
    this.startPoses = clonePoses(this.currentPoses);
    this.elapsedMs = 0;
    return { accepted: true, snapped: false, epochChanged: false };
  }

  step(dtMs) {
    if (!this.targetPoses || !this.startPoses || this.paused) return false;
    if (this.elapsedMs >= this.activeDurationMs) return false;
    const clampedDt = Math.min(50, Math.max(0, Number(dtMs) || 0));
    this.elapsedMs = Math.min(this.activeDurationMs, this.elapsedMs + clampedDt);
    const t = this.activeDurationMs > 0 ? Math.min(1, this.elapsedMs / this.activeDurationMs) : 1;
    let moving = false;
    for (let b = 1; b < this.nbody; b++) {
      const start = this.startPoses[b];
      const cur = this.currentPoses[b];
      const tgt = this.targetPoses[b];
      let moved = false;
      for (let i = 0; i < 3; i++) {
        const nextVal = t >= 1 ? tgt.pos[i] : start.pos[i] + (tgt.pos[i] - start.pos[i]) * t;
        if (Math.abs(nextVal - cur.pos[i]) > 1e-6 || (t >= 1 && cur.pos[i] !== tgt.pos[i])) {
          cur.pos[i] = nextVal;
          moved = true;
        }
      }
      const q0 = start.quat;
      const q1 = tgt.quat;
      const dot = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
      const sign = dot < 0 ? -1 : 1;
      if (t >= 1 || Math.abs(1 - Math.abs(dot)) < 1e-6) {
        if (
          cur.quat[0] !== q1[0] ||
          cur.quat[1] !== q1[1] ||
          cur.quat[2] !== q1[2] ||
          cur.quat[3] !== q1[3]
        ) {
          cur.quat = q1.slice();
          moved = true;
        }
      } else {
        const nq = normalizeQuat([
          q0[0] + (sign * q1[0] - q0[0]) * t,
          q0[1] + (sign * q1[1] - q0[1]) * t,
          q0[2] + (sign * q1[2] - q0[2]) * t,
          q0[3] + (sign * q1[3] - q0[3]) * t,
        ]);
        if (nq) {
          cur.quat = nq;
          moved = true;
        }
      }
      if (moved) {
        moving = true;
      }
    }
    return moving;
  }
}

/**
 * Display-frame exact interaction controller speaking to `sim-world.sock` via `robot-app`.
 */
export class WorldInteractionController {
  constructor({ sendCommand, getEnvelopeContext, onNotice }) {
    this.sendCommand = sendCommand;
    this.getEnvelopeContext = getEnvelopeContext;
    this.onNotice = onNotice ?? (() => {});
    this.sequence = 0;
    this.ownerGeneration = 0;
    this.ownerToken = null;
    this.dragging = false;
    this.selectedBodyId = -1;
  }

  hasOwner() {
    return this.ownerGeneration > 0 && typeof this.ownerToken === "string";
  }

  #buildEnvelope(action) {
    this.sequence += 1;
    const ctx = this.getEnvelopeContext?.() ?? {};
    return {
      sequence: this.sequence,
      world_epoch: ctx.worldEpoch ?? 1,
      owner_generation: this.ownerGeneration,
      owner_token: this.ownerToken,
      action,
    };
  }

  async acquireOwner() {
    const res = await this.sendCommand(this.#buildEnvelope({ kind: "acquire_owner" }));
    if (res?.ok && Number.isInteger(res.owner_generation) && typeof res.owner_token === "string") {
      this.ownerGeneration = res.owner_generation;
      this.ownerToken = res.owner_token;
      return res;
    }
    this.ownerGeneration = 0;
    this.ownerToken = null;
    return res ?? { ok: false, code: "AcquireFailed" };
  }

  async select(params) {
    const mode = params.mode ?? "translate";
    if (mode !== "translate") {
      return { ok: false, code: "UnsupportedInteractionMode" };
    }
    if (!this.hasOwner()) {
      const acq = await this.acquireOwner();
      if (!acq?.ok) return acq;
    }
    const buildAction = () => {
      const action = {
        kind: "select",
        displayed_frame_seq: params.displayedFrameSeq,
        world_epoch: params.worldEpoch,
        camera: params.camera,
        aspect: params.aspect,
        geomgroup: params.geomgroup ?? [true, true, true, false, false, false],
        relx: params.relx,
        rely: params.rely,
        mode,
      };
      if (Number.isInteger(params.bodyId) && params.bodyId > 0) {
        action.body_id = params.bodyId;
      }
      return action;
    };

    let res = await this.sendCommand(this.#buildEnvelope(buildAction()));
    if (!res?.ok && res?.code === "OwnerRevoked") {
      this.ownerGeneration = 0;
      this.ownerToken = null;
      const reAcq = await this.acquireOwner();
      if (!reAcq?.ok) return reAcq;
      res = await this.sendCommand(this.#buildEnvelope(buildAction()));
    }
    if (res?.ok) {
      this.selectedBodyId = Number.isInteger(res.body_id) ? res.body_id : -1;
      this.dragging = Boolean(res.perturb_active);
    }
    return res;
  }

  async movePerturb({ actionType = "move_h", reldx, reldy, camera, aspect }) {
    if (!this.hasOwner() || !this.dragging) return { ok: false, code: "NotDragging" };
    return this.sendCommand(
      this.#buildEnvelope({ kind: "move_perturb", action_type: actionType, reldx, reldy, camera, aspect }),
    );
  }

  async endAndRelease() {
    if (this.dragging && this.hasOwner()) {
      await this.sendCommand(this.#buildEnvelope({ kind: "end_perturb" }));
    }
    this.dragging = false;
    this.selectedBodyId = -1;
    if (this.hasOwner()) {
      await this.sendCommand(this.#buildEnvelope({ kind: "release_owner" }));
    }
    this.ownerGeneration = 0;
    this.ownerToken = null;
  }

  async resetWorldObjects() {
    const res = await this.sendCommand(this.#buildEnvelope({ kind: "reset_world_objects" }));
    if (!res?.ok) {
      this.onNotice(formatApiError(res, "Could not reset objects"));
    }
    return res;
  }
}
