/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Pure data layer for the Onboard live time-series chart:
 * - Dynamically sized typed-array RingSeries (grows cleanly to match live control_hz)
 * - Pretty engineering axis tick generation (1-2-5 step sequence)
 * - Dynamic signal catalog discovery from SSE telemetry snapshots (zero hardcodes)
 * - Standard CSV export builder
 */

import {
  hasValidLimits,
  isBodyJointValid,
  isGimbalAxisMeasured,
  resolveGimbalHalSlot,
} from "./control-model.js";
import { RAD_TO_DEG } from "./dom.js";

export const TELEMETRY_BUFFER_POLICY = Object.freeze({
  historyDurationSec: 300, // 5 minutes of live history at actual control_hz
  maxSamplesPerChannel: 30_000,
  defaultCapacity: 512,
  maxEffectiveHzForGap: 20,
  minGapThresholdSec: 0.25,
  defaultGapThresholdSec: 0.35,
  gapPeriodMultiplier: 3,
  minCsvAlignmentSec: 0.015,
  csvPeriodFraction: 0.5,
});

export class RingSeries {
  constructor(capacity = TELEMETRY_BUFFER_POLICY.defaultCapacity) {
    this.capacity = Math.max(32, Math.floor(capacity));
    this.t = new Float64Array(this.capacity);
    this.v = new Float32Array(this.capacity);
    this.seg = new Uint32Array(this.capacity);
    this.currentSegment = 0;
    this.head = 0;
    this.len = 0;
    this.gapThresholdSec = TELEMETRY_BUFFER_POLICY.defaultGapThresholdSec;
    this.samplePeriodSec = NaN;
  }

  ensureCapacity(minCapacity) {
    const target = Math.max(32, Math.ceil(minCapacity));
    if (target <= this.capacity) return;
    const nextT = new Float64Array(target);
    const nextV = new Float32Array(target);
    const nextSeg = new Uint32Array(target);
    const start = (this.head - this.len + this.capacity) % this.capacity;
    for (let i = 0; i < this.len; i++) {
      const idx = (start + i) % this.capacity;
      nextT[i] = this.t[idx];
      nextV[i] = this.v[idx];
      nextSeg[i] = this.seg[idx];
    }
    this.capacity = target;
    this.t = nextT;
    this.v = nextV;
    this.seg = nextSeg;
    this.head = this.len % this.capacity;
  }

  /**
   * Advances the monotonic discontinuity segment counter so waveforms and
   * hover sampling NEVER bridge across `world_epoch` jumps or SSE disconnects.
   */
  breakSegment() {
    this.currentSegment = (this.currentSegment + 1) >>> 0;
  }

  push(timeSec, value) {
    if (!Number.isFinite(timeSec) || !Number.isFinite(value)) return;
    if (this.len > 0) {
      const lastIdx = (this.head + this.capacity - 1) % this.capacity;
      if (timeSec < this.t[lastIdx]) {
        this.clear();
      } else if (
        timeSec === this.t[lastIdx] &&
        !Number.isNaN(this.v[lastIdx]) &&
        this.seg[lastIdx] === this.currentSegment
      ) {
        this.v[lastIdx] = value;
        return;
      }
    }
    this.t[this.head] = timeSec;
    this.v[this.head] = value;
    this.seg[this.head] = this.currentSegment;
    this.head = (this.head + 1) % this.capacity;
    if (this.len < this.capacity) this.len++;
  }

  /**
   * Records an explicit invalid/discontinuity gap marker so waveform
   * rendering starts a new segment instead of interpolating straight across invalid intervals.
   */
  pushGap(timeSec) {
    if (!Number.isFinite(timeSec) || this.len === 0) return;
    const lastIdx = (this.head + this.capacity - 1) % this.capacity;
    if (Number.isNaN(this.v[lastIdx])) return;
    if (timeSec < this.t[lastIdx]) return;
    if (timeSec === this.t[lastIdx]) {
      this.breakSegment();
    }
    this.t[this.head] = timeSec;
    this.v[this.head] = NaN;
    this.seg[this.head] = this.currentSegment;
    this.head = (this.head + 1) % this.capacity;
    if (this.len < this.capacity) this.len++;
    this.breakSegment();
  }

  clear() {
    this.head = 0;
    this.len = 0;
    this.currentSegment = 0;
  }

  latest() {
    return this.len === 0 ? NaN : this.v[(this.head + this.capacity - 1) % this.capacity];
  }

  latestTime() {
    return this.len === 0 ? NaN : this.t[(this.head + this.capacity - 1) % this.capacity];
  }

  earliestTime() {
    return this.len === 0 ? NaN : this.t[(this.head - this.len + this.capacity) % this.capacity];
  }

  forEachInRange(tMin, tMax, cb) {
    if (this.len === 0) return;
    const start = (this.head - this.len + this.capacity) % this.capacity;
    for (let i = 0; i < this.len; i++) {
      const idx = (start + i) % this.capacity;
      const ts = this.t[idx];
      if (ts < tMin) continue;
      if (ts > tMax) break;
      cb(ts, this.v[idx], this.seg[idx]);
    }
  }

  sampleAt(targetTimeSec, maxGapSec = 0.25) {
    if (this.len === 0) return NaN;
    const start = (this.head - this.len + this.capacity) % this.capacity;
    let lo = 0;
    let hi = this.len - 1;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.t[(start + mid) % this.capacity] < targetTimeSec) lo = mid + 1;
      else hi = mid;
    }
    const rightIdx = (start + lo) % this.capacity;
    const rightT = this.t[rightIdx];
    const rightV = this.v[rightIdx];
    if (lo > 0) {
      const leftIdx = (start + lo - 1) % this.capacity;
      const leftT = this.t[leftIdx];
      const leftV = this.v[leftIdx];
      if (targetTimeSec > leftT && targetTimeSec < rightT) {
        // Never bridge across segment boundaries (world_epoch jump or disconnect).
        if (this.seg[leftIdx] !== this.seg[rightIdx]) {
          return null;
        }
        if (!Number.isFinite(leftV) || !Number.isFinite(rightV)) {
          const dLeft = Math.abs(targetTimeSec - leftT);
          const dRight = Math.abs(rightT - targetTimeSec);
          if (Number.isFinite(leftV) && dLeft <= maxGapSec && dLeft < dRight) return leftV;
          if (Number.isFinite(rightV) && dRight <= maxGapSec && dRight < dLeft) return rightV;
          return NaN;
        }
        if (rightT - leftT > Math.max(maxGapSec * 2, this.gapThresholdSec)) {
          const dLeft = Math.abs(targetTimeSec - leftT);
          const dRight = Math.abs(rightT - targetTimeSec);
          if (dLeft <= maxGapSec && dLeft <= dRight) return leftV;
          if (dRight <= maxGapSec && dRight < dLeft) return rightV;
          return NaN;
        }
      }
      const dLeft = Math.abs(targetTimeSec - leftT);
      const dRight = Math.abs(rightT - targetTimeSec);
      if (dLeft < dRight) {
        return dLeft <= maxGapSec && Number.isFinite(leftV) ? leftV : NaN;
      }
    }
    const bestDist = Math.abs(rightT - targetTimeSec);
    return bestDist <= maxGapSec && Number.isFinite(rightV) ? rightV : NaN;
  }
}

export function computeNiceBounds(minVal, maxVal, minSpan = 0.08) {
  if (!Number.isFinite(minVal) || !Number.isFinite(maxVal)) return { lo: -1, hi: 1 };
  let lo = minVal;
  let hi = maxVal;
  if (hi - lo < minSpan) {
    const mid = (lo + hi) * 0.5;
    lo = mid - minSpan * 0.5;
    hi = mid + minSpan * 0.5;
  }
  const pad = (hi - lo) * 0.12;
  return { lo: lo - pad, hi: hi + pad };
}

export function computeNiceTicks(lo, hi, approxCount = 5) {
  if (!Number.isFinite(lo) || !Number.isFinite(hi) || hi <= lo) return [];
  const rawStep = (hi - lo) / Math.max(2, approxCount);
  const mag = 10 ** Math.floor(Math.log10(rawStep));
  const norm = rawStep / mag;
  const mult = norm <= 1.5 ? 1 : norm <= 3.5 ? 2 : norm <= 7.5 ? 5 : 10;
  const step = mult * mag;
  const first = Math.ceil(lo / step) * step;
  const out = [];
  for (let v = first; v <= hi + step * 1e-6 && out.length < 24; v += step) {
    out.push(Math.abs(v) < step * 1e-9 ? 0 : v);
  }
  return out;
}

export function shortSignalLabel(name, suffix = "") {
  const clean = String(name || "")
    .replace(/_joint$/, "")
    .replace(/^right_/, "R ")
    .replace(/^left_/, "L ")
    .replace(/_/g, " ");
  return suffix ? `${clean} ${suffix}` : clean;
}

function resolveTraceCsvToleranceSec(series, tMin, tMax, explicitToleranceSec) {
  if (Number.isFinite(explicitToleranceSec) && explicitToleranceSec > 0) {
    return explicitToleranceSec;
  }
  const deltas = [];
  let prevTs = NaN;
  let prevSeg = -1;
  series.forEachInRange(tMin, tMax, (ts, val, seg) => {
    if (!Number.isFinite(val)) {
      prevTs = NaN;
      prevSeg = -1;
      return;
    }
    if (Number.isFinite(prevTs) && seg === prevSeg) {
      const dt = ts - prevTs;
      if (dt > 0 && dt <= series.gapThresholdSec) deltas.push(dt);
    }
    prevTs = ts;
    prevSeg = seg;
  });
  let periodSec = Number.isFinite(series.samplePeriodSec) && series.samplePeriodSec > 0 ? series.samplePeriodSec : NaN;
  if (deltas.length > 0) {
    deltas.sort((a, b) => a - b);
    periodSec = deltas[deltas.length >> 1];
  }
  if (Number.isFinite(periodSec) && periodSec > 0) {
    return Math.max(
      TELEMETRY_BUFFER_POLICY.minCsvAlignmentSec,
      periodSec * TELEMETRY_BUFFER_POLICY.csvPeriodFraction,
    );
  }
  return TELEMETRY_BUFFER_POLICY.minCsvAlignmentSec;
}

export function buildTimeSeriesCsv(traces, tMin, tMax, options = {}) {
  const timeSet = new Set();
  for (const tr of traces) {
    tr.series.forEachInRange(tMin, tMax, (ts, val) => {
      if (Number.isFinite(val)) timeSet.add(ts);
    });
  }
  const times = [...timeSet].sort((a, b) => a - b);
  const tolerances = traces.map((tr) =>
    resolveTraceCsvToleranceSec(tr.series, tMin, tMax, options.alignmentToleranceSec),
  );
  const header = ["time_s", ...traces.map((tr) => tr.id)].join(",");
  const rows = [header];
  const t0 = times[0] ?? 0;
  for (const ts of times) {
    const vals = traces.map((tr, idx) => {
      const v = tr.series.sampleAt(ts, tolerances[idx]);
      return Number.isFinite(v) ? v.toFixed(6) : "";
    });
    rows.push([(ts - t0).toFixed(4), ...vals].join(","));
  }
  return rows.join("\n") + "\n";
}

/**
 * Dynamic store for all live robot telemetry channels discovered strictly from SSE snapshots.
 */
export class TelemetryStore {
  constructor() {
    this.series = new Map(); // id -> RingSeries
    this.meta = new Map(); // id -> { id, group, label, fullLabel, unit, limits }
    this.order = []; // discovery order
    this.capacity = TELEMETRY_BUFFER_POLICY.defaultCapacity;
    this.latestTimeSec = NaN;
    this.earliestTimeSec = NaN;
    this.lastWorldEpoch = undefined;
    this.gapThresholdSec = TELEMETRY_BUFFER_POLICY.defaultGapThresholdSec;
    this.samplePeriodSec = NaN;
  }

  ensureChannel(id, info) {
    let s = this.series.get(id);
    if (!s) {
      s = new RingSeries(this.capacity);
      s.gapThresholdSec = this.gapThresholdSec;
      s.samplePeriodSec = this.samplePeriodSec;
      this.series.set(id, s);
      this.order.push(id);
    } else if (s.capacity < this.capacity) {
      s.ensureCapacity(this.capacity);
    }
    s.gapThresholdSec = this.gapThresholdSec;
    s.samplePeriodSec = this.samplePeriodSec;
    this.meta.set(id, { id, ...info });
    return s;
  }

  clearData() {
    for (const s of this.series.values()) s.clear();
    this.latestTimeSec = NaN;
    this.earliestTimeSec = NaN;
    this.lastWorldEpoch = undefined;
  }

  updateSamplingPolicy(hz) {
    if (!Number.isFinite(hz) || hz <= 0) return;
    const targetCap = Math.min(
      TELEMETRY_BUFFER_POLICY.maxSamplesPerChannel,
      Math.ceil(hz * TELEMETRY_BUFFER_POLICY.historyDurationSec),
    );
    const effectiveHz = Math.min(hz, TELEMETRY_BUFFER_POLICY.maxEffectiveHzForGap);
    this.samplePeriodSec = 1 / effectiveHz;
    this.gapThresholdSec = Math.max(
      TELEMETRY_BUFFER_POLICY.minGapThresholdSec,
      TELEMETRY_BUFFER_POLICY.gapPeriodMultiplier / effectiveHz,
    );
    if (targetCap > this.capacity) {
      this.capacity = targetCap;
      for (const s of this.series.values()) s.ensureCapacity(targetCap);
    }
    for (const s of this.series.values()) {
      s.gapThresholdSec = this.gapThresholdSec;
      s.samplePeriodSec = this.samplePeriodSec;
    }
  }

  ingestImu(imu, tSec) {
    const axes = ["x", "y", "z"];
    if (!imu?.valid) {
      for (const ax of axes) {
        this.series.get(`imu:gyro_${ax}`)?.pushGap(tSec);
        this.series.get(`imu:grav_${ax}`)?.pushGap(tSec);
      }
      return;
    }
    const vectors = [
      {
        values: imu.angular_velocity_rad_per_s,
        idPrefix: "imu:gyro_",
        group: "IMU gyro",
        labelPrefix: "IMU ω",
        fullLabelPrefix: "IMU angular velocity ",
        unit: " rad/s",
      },
      {
        values: imu.projected_gravity,
        idPrefix: "imu:grav_",
        group: "IMU gravity",
        labelPrefix: "IMU g",
        fullLabelPrefix: "IMU projected gravity ",
        unit: " g",
      },
    ];
    for (const vec of vectors) {
      if (!Array.isArray(vec.values) || vec.values.length < 3) continue;
      axes.forEach((ax, i) => {
        const axisUpper = ax.toUpperCase();
        const val = Number(vec.values[i]);
        const ser = this.ensureChannel(`${vec.idPrefix}${ax}`, {
          group: vec.group,
          label: `${vec.labelPrefix}${axisUpper}`,
          fullLabel: `${vec.fullLabelPrefix}${axisUpper}`,
          unit: vec.unit,
          limits: null,
        });
        if (Number.isFinite(val)) ser.push(tSec, val);
        else ser.pushGap(tSec);
      });
    }
  }

  ingestSnapshot(snap, bodyJointNames) {
    if (!snap) return;
    this.updateSamplingPolicy(Number(snap.topology?.control_hz || 0));
    const sampleNs = Number(snap.sample_ns || snap.server_monotonic_ns || 0);
    const tSec = sampleNs > 0 ? sampleNs / 1e9 : performance.now() / 1000;
    if (Number.isFinite(this.latestTimeSec) && tSec < this.latestTimeSec) {
      this.clearData();
    }
    // Break waveform segments on SSE disconnect or world_epoch jump.
    const worldEpochJumped =
      snap.world_epoch !== undefined &&
      this.lastWorldEpoch !== undefined &&
      snap.world_epoch !== this.lastWorldEpoch;
    if (snap.sse_disconnected === true) {
      for (const s of this.series.values()) {
        s.pushGap(tSec);
        s.breakSegment();
      }
    } else if (worldEpochJumped) {
      for (const s of this.series.values()) s.breakSegment();
    }
    if (snap.world_epoch !== undefined) {
      this.lastWorldEpoch = snap.world_epoch;
    }
    if (snap.sse_disconnected === true) {
      this.latestTimeSec = tSec;
      return;
    }
    this.latestTimeSec = tSec;
    if (!Number.isFinite(this.earliestTimeSec)) this.earliestTimeSec = tSec;

    const bodySet = Array.isArray(bodyJointNames) && bodyJointNames.length > 0 ? new Set(bodyJointNames) : null;
    if (Array.isArray(snap.joints)) {
      for (const j of snap.joints) {
        if (typeof j.name !== "string") continue;
        if (bodySet && !bodySet.has(j.name)) continue;
        const limits = hasValidLimits(j)
          ? { min: j.min_rad * RAD_TO_DEG, max: j.max_rad * RAD_TO_DEG }
          : null;
        const posSeries = this.ensureChannel(`joint:${j.name}:pos`, {
          group: "Body position",
          label: shortSignalLabel(j.name),
          fullLabel: `${j.name} (pos)`,
          unit: "°",
          limits,
        });
        const velSeries = this.ensureChannel(`joint:${j.name}:vel`, {
          group: "Body velocity",
          label: shortSignalLabel(j.name, "vel"),
          fullLabel: `${j.name} (vel)`,
          unit: " rad/s",
          limits: null,
        });
        // Strictly honor `j.valid === true` and record explicit gap markers on invalid intervals.
        if (isBodyJointValid(j)) {
          posSeries.push(tSec, j.position_rad * RAD_TO_DEG);
        } else {
          posSeries.pushGap(tSec);
        }
        if (j.valid === true && Number.isFinite(j.velocity_rad_per_s)) {
          velSeries.push(tSec, j.velocity_rad_per_s);
        } else {
          velSeries.pushGap(tSec);
        }
      }
    }

    const gimbalSpecs = Array.isArray(snap.topology?.gimbal_axes) ? snap.topology.gimbal_axes : [];
    const gimbalSampleNs = Number(snap.gimbal?.sample_ns || 0);
    const gimbalTimeSec = gimbalSampleNs > 0 ? gimbalSampleNs / 1e9 : tSec;
    gimbalSpecs.forEach((spec, idx) => {
      const role = spec.role || spec.name || `axis_${idx}`;
      const slot = resolveGimbalHalSlot(spec, idx);
      const id = `gimbal:${role}`;
      if (slot >= 0 && isGimbalAxisMeasured(snap.gimbal, slot)) {
        const rad = snap.gimbal.position_rad[slot];
        const limits = hasValidLimits(spec)
          ? { min: spec.min_rad * RAD_TO_DEG, max: spec.max_rad * RAD_TO_DEG }
          : null;
        this.ensureChannel(id, {
          group: "Head gimbal",
          label: shortSignalLabel(spec.name || role),
          fullLabel: spec.name || role,
          unit: "°",
          limits,
        }).push(gimbalTimeSec, rad * RAD_TO_DEG);
      } else {
        this.series.get(id)?.pushGap(gimbalTimeSec);
      }
    });

    this.ingestImu(snap.imu, tSec);

    let minT = Infinity;
    for (const s of this.series.values()) {
      const et = s.earliestTime();
      if (Number.isFinite(et) && et < minT) minT = et;
    }
    if (Number.isFinite(minT)) this.earliestTimeSec = minT;
  }
}
