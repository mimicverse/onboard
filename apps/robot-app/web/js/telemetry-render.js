/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Pure leaf coordinate transforms and HiDPI Canvas 2D drawing routines for the Telemetry scope.
 */

import { formatDeg, formatMeasurement, setText } from "./dom.js";
import { computeNiceBounds, computeNiceTicks } from "./telemetry-buffer.js";

export const SCOPE_PAD = Object.freeze({ l: 48, r: 10, t: 10, b: 22 });

export function formatTickValue(val, stepHint) {
  const abs = Math.abs(stepHint);
  const dec = abs >= 10 ? 0 : abs >= 1 ? 1 : abs >= 0.1 ? 2 : 3;
  return val.toFixed(dec);
}

export function formatTimeOffset(offsetSec) {
  if (Math.abs(offsetSec) < 0.005) return "0s";
  const sign = offsetSec < 0 ? "-" : "+";
  const a = Math.abs(offsetSec);
  if (a >= 60) {
    const m = Math.floor(a / 60);
    const s = (a % 60).toFixed(0).padStart(2, "0");
    return `${sign}${m}m${s}s`;
  }
  return `${sign}${a >= 10 ? a.toFixed(1) : a.toFixed(2)}s`;
}

export function computePlotRect(canvas) {
  const rect = canvas.getBoundingClientRect();
  const cssW = Math.max(220, Math.round(rect.width || 310));
  const cssH = Math.max(130, Math.round(rect.height || 180));
  return {
    cssW,
    cssH,
    plotW: Math.max(40, cssW - SCOPE_PAD.l - SCOPE_PAD.r),
    plotH: Math.max(40, cssH - SCOPE_PAD.t - SCOPE_PAD.b),
  };
}

export function computeTimeWindow(store, liveFollow, viewEndSec, viewSpanSec) {
  const tLatest = Number.isFinite(store.latestTimeSec) ? store.latestTimeSec : 0;
  const tEarliest = Number.isFinite(store.earliestTimeSec) ? store.earliestTimeSec : tLatest;
  let clampedEnd = tLatest;
  if (!liveFollow && Number.isFinite(viewEndSec)) {
    const minEnd = Math.min(tLatest, tEarliest + Math.min(viewSpanSec, Math.max(0.5, tLatest - tEarliest)));
    clampedEnd = Math.max(minEnd, Math.min(tLatest, viewEndSec));
  }
  return { tLatest, tMin: clampedEnd - viewSpanSec, tMax: clampedEnd };
}

export function computeAutoYBounds(visibleTraces, tMin, tMax) {
  let minV = Infinity;
  let maxV = -Infinity;
  for (const tr of visibleTraces) {
    tr.series.forEachInRange(tMin, tMax, (_ts, v) => {
      if (!Number.isFinite(v)) return;
      if (v < minV) minV = v;
      if (v > maxV) maxV = v;
    });
  }
  const isDeg = visibleTraces.length > 0 && visibleTraces.every((t) => t.unit === "°");
  return computeNiceBounds(minV, maxV, isDeg ? 2.0 : 0.08);
}

export function createPlotTransform(rect, tMin, viewSpanSec, yLo, yHi) {
  const ySpan = Math.max(1e-6, yHi - yLo);
  return {
    ySpan,
    xOf: (t) => SCOPE_PAD.l + ((t - tMin) / viewSpanSec) * rect.plotW,
    yOf: (v) => SCOPE_PAD.t + (1 - (v - yLo) / ySpan) * rect.plotH,
  };
}

export function drawScopeGrid(ctx, rect, xOf, yOf, { yLo, yHi, ySpan, tMin, tMax, tLatest }) {
  const yTicks = computeNiceTicks(yLo, yHi, Math.max(3, Math.floor(rect.plotH / 38)));
  const yStep = yTicks.length >= 2 ? yTicks[1] - yTicks[0] : ySpan / 4;
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  for (const v of yTicks) {
    const y = Math.round(yOf(v)) + 0.5;
    if (y < SCOPE_PAD.t - 2 || y > SCOPE_PAD.t + rect.plotH + 2) continue;
    ctx.strokeStyle = v === 0 ? "rgba(255,255,255,0.16)" : "rgba(255,255,255,0.06)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(SCOPE_PAD.l, y);
    ctx.lineTo(SCOPE_PAD.l + rect.plotW, y);
    ctx.stroke();
    ctx.fillStyle = "rgba(156,163,175,0.82)";
    ctx.fillText(formatTickValue(v, yStep), SCOPE_PAD.l - 6, y);
  }

  const xTicksRel = computeNiceTicks(tMin - tLatest, tMax - tLatest, Math.max(3, Math.floor(rect.plotW / 72)));
  ctx.textAlign = "center";
  ctx.textBaseline = "bottom";
  for (const rel of xTicksRel) {
    const x = Math.round(xOf(tLatest + rel)) + 0.5;
    if (x < SCOPE_PAD.l + 8 || x > SCOPE_PAD.l + rect.plotW - 8) continue;
    ctx.strokeStyle = "rgba(255,255,255,0.045)";
    ctx.beginPath();
    ctx.moveTo(x, SCOPE_PAD.t);
    ctx.lineTo(x, SCOPE_PAD.t + rect.plotH);
    ctx.stroke();
    ctx.fillStyle = "rgba(113,113,122,0.88)";
    ctx.fillText(formatTimeOffset(rel), x, rect.cssH - 3);
  }
}

export function drawLimitGuides(ctx, rect, yOf, limits, yLo, yHi) {
  if (!limits) return;
  ctx.strokeStyle = "rgba(245,158,11,0.34)";
  ctx.setLineDash([4, 4]);
  for (const bound of [limits.min, limits.max]) {
    if (bound >= yLo && bound <= yHi) {
      const yb = Math.round(yOf(bound)) + 0.5;
      ctx.beginPath();
      ctx.moveTo(SCOPE_PAD.l, yb);
      ctx.lineTo(SCOPE_PAD.l + rect.plotW, yb);
      ctx.stroke();
    }
  }
  ctx.setLineDash([]);
}

/**
 * Splits a `RingSeries` slice into contiguous valid segments breaking on explicit `NaN` gap
 * markers, segment boundary transitions, or timestamp gaps exceeding `gapLimitSec`.
 */
export function splitWaveformSegments(series, tMin, tMax, gapLimitSec = 0.35) {
  const limit = Math.max(0.05, Number(gapLimitSec) || 0.35);
  const segments = [];
  let current = [];
  let prevTs = null;
  let prevSeg = null;
  series.forEachInRange(tMin, tMax, (ts, val, seg) => {
    if (!Number.isFinite(val)) {
      if (current.length > 0) {
        segments.push(current);
        current = [];
      }
      prevTs = null;
      prevSeg = null;
      return;
    }
    const segChanged = prevSeg !== null && seg !== undefined && seg !== prevSeg;
    if ((segChanged || (prevTs !== null && ts - prevTs > limit)) && current.length > 0) {
      segments.push(current);
      current = [];
    }
    current.push({ t: ts, v: val });
    prevTs = ts;
    prevSeg = seg !== undefined ? seg : prevSeg;
  });
  if (current.length > 0) segments.push(current);
  return segments;
}

export function drawWaveforms(ctx, rect, visible, tMin, tMax, xOf, yOf) {
  visible.forEach((tr, idx) => {
    const gapLimit = Math.max(0.25, tr.series.gapThresholdSec || 0.35);
    const segments = splitWaveformSegments(tr.series, tMin, tMax, gapLimit);
    const fillGrad =
      idx === 0 && visible.length === 1
        ? (() => {
            const grad = ctx.createLinearGradient(0, SCOPE_PAD.t, 0, SCOPE_PAD.t + rect.plotH);
            grad.addColorStop(0, "rgba(16,185,129,0.16)");
            grad.addColorStop(1, "rgba(16,185,129,0.0)");
            return grad;
          })()
        : null;

    ctx.strokeStyle = tr.color;
    ctx.lineWidth = idx === 0 ? 1.85 : 1.45;
    ctx.lineJoin = "round";
    ctx.lineCap = "round";

    for (const seg of segments) {
      if (seg.length < 2) continue;
      const firstX = xOf(seg[0].t);
      const lastX = xOf(seg[seg.length - 1].t);
      ctx.beginPath();
      ctx.moveTo(firstX, yOf(seg[0].v));
      for (let i = 1; i < seg.length; i++) {
        ctx.lineTo(xOf(seg[i].t), yOf(seg[i].v));
      }
      ctx.stroke();
      if (fillGrad) {
        ctx.lineTo(lastX, SCOPE_PAD.t + rect.plotH);
        ctx.lineTo(firstX, SCOPE_PAD.t + rect.plotH);
        ctx.closePath();
        ctx.fillStyle = fillGrad;
        ctx.fill();
      }
    }
  });
}

function drawBoxZoomOverlay(ctx, rect, boxState, viewSpanSec, ySpan, tooltipEl) {
  const rx = Math.min(boxState.x0, boxState.x1);
  const ry = Math.min(boxState.y0, boxState.y1);
  const rw = Math.abs(boxState.x1 - boxState.x0);
  const rh = Math.abs(boxState.y1 - boxState.y0);
  ctx.fillStyle = "rgba(56,189,248,0.14)";
  ctx.strokeStyle = "rgba(56,189,248,0.85)";
  ctx.lineWidth = 1;
  ctx.fillRect(rx, ry, rw, rh);
  ctx.strokeRect(rx + 0.5, ry + 0.5, rw, rh);
  if (!tooltipEl) return;
  const dt = (rw / rect.plotW) * viewSpanSec;
  const dy = (rh / rect.plotH) * ySpan;
  tooltipEl.hidden = false;
  setText(tooltipEl, `Box zoom\nΔt ${dt.toFixed(2)}s\nΔy ${dy.toFixed(3)}`);
  tooltipEl.style.left = `${Math.min(rect.cssW - 110, rx + 8)}px`;
  tooltipEl.style.right = "auto";
}

function drawHoverCrosshair(ctx, rect, hoverPt, visible, { tMin, tLatest, viewSpanSec, yOf }, tooltipEl) {
  const ratio = (hoverPt.x - SCOPE_PAD.l) / rect.plotW;
  const hoverT = tMin + ratio * viewSpanSec;
  ctx.strokeStyle = "rgba(255,255,255,0.22)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(Math.round(hoverPt.x) + 0.5, SCOPE_PAD.t);
  ctx.lineTo(Math.round(hoverPt.x) + 0.5, SCOPE_PAD.t + rect.plotH);
  ctx.moveTo(SCOPE_PAD.l, Math.round(hoverPt.y) + 0.5);
  ctx.lineTo(SCOPE_PAD.l + rect.plotW, Math.round(hoverPt.y) + 0.5);
  ctx.stroke();

  const lines = [formatTimeOffset(hoverT - tLatest)];
  const maxGap = Math.max(0.25, viewSpanSec * 0.05);
  for (const tr of visible) {
    const sv = tr.series.sampleAt(hoverT, maxGap);
    if (Number.isFinite(sv)) {
      ctx.fillStyle = tr.color;
      ctx.beginPath();
      ctx.arc(hoverPt.x, yOf(sv), 3.2, 0, Math.PI * 2);
      ctx.fill();
      const formatted = tr.unit === "°" ? formatDeg(sv) : formatMeasurement(sv, tr.unit);
      lines.push(`${tr.label}: ${formatted}`);
    }
  }
  if (!tooltipEl) return;
  tooltipEl.hidden = false;
  setText(tooltipEl, lines.join("\n"));
  const flip = hoverPt.x > rect.cssW * 0.56;
  tooltipEl.style.left = flip ? "auto" : `${Math.min(rect.cssW - 125, hoverPt.x + 8)}px`;
  tooltipEl.style.right = flip ? `${Math.max(8, rect.cssW - hoverPt.x + 8)}px` : "auto";
}

export function drawScopeOverlay(ctx, rect, visible, overlayState, viewMetrics, tooltipEl) {
  const { boxState, hoverPt } = overlayState;
  if (boxState) {
    drawBoxZoomOverlay(ctx, rect, boxState, viewMetrics.viewSpanSec, viewMetrics.ySpan, tooltipEl);
    return;
  }
  const inPlot =
    hoverPt &&
    hoverPt.x >= SCOPE_PAD.l &&
    hoverPt.x <= SCOPE_PAD.l + rect.plotW &&
    hoverPt.y >= SCOPE_PAD.t &&
    hoverPt.y <= SCOPE_PAD.t + rect.plotH;
  if (inPlot) {
    drawHoverCrosshair(ctx, rect, hoverPt, visible, viewMetrics, tooltipEl);
  } else if (tooltipEl) {
    tooltipEl.hidden = true;
  }
}
