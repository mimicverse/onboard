/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Interactive HiDPI Engineering Time-Series Plot (`Telemetry`):
 * - Collapsible & vertically drag-resizable chart surface
 * - Free horizontal pan (left-drag) across captured history
 * - Cursor-anchored continuous X zoom (mouse wheel) & Y zoom (wheel on Y-axis gutter or Alt+wheel)
 * - Shift + Left-drag Box Zoom with live Δt / Δy selection overlay
 * - Auto-Y toggle, explicit Zoom +/-, Fit/Reset, Pause/Live, Clear history, and CSV export
 * - Unified multi-signal picker across all live SSE-discovered Body, Gimbal, and IMU channels
 */

import { element, formatDeg, formatMeasurement, setText } from "./dom.js";
import { TelemetryStore, buildTimeSeriesCsv } from "./telemetry-buffer.js";
import {
  SCOPE_PAD,
  computeAutoYBounds,
  computePlotRect,
  computeTimeWindow,
  createPlotTransform,
  drawLimitGuides,
  drawScopeGrid,
  drawScopeOverlay,
  drawWaveforms,
} from "./telemetry-render.js";

export { TelemetryStore, buildTimeSeriesCsv };

const TRACE_COLORS = [
  "#10b981", // emerald
  "#38bdf8", // sky
  "#f59e0b", // amber
  "#a78bfa", // violet
  "#fb7185", // rose
  "#2dd4bf", // teal
  "#f97316", // orange
  "#84cc16", // lime
];
const MAX_ACTIVE_SIGNALS = 8;
const DEFAULT_SPAN_SEC = 10;
const MIN_SPAN_SEC = 0.25;

function collectScopeDom() {
  return {
    canvas: element("scope-canvas"),
    cardEl: element("scope-card"),
    bodyEl: element("scope-body"),
    collapseBtn: element("scope-collapse"),
    pauseBtn: element("scope-pause"),
    autoYBtn: element("scope-autoy"),
    zoomInBtn: element("scope-zoom-in"),
    zoomOutBtn: element("scope-zoom-out"),
    fitBtn: element("scope-fit"),
    clearBtn: element("scope-clear"),
    csvBtn: element("scope-csv"),
    resizeHandle: element("scope-resize"),
    tooltipEl: element("scope-tooltip"),
    legendEl: element("scope-legend"),
    signalsDropdown: element("scope-signals-dropdown"),
    signalsSummary: element("scope-signals-summary"),
    signalsFilter: element("scope-signals-filter"),
    signalsList: element("scope-signals-list"),
  };
}

function buildSignalPickerOption(meta, activeSet, onToggle) {
  const lbl = document.createElement("label");
  lbl.className = "track-option";
  const cb = document.createElement("input");
  cb.type = "checkbox";
  cb.value = meta.id;
  cb.checked = activeSet.has(meta.id);
  cb.addEventListener("change", () => onToggle(cb, meta.id));
  const span = document.createElement("span");
  span.className = "mono-num";
  span.textContent = meta.fullLabel;
  lbl.append(cb, span);
  return lbl;
}

function rebuildSignalPickerDom(dom, state, store, activeTraces, actions) {
  if (!dom.signalsList) return;
  const filter = (dom.signalsFilter?.value || "").trim().toLowerCase();
  const activeSet = new Set(activeTraces().map((t) => t.id));
  const key = `${store.order.join(",")}|${filter}`;
  if (key === state.populatedOrderKey) {
    for (const cb of dom.signalsList.querySelectorAll('input[type="checkbox"]')) {
      cb.checked = activeSet.has(cb.value);
    }
    return;
  }
  state.populatedOrderKey = key;
  dom.signalsList.innerHTML = "";
  const byGroup = new Map();
  for (const id of store.order) {
    const meta = store.meta.get(id);
    if (!meta) continue;
    if (filter && !meta.fullLabel.toLowerCase().includes(filter) && !meta.group.toLowerCase().includes(filter)) {
      continue;
    }
    if (!byGroup.has(meta.group)) byGroup.set(meta.group, []);
    byGroup.get(meta.group).push(meta);
  }
  for (const [group, items] of byGroup.entries()) {
    const heading = document.createElement("div");
    heading.className = "scope-group-title";
    heading.textContent = group;
    dom.signalsList.appendChild(heading);
    for (const meta of items) {
      dom.signalsList.appendChild(
        buildSignalPickerOption(meta, activeSet, (cb, id) => actions.toggleSignalCheckbox(cb, id)),
      );
    }
  }
}

function renderScopeLegendDom(legendEl, traces, mutedIds, actions) {
  if (!legendEl) return;
  const key = traces.map((t) => `${t.id}:${t.color}:${t.removable}`).join("|");
  if (legendEl.dataset.key !== key) {
    legendEl.dataset.key = key;
    legendEl.innerHTML = "";
    for (const tr of traces) {
      const item = document.createElement("span");
      item.className = "scope-legend-item";
      item.dataset.traceId = tr.id;
      item.dataset.hidden = String(mutedIds.has(tr.id));
      item.title = `${tr.fullLabel} · Click to toggle visibility`;
      item.addEventListener("click", () => {
        if (mutedIds.has(tr.id)) mutedIds.delete(tr.id);
        else mutedIds.add(tr.id);
        item.dataset.hidden = String(mutedIds.has(tr.id));
        actions.scheduleDraw();
      });
      const dot = document.createElement("i");
      dot.className = "scope-dot";
      dot.style.background = tr.color;
      const name = document.createElement("span");
      name.className = "scope-legend-name";
      name.textContent = tr.label;
      const val = document.createElement("span");
      val.className = "scope-legend-val mono-num";
      item.append(dot, name, val);
      if (tr.removable) {
        const xBtn = document.createElement("button");
        xBtn.type = "button";
        xBtn.className = "scope-unpin";
        xBtn.setAttribute("aria-label", `Remove ${tr.fullLabel}`);
        xBtn.textContent = "×";
        xBtn.addEventListener("click", (ev) => {
          ev.stopPropagation();
          actions.unpinSignal(tr.id);
        });
        item.appendChild(xBtn);
      }
      legendEl.appendChild(item);
    }
  }
  traces.forEach((tr, i) => {
    const item = legendEl.children[i];
    if (item) item.dataset.hidden = String(mutedIds.has(tr.id));
    const valEl = item?.querySelector(".scope-legend-val");
    if (valEl) {
      const latestVal = tr.series.latest();
      setText(
        valEl,
        Number.isFinite(latestVal)
          ? tr.unit === "°"
            ? formatDeg(latestVal)
            : formatMeasurement(latestVal, tr.unit)
          : "—",
      );
    }
  });
}

function exportVisibleCsv(traces, mutedIds, lastTRange) {
  const visible = traces.filter((t) => !mutedIds.has(t.id));
  if (visible.length === 0) return;
  const csv = buildTimeSeriesCsv(visible, lastTRange.tMin, lastTRange.tMax);
  const blob = new Blob([csv], { type: "text/csv;charset=utf-8" });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = `onboard-telemetry-${Date.now()}.csv`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function bindScopeToolbarEvents(dom, state, store, actions) {
  dom.collapseBtn?.addEventListener("click", () => {
    state.collapsed = !state.collapsed;
    actions.syncToolbar();
    if (!state.collapsed) actions.scheduleDraw();
  });
  dom.pauseBtn?.addEventListener("click", () => {
    state.liveFollow = !state.liveFollow;
    if (state.liveFollow) state.viewEndSec = store.latestTimeSec;
    actions.syncToolbar();
    actions.scheduleDraw();
  });
  dom.autoYBtn?.addEventListener("click", () => {
    state.autoY = !state.autoY;
    actions.syncToolbar();
    actions.scheduleDraw();
  });
  dom.zoomInBtn?.addEventListener("click", () => actions.zoomTime(0.65, 1));
  dom.zoomOutBtn?.addEventListener("click", () => actions.zoomTime(1.5, 1));
  dom.fitBtn?.addEventListener("click", actions.resetView);
  dom.clearBtn?.addEventListener("click", () => {
    store.clearData();
    actions.resetView();
  });
  dom.csvBtn?.addEventListener("click", () => {
    exportVisibleCsv(actions.activeTraces(), state.mutedIds, state.lastTRange);
  });
  dom.signalsFilter?.addEventListener("input", actions.rebuildSignalPicker);
  dom.signalsDropdown?.addEventListener("toggle", () => {
    if (dom.signalsDropdown.open) actions.rebuildSignalPicker();
  });
  document.addEventListener("click", (e) => {
    if (dom.signalsDropdown?.open && !dom.signalsDropdown.contains(e.target)) {
      dom.signalsDropdown.open = false;
    }
  });
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && dom.signalsDropdown?.open) {
      dom.signalsDropdown.open = false;
    }
  });
}

function applyBoxZoomSelection(canvas, state, actions) {
  const { plotW, plotH } = computePlotRect(canvas);
  const xMin = Math.min(state.boxState.x0, state.boxState.x1);
  const xMax = Math.max(state.boxState.x0, state.boxState.x1);
  const yMin = Math.min(state.boxState.y0, state.boxState.y1);
  const yMax = Math.max(state.boxState.y0, state.boxState.y1);
  if (xMax - xMin < 10 || yMax - yMin < 10) return;

  const t0 = state.lastTRange.tMin + ((xMin - SCOPE_PAD.l) / plotW) * state.viewSpanSec;
  const t1 = state.lastTRange.tMin + ((xMax - SCOPE_PAD.l) / plotW) * state.viewSpanSec;
  const ySpan = state.lastBounds.hi - state.lastBounds.lo;
  const vTop = state.lastBounds.hi - ((yMin - SCOPE_PAD.t) / plotH) * ySpan;
  const vBot = state.lastBounds.hi - ((yMax - SCOPE_PAD.t) / plotH) * ySpan;
  state.liveFollow = false;
  state.autoY = false;
  state.viewSpanSec = Math.max(MIN_SPAN_SEC, t1 - t0);
  state.viewEndSec = t1;
  state.yLo = Math.min(vBot, vTop);
  state.yHi = Math.max(vBot, vTop);
  actions.syncToolbar();
}

function bindScopeCanvasEvents(canvas, state, store, actions) {
  canvas.addEventListener("pointerdown", (e) => {
    if (e.button !== 0) return;
    const rect = canvas.getBoundingClientRect();
    const x = e.clientX - rect.left;
    const y = e.clientY - rect.top;
    canvas.setPointerCapture?.(e.pointerId);
    if (e.shiftKey) {
      state.boxState = { pointerId: e.pointerId, x0: x, y0: y, x1: x, y1: y };
      canvas.dataset.mode = "box";
      return;
    }
    state.liveFollow = false;
    state.panState = {
      pointerId: e.pointerId,
      startX: e.clientX,
      startY: e.clientY,
      startEnd: Number.isFinite(state.viewEndSec) ? state.viewEndSec : store.latestTimeSec,
      startLo: state.lastBounds.lo,
      startHi: state.lastBounds.hi,
    };
    canvas.dataset.dragging = "true";
    actions.syncToolbar();
  });

  canvas.addEventListener("pointermove", (e) => {
    const rect = canvas.getBoundingClientRect();
    const x = e.clientX - rect.left;
    const y = e.clientY - rect.top;
    const { plotW, plotH } = computePlotRect(canvas);
    state.hoverPt = { x, y };
    if (state.boxState && state.boxState.pointerId === e.pointerId) {
      state.boxState.x1 = Math.max(SCOPE_PAD.l, Math.min(SCOPE_PAD.l + plotW, x));
      state.boxState.y1 = Math.max(SCOPE_PAD.t, Math.min(SCOPE_PAD.t + plotH, y));
    } else if (state.panState && state.panState.pointerId === e.pointerId) {
      const dxSec = ((e.clientX - state.panState.startX) / plotW) * state.viewSpanSec;
      state.viewEndSec = state.panState.startEnd - dxSec;
      if (!state.autoY) {
        const dyVal = ((e.clientY - state.panState.startY) / plotH) * (state.panState.startHi - state.panState.startLo);
        state.yLo = state.panState.startLo + dyVal;
        state.yHi = state.panState.startHi + dyVal;
      }
    }
    actions.scheduleDraw();
  });

  const finishPointer = (e) => {
    if (state.boxState && state.boxState.pointerId === e.pointerId) {
      applyBoxZoomSelection(canvas, state, actions);
      state.boxState = null;
      delete canvas.dataset.mode;
      canvas.releasePointerCapture?.(e.pointerId);
      actions.scheduleDraw();
    } else if (state.panState && state.panState.pointerId === e.pointerId) {
      state.panState = null;
      delete canvas.dataset.dragging;
      canvas.releasePointerCapture?.(e.pointerId);
    }
  };
  canvas.addEventListener("pointerup", finishPointer);
  canvas.addEventListener("pointercancel", finishPointer);
  canvas.addEventListener("pointerleave", () => {
    if (!state.panState && !state.boxState) {
      state.hoverPt = null;
      actions.scheduleDraw();
    }
  });

  canvas.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      const rect = canvas.getBoundingClientRect();
      const x = e.clientX - rect.left;
      const y = e.clientY - rect.top;
      const { plotW, plotH } = computePlotRect(canvas);
      const factor = e.deltaY > 0 ? 1.18 : 1 / 1.18;
      if (e.altKey || x < SCOPE_PAD.l) {
        state.autoY = false;
        const frac = Math.max(0, Math.min(1, (y - SCOPE_PAD.t) / plotH));
        const anchorV = state.lastBounds.hi - frac * (state.lastBounds.hi - state.lastBounds.lo);
        const nextSpan = Math.max(1e-3, (state.lastBounds.hi - state.lastBounds.lo) * factor);
        state.yHi = anchorV + frac * nextSpan;
        state.yLo = state.yHi - nextSpan;
        actions.syncToolbar();
        actions.scheduleDraw();
      } else {
        const ratio = Math.max(0, Math.min(1, (x - SCOPE_PAD.l) / plotW));
        actions.zoomTime(factor, ratio);
      }
    },
    { passive: false },
  );
  canvas.addEventListener("dblclick", actions.resetView);
}

function bindScopeResizeHandle(resizeHandle, cardEl, scheduleDraw) {
  if (!resizeHandle || !cardEl) return;
  let drag = null;
  resizeHandle.addEventListener("pointerdown", (e) => {
    if (e.button !== 0) return;
    drag = { id: e.pointerId, y0: e.clientY, h0: cardEl.getBoundingClientRect().height };
    resizeHandle.setPointerCapture?.(e.pointerId);
  });
  resizeHandle.addEventListener("pointermove", (e) => {
    if (!drag || drag.id !== e.pointerId) return;
    const nextH = Math.max(140, Math.min(420, Math.round(drag.h0 + (e.clientY - drag.y0))));
    cardEl.style.height = `${nextH}px`;
    scheduleDraw();
  });
  const endResize = (e) => {
    if (!drag || drag.id !== e.pointerId) return;
    resizeHandle.releasePointerCapture?.(e.pointerId);
    drag = null;
  };
  resizeHandle.addEventListener("pointerup", endResize);
  resizeHandle.addEventListener("pointercancel", endResize);
}

export function initTelemetryScope({ getActiveSignalId }) {
  const dom = collectScopeDom();
  if (!dom.canvas) {
    return { pushSnapshot() {}, notifyActiveSignalChange() {} };
  }

  const ctx = dom.canvas.getContext("2d");
  const store = new TelemetryStore();
  const state = {
    selectedIds: [],
    userPickedSignals: false,
    lastFollowedUnit: "",
    mutedIds: new Set(),
    collapsed: false,
    liveFollow: true,
    autoY: true,
    viewSpanSec: DEFAULT_SPAN_SEC,
    viewEndSec: NaN,
    yLo: -1,
    yHi: 1,
    lastBounds: { lo: -1, hi: 1 },
    lastTRange: { tMin: 0, tMax: DEFAULT_SPAN_SEC },
    hoverPt: null,
    panState: null,
    boxState: null,
    populatedOrderKey: "",
    rafPending: false,
    dirty: true,
  };

  function activeTraces() {
    let ids = state.selectedIds.filter((id) => store.series.has(id));
    if (!state.userPickedSignals || ids.length === 0) {
      const activeId = getActiveSignalId?.() || "";
      const fallbackId = activeId && store.series.has(activeId) ? activeId : store.order[0] || "";
      ids = fallbackId && store.series.has(fallbackId) ? [fallbackId] : [];
    }
    return ids.slice(0, MAX_ACTIVE_SIGNALS).map((id, idx) => {
      const meta = store.meta.get(id);
      return {
        id,
        label: meta?.label || id,
        fullLabel: meta?.fullLabel || id,
        unit: meta?.unit || "",
        limits: meta?.limits || null,
        series: store.series.get(id),
        color: TRACE_COLORS[idx % TRACE_COLORS.length],
        removable: state.userPickedSignals && ids.length > 1,
      };
    });
  }

  function syncToolbar() {
    if (dom.collapseBtn) {
      dom.collapseBtn.setAttribute("aria-expanded", String(!state.collapsed));
      setText(dom.collapseBtn, state.collapsed ? "Show" : "Hide");
    }
    if (dom.bodyEl) dom.bodyEl.hidden = state.collapsed;
    if (dom.pauseBtn) {
      dom.pauseBtn.setAttribute("aria-pressed", String(!state.liveFollow));
      setText(dom.pauseBtn, state.liveFollow ? "Live" : "Paused");
    }
    if (dom.autoYBtn) dom.autoYBtn.setAttribute("aria-pressed", String(state.autoY));
    if (dom.signalsSummary) {
      const count = activeTraces().length;
      setText(dom.signalsSummary, count > 0 ? `Signals (${count}) ▾` : "Signals ▾");
    }
  }

  function scheduleDraw() {
    state.dirty = true;
    if (state.rafPending) return;
    state.rafPending = true;
    requestAnimationFrame(() => {
      state.rafPending = false;
      if (state.dirty) {
        state.dirty = false;
        draw();
      }
    });
  }

  function rebuildSignalPicker() {
    rebuildSignalPickerDom(dom, state, store, activeTraces, actions);
  }

  function draw() {
    if (state.collapsed) return;
    const traces = activeTraces();
    const visible = traces.filter((t) => !state.mutedIds.has(t.id));
    renderScopeLegendDom(dom.legendEl, traces, state.mutedIds, actions);
    if (!ctx) return;

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = computePlotRect(dom.canvas);
    const targetW = Math.round(rect.cssW * dpr);
    const targetH = Math.round(rect.cssH * dpr);
    if (dom.canvas.width !== targetW || dom.canvas.height !== targetH) {
      dom.canvas.width = targetW;
      dom.canvas.height = targetH;
    }

    const { tLatest, tMin, tMax } = computeTimeWindow(store, state.liveFollow, state.viewEndSec, state.viewSpanSec);
    state.viewEndSec = tMax;
    state.lastTRange = { tMin, tMax };

    if (state.autoY) {
      const bounds = computeAutoYBounds(visible, tMin, tMax);
      state.yLo = bounds.lo;
      state.yHi = bounds.hi;
    }
    state.lastBounds = { lo: state.yLo, hi: state.yHi };
    const { ySpan, xOf, yOf } = createPlotTransform(rect, tMin, state.viewSpanSec, state.yLo, state.yHi);

    ctx.save();
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, rect.cssW, rect.cssH);
    ctx.font = '10px "JetBrains Mono", ui-monospace, monospace';

    drawScopeGrid(ctx, rect, xOf, yOf, { yLo: state.yLo, yHi: state.yHi, ySpan, tMin, tMax, tLatest });

    ctx.save();
    ctx.beginPath();
    ctx.rect(SCOPE_PAD.l, SCOPE_PAD.t, rect.plotW, rect.plotH);
    ctx.clip();

    drawLimitGuides(ctx, rect, yOf, visible.length === 1 ? visible[0].limits : null, state.yLo, state.yHi);
    drawWaveforms(ctx, rect, visible, tMin, tMax, xOf, yOf);
    drawScopeOverlay(
      ctx,
      rect,
      visible,
      { boxState: state.boxState, hoverPt: state.hoverPt },
      { tMin, tLatest, viewSpanSec: state.viewSpanSec, ySpan, yOf },
      dom.tooltipEl,
    );

    ctx.restore();
    ctx.restore();
  }

  function zoomTime(factor, anchorRatio = 0.5) {
    const tLatest = Number.isFinite(store.latestTimeSec) ? store.latestTimeSec : 0;
    const tEarliest = Number.isFinite(store.earliestTimeSec) ? store.earliestTimeSec : tLatest;
    const maxSpan = Math.max(DEFAULT_SPAN_SEC, tLatest - tEarliest + 1);
    const prevSpan = state.viewSpanSec;
    const nextSpan = Math.max(MIN_SPAN_SEC, Math.min(maxSpan, prevSpan * factor));
    if (!state.liveFollow && Number.isFinite(state.viewEndSec)) {
      const anchorT = state.viewEndSec - (1 - anchorRatio) * prevSpan;
      state.viewEndSec = anchorT + (1 - anchorRatio) * nextSpan;
    }
    state.viewSpanSec = nextSpan;
    syncToolbar();
    scheduleDraw();
  }

  function resetView() {
    state.liveFollow = true;
    state.autoY = true;
    state.viewSpanSec = DEFAULT_SPAN_SEC;
    state.viewEndSec = store.latestTimeSec;
    syncToolbar();
    scheduleDraw();
  }

  const actions = {
    activeTraces,
    syncToolbar,
    scheduleDraw,
    rebuildSignalPicker,
    zoomTime,
    resetView,
    toggleSignalCheckbox(cb, id) {
      const cur = activeTraces().map((t) => t.id);
      if (cb.checked) {
        if (!cur.includes(id)) {
          if (cur.length >= MAX_ACTIVE_SIGNALS) {
            cb.checked = false;
            return;
          }
          state.selectedIds = [...cur, id];
        } else {
          state.selectedIds = cur;
        }
        state.userPickedSignals = true;
      } else {
        state.selectedIds = cur.filter((x) => x !== id);
        state.mutedIds.delete(id);
        if (state.selectedIds.length === 0) state.userPickedSignals = false;
      }
      syncToolbar();
      scheduleDraw();
    },
    unpinSignal(id) {
      state.mutedIds.delete(id);
      state.selectedIds = state.selectedIds.filter((x) => x !== id);
      if (state.selectedIds.length === 0) state.userPickedSignals = false;
      state.populatedOrderKey = "";
      rebuildSignalPicker();
      syncToolbar();
      scheduleDraw();
    },
  };

  bindScopeToolbarEvents(dom, state, store, actions);
  bindScopeCanvasEvents(dom.canvas, state, store, actions);
  bindScopeResizeHandle(dom.resizeHandle, dom.cardEl, scheduleDraw);

  if (typeof ResizeObserver !== "undefined") {
    new ResizeObserver(() => scheduleDraw()).observe(dom.canvas);
  }
  syncToolbar();

  return {
    pushSnapshot(snap, bodyJointNames) {
      if (!snap) return;
      const prevOrderLen = store.order.length;
      store.ingestSnapshot(snap, bodyJointNames);
      if (store.order.length !== prevOrderLen) {
        rebuildSignalPicker();
      }
      if (state.liveFollow && !state.collapsed) scheduleDraw();
    },

    notifyActiveSignalChange(signalId, expandIfCollapsed = false) {
      if (expandIfCollapsed && state.collapsed) state.collapsed = false;
      const nextUnit = store.meta.get(signalId)?.unit || "";
      if (nextUnit && state.lastFollowedUnit && nextUnit !== state.lastFollowedUnit) {
        state.autoY = true;
      }
      if (nextUnit) state.lastFollowedUnit = nextUnit;

      if (state.userPickedSignals && state.selectedIds.length > 1) {
        if (signalId && store.series.has(signalId) && !state.selectedIds.includes(signalId)) {
          state.selectedIds = [...state.selectedIds.slice(0, MAX_ACTIVE_SIGNALS - 1), signalId];
        }
        state.mutedIds.delete(signalId);
      } else {
        state.userPickedSignals = false;
        state.selectedIds = [];
        state.mutedIds.delete(signalId);
      }
      state.populatedOrderKey = "";
      rebuildSignalPicker();
      syncToolbar();
      state.dirty = false;
      draw();
    },
  };
}
