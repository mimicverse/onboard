/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Onboard Studio v0.6.0 Web Console entrypoint.
 * Target host switcher, unified Joints / Skills / Agent / Tools navigation, and adaptive SSE stream.
 */

import { API_ROUTES, createCatalogLoader, initPopoverAutoClose } from "./api.js";
import { element, resolveConnectionState, setText } from "./dom.js";
import { initControlPanel } from "./control.js";
import { initMediaPanel } from "./media.js";
import { initRecorderPanel } from "./recorder.js";
import { initRobotView } from "./robot-view.js";
import { initSkillPanel } from "./skill.js";
import { onStateSnapshot, startAdaptiveEventStream } from "./stream.js";
import { initVoicePanel } from "./voice.js";

const RECENT_TARGETS_KEY = "onboard_recent_targets";

function loadRecentTargets() {
  if (typeof localStorage === "undefined") return [];
  try {
    const raw = localStorage.getItem(RECENT_TARGETS_KEY);
    const parsed = raw ? JSON.parse(raw) : [];
    return Array.isArray(parsed)
      ? parsed.filter((u) => typeof u === "string" && /^https?:\/\//i.test(u))
      : [];
  } catch (err) {
    console.warn("Unable to read saved target hosts from localStorage:", err);
    return [];
  }
}

function saveRecentTarget(origin) {
  if (typeof localStorage === "undefined") return;
  try {
    const list = [origin, ...loadRecentTargets().filter((u) => u !== origin)].slice(0, 5);
    localStorage.setItem(RECENT_TARGETS_KEY, JSON.stringify(list));
  } catch (err) {
    console.warn("Unable to save recent target host to localStorage:", err);
  }
}

function normalizeTargetUrl(raw) {
  const trimmed = String(raw || "").trim();
  if (!trimmed) return "";
  const withProto = /^https?:\/\//i.test(trimmed) ? trimmed : `http://${trimmed}`;
  const parsed = new URL(withProto);
  if (parsed.protocol !== "http:" && parsed.protocol !== "https:") {
    throw new Error("Only http:// or https:// hosts are supported");
  }
  return parsed.origin;
}

function resolveCurrentHostLabel() {
  const injected =
    typeof document !== "undefined" ? document.querySelector(".backend-tag")?.textContent?.trim() || "" : "";
  if (injected && !injected.startsWith("<!--")) return injected;
  return "Current host";
}

function initTargetSwitcher() {
  const addrEl = element("target-address");
  const listEl = element("target-list");
  const form = element("target-connect-form");
  const input = element("target-url-input");
  const errEl = element("target-error");
  const currentOrigin = window.location.origin;

  if (addrEl) setText(addrEl, window.location.host);
  saveRecentTarget(currentOrigin);

  function renderPresets() {
    if (!listEl) return;
    listEl.innerHTML = "";
    const candidates = [currentOrigin, ...loadRecentTargets()];
    const seen = new Set();
    const currentLabel = resolveCurrentHostLabel();
    for (const origin of candidates) {
      if (seen.has(origin)) continue;
      seen.add(origin);
      const isCurrent = origin === currentOrigin;
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "target-choice";
      btn.dataset.current = String(isCurrent);
      btn.disabled = isCurrent;
      const copy = document.createElement("span");
      const title = document.createElement("span");
      title.className = "target-choice-title";
      title.textContent = isCurrent ? currentLabel : "Saved host";
      const host = document.createElement("span");
      host.className = "target-choice-host mono-num";
      host.textContent = origin.replace(/^https?:\/\//i, "");
      copy.append(title, host);
      const badge = document.createElement("span");
      badge.className = "target-choice-badge";
      badge.textContent = isCurrent ? "Current" : "Switch";
      btn.append(copy, badge);
      btn.addEventListener("click", () => {
        window.location.assign(`${origin}/`);
      });
      listEl.appendChild(btn);
    }
  }

  renderPresets();

  form?.addEventListener("submit", (e) => {
    e.preventDefault();
    if (errEl) {
      errEl.hidden = true;
      setText(errEl, "");
    }
    try {
      const origin = normalizeTargetUrl(input?.value);
      if (!origin) return;
      saveRecentTarget(origin);
      window.location.assign(`${origin}/`);
    } catch (err) {
      if (errEl) {
        errEl.hidden = false;
        setText(errEl, err?.message || "Enter a valid host or URL");
      }
    }
  });
}

function initInspectorTabs() {
  const buttons = Array.from(document.querySelectorAll(".inspector-tabs .tab-btn"));
  const panels = Array.from(document.querySelectorAll(".tab-panel"));
  if (!buttons.length || !panels.length) return;
  function selectTab(tabId) {
    for (const btn of buttons) {
      btn.setAttribute("aria-selected", String(btn.dataset.tab === tabId));
    }
    for (const panel of panels) {
      panel.hidden = panel.id !== `panel-${tabId}`;
    }
  }
  for (const btn of buttons) {
    btn.addEventListener("click", () => selectTab(btn.dataset.tab));
  }
  element("system-health-pill")?.addEventListener("click", () => selectTab("tools"));
  element("power-health-pill")?.addEventListener("click", () => selectTab("tools"));
}

function bootstrap() {
  initTargetSwitcher();
  initPopoverAutoClose(["target-picker", "recorder-tracks-picker"]);
  initInspectorTabs();
  initRobotView();
  const catalogLoader = createCatalogLoader({ retry: true });
  initSkillPanel({ catalogLoader });
  initControlPanel();
  initMediaPanel();
  initVoicePanel({ catalogLoader });
  initRecorderPanel();

  const conn = element("connection");
  const connDot = element("connection-dot");
  onStateSnapshot((snap) => {
    catalogLoader.onSnapshot(snap);
    const status = resolveConnectionState(snap);
    if (conn) {
      conn.dataset.state = status.state;
      setText(conn, status.label);
    }
    if (connDot) {
      connDot.dataset.state = status.state;
      connDot.title = status.title;
    }
  });

  void catalogLoader.load({ force: false });
  startAdaptiveEventStream(API_ROUTES.EVENTS);
}

if (typeof document !== "undefined") {
  if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", bootstrap);
  else bootstrap();
}
