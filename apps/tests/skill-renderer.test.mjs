/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import test from "node:test";

globalThis.document = {
  querySelector: () => ({ content: "test-instance" }),
  getElementById: () => null,
  body: { dataset: { taskConfigured: "true" } },
  hidden: false,
  hasFocus: () => true,
};

const { switchFailureMessage, formatRunSummary, composeStatusSummary } = await import(
  "../operator-console/web/js/skill/renderer.js"
);

const switchedSubmit = { action: "submit", fromExecution: "14" };

test("omits raw closure reason after a switched run already acquired a grant", () => {
  const result = switchFailureMessage(
    { state: "Interrupted", reason: "the original locomotion authorization is closed" },
    switchedSubmit,
    { grant: "65", preparation_denied: null },
    "confirmed",
  );
  assert.equal(result, "");
});

test("omits raw closure reason while handback is unloaded or unconfirmed", () => {
  for (const state of ["", "unconfirmed", undefined]) {
    assert.equal(
      switchFailureMessage(
        { state: "Interrupted", reason: "the original locomotion authorization is closed" },
        switchedSubmit,
        undefined,
        state,
      ),
      "",
    );
  }
});

test("formats preparation_denied even when a grant exists and ignores whitespace-only denial", () => {
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "the original locomotion authorization is closed" },
      switchedSubmit,
      { grant: "65", preparation_denied: "enable rejected" },
      "confirmed",
    ),
    "Enable rejected.",
  );
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "handoff failed before acquire" },
      switchedSubmit,
      { grant: null, preparation_denied: "   " },
      "settled",
    ),
    "Handoff failed before acquire.",
  );
});

test("formats task reason as a sentence when a settled switch fails before acquiring a grant", () => {
  assert.equal(
    switchFailureMessage(
      {
        state: "Interrupted",
        reason: "the original manual grant did not confirm support for the handoff",
      },
      switchedSubmit,
      { grant: null, preparation_denied: null },
      "settled",
    ),
    "The original manual grant did not confirm support for the handoff.",
  );
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "Handoff rejected!" },
      switchedSubmit,
      undefined,
      "settled",
    ),
    "Handoff rejected!",
  );
});

test("handles non-string reasons safely and ignores non-switch runs", () => {
  assert.equal(
    switchFailureMessage({ state: "Interrupted", reason: 42 }, switchedSubmit, undefined, "settled"),
    "",
  );
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "the original locomotion authorization is closed" },
      { action: "submit" },
      undefined,
      "settled",
    ),
    "",
  );
  assert.equal(
    switchFailureMessage({ state: "Succeeded", reason: "unused" }, switchedSubmit, undefined, "settled"),
    "",
  );
});

test("reports task reason when handback is confirmed with no acquired grant", () => {
  assert.equal(
    switchFailureMessage(
      { state: "Interrupted", reason: "handoff pre-check rejected" },
      switchedSubmit,
      { grant: null, preparation_denied: null },
      "confirmed",
    ),
    "Handoff pre-check rejected.",
  );
});

test("composes full run summary with switch failure, device release, and initial pose", () => {
  assert.equal(
    formatRunSummary({
      result: "Run interrupted.",
      switchFailure: "Handoff pre-check rejected.",
      release: "Device released.",
      returnedToInitialPose: true,
      initialPoseMessage: "Returned to the starting posture.",
      request: "",
    }),
    "Run interrupted. Handoff pre-check rejected. Device released. Returned to the starting posture.",
  );
});

test("deduplicates matching reason when both fromExecution and switchFailure are present", () => {
  const baseSummary = formatRunSummary({
    result: "Run interrupted.",
    switchFailure: switchFailureMessage(
      { state: "Interrupted", reason: "entry limits exceeded" },
      switchedSubmit,
      { grant: null, preparation_denied: null },
      "confirmed",
    ),
    release: "Device released.",
    returnedToInitialPose: false,
  });
  assert.equal(
    composeStatusSummary(
      baseSummary,
      { skill: "quadrupedal_walk", taskId: "22", reason: "entry limits exceeded" },
      "21",
      (id) => (id === "quadrupedal_walk" ? "Quadrupedal Walk" : id),
    ),
    "Quadrupedal Walk (Task 22) could not start (entry limits exceeded). Task 21 · Run interrupted. Device released.",
  );
  assert.equal(
    composeStatusSummary(
      baseSummary,
      { skill: "quadrupedal_walk", taskId: "22", reason: "different switch reason" },
      "21",
      (id) => (id === "quadrupedal_walk" ? "Quadrupedal Walk" : id),
    ),
    "Quadrupedal Walk (Task 22) could not start (different switch reason). Task 21 · Run interrupted. Entry limits exceeded. Device released.",
  );
});
