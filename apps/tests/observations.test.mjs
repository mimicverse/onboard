/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import assert from "node:assert/strict";
import test from "node:test";

globalThis.document = {
  querySelector: () => ({ content: "test-instance" }),
  getElementById: () => null,
  body: { dataset: { taskConfigured: "false" } },
  hidden: false,
  hasFocus: () => true,
};

const { splitNdjsonLines } = await import("../operator-console/web/js/api.js");
const { nextObservationDelay, formatGimbalFault } = await import(
  "../operator-console/web/js/observations.js"
);

test("decodes gimbal firmware fault codes with operator guidance", () => {
  assert.equal(formatGimbalFault(0), "0");
  assert.equal(formatGimbalFault(32), "32 (Initialization locked (power-cycle required))");
  assert.equal(formatGimbalFault(99), "99");
});

test("schedules next observation poll well before the shortest server validity window expires", () => {
  assert.equal(
    nextObservationDelay({ standby_feedback_valid_for_ms: 180 }, 1000, 1020),
    80,
  );
  assert.equal(
    nextObservationDelay(
      {
        standby_feedback_valid_for_ms: 500,
        body_feedback_valid_for_ms: 300,
        gimbal_observation: { gimbal: { body_joints_valid_for_ms: 200 } },
      },
      1000,
      1020,
    ),
    90,
  );
});

test("clamps observation delay between the 50 ms floor and default 250 ms refresh", () => {
  assert.equal(
    nextObservationDelay({ standby_feedback_valid_for_ms: 40 }, 1000, 1010),
    50,
  );
  assert.equal(
    nextObservationDelay({ standby_feedback_valid_for_ms: 1000 }, 1000, 1010),
    250,
  );
  assert.equal(nextObservationDelay({}, 1000, 1010), 250);
});

test("splits streaming NDJSON chunks across arbitrary packet boundaries", () => {
  const first = splitNdjsonLines("", '{"connected":true}\n{"connected":');
  assert.deepEqual(first.lines, ['{"connected":true}']);
  assert.equal(first.remainder, '{"connected":');
  const second = splitNdjsonLines(first.remainder, 'false}\n\n{"connected":true}\n');
  assert.deepEqual(second.lines, ['{"connected":false}', '{"connected":true}']);
  assert.equal(second.remainder, "");
});
