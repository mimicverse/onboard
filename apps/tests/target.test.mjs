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

const { parseRobotTarget } = await import(
  "../operator-console/web/js/target.js"
);

test("parses bare IP, IP:port, IPv6, and explicit HTTP/HTTPS robot addresses", () => {
  assert.equal(parseRobotTarget("192.0.2.10"), "https://192.0.2.10");
  assert.equal(parseRobotTarget("192.0.2.10:443"), "https://192.0.2.10");
  assert.equal(parseRobotTarget("192.0.2.10:8088"), "http://192.0.2.10:8088");
  assert.equal(parseRobotTarget("http://192.0.2.10:8088"), "http://192.0.2.10:8088");
  assert.equal(parseRobotTarget("https://192.0.2.10:8443"), "https://192.0.2.10:8443");
  assert.equal(parseRobotTarget("fe80::1"), "https://[fe80::1]");
});

test("rejects paths, queries, hostnames, and empty robot inputs", () => {
  for (const invalid of ["", "robot.local", "http://192.0.2.10:8088/path", "192.0.2.10?x=1", "user@192.0.2.10"]) {
    assert.throws(() => parseRobotTarget(invalid));
  }
});
