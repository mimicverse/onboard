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

test("parses bare IP, localhost, .local, IP:port, IPv6, and explicit HTTP/HTTPS robot addresses", () => {
  assert.equal(parseRobotTarget("192.0.2.10"), "http://192.0.2.10:8088");
  assert.equal(parseRobotTarget("192.0.2.10:443"), "https://192.0.2.10");
  assert.equal(parseRobotTarget("192.0.2.10:8088"), "http://192.0.2.10:8088");
  assert.equal(parseRobotTarget("http://192.0.2.10:8088"), "http://192.0.2.10:8088");
  assert.equal(parseRobotTarget("https://192.0.2.10:8443"), "https://192.0.2.10:8443");
  assert.equal(parseRobotTarget("fe80::1"), "http://[fe80::1]:8088");
  assert.equal(parseRobotTarget("localhost"), "http://localhost:8088");
  assert.equal(parseRobotTarget("localhost:8080"), "http://localhost:8080");
  assert.equal(parseRobotTarget("m32.local"), "http://m32.local:8088");
  assert.equal(parseRobotTarget("m32.local:8088"), "http://m32.local:8088");
  assert.equal(parseRobotTarget("https://m32.local"), "https://m32.local");
});

test("rejects paths, queries, external hostnames, and empty robot inputs", () => {
  for (const invalid of ["", "robot.example.com", "http://192.0.2.10:8088/path", "192.0.2.10?x=1", "user@192.0.2.10", ".local"]) {
    assert.throws(() => parseRobotTarget(invalid));
  }
});
