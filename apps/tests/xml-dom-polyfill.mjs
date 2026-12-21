/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Node test-only `DOMParser` polyfill for exercising `parseUrdfDocument()` outside a browser.
 * Never loaded in browser production code.
 */

function decodeXmlEntities(text) {
  return String(text || "").replace(/&(#x[0-9a-fA-F]+|#\d+|amp|lt|gt|quot|apos);/g, (m, ent) => {
    if (ent === "amp") return "&";
    if (ent === "lt") return "<";
    if (ent === "gt") return ">";
    if (ent === "quot") return '"';
    if (ent === "apos") return "'";
    if (ent.startsWith("#x")) return String.fromCodePoint(parseInt(ent.slice(2), 16));
    if (ent.startsWith("#")) return String.fromCodePoint(parseInt(ent.slice(1), 10));
    return m;
  });
}

function makeParserErrorDoc(reason) {
  const errNode = { localName: "parsererror", textContent: reason, attrs: {}, children: [], getAttribute: () => null };
  return {
    documentElement: errNode,
    querySelector(sel) {
      return sel === "parsererror" ? errNode : null;
    },
  };
}

export class TestDomParser {
  parseFromString(xmlText) {
    const cleaned = String(xmlText || "")
      .replace(/<\?[\s\S]*?\?>/g, "")
      .replace(/<!--[\s\S]*?-->/g, "");
    const root = { localName: "#doc", attrs: {}, children: [] };
    const stack = [root];
    const tagRe = /<\s*(\/)?\s*([A-Za-z_][\w:.-]*)([^>]*?)(\/?)\s*>/g;
    const attrRe = /([A-Za-z_][\w:.-]*)\s*=\s*(?:"([^"]*)"|'([^']*)')/g;
    let match;
    while ((match = tagRe.exec(cleaned)) !== null) {
      const [, closing, rawName, attrStr, selfClosing] = match;
      const localName = rawName.includes(":") ? rawName.split(":").pop() : rawName;
      if (closing) {
        if (stack.length <= 1 || stack[stack.length - 1].localName !== localName) {
          return makeParserErrorDoc(`Mismatched closing tag </${localName}>`);
        }
        stack.pop();
        continue;
      }
      const attrs = {};
      let am;
      attrRe.lastIndex = 0;
      while ((am = attrRe.exec(attrStr)) !== null) {
        attrs[am[1]] = decodeXmlEntities(am[2] ?? am[3] ?? "");
      }
      const node = {
        localName,
        attrs,
        children: [],
        getAttribute(key) {
          return Object.prototype.hasOwnProperty.call(this.attrs, key) ? this.attrs[key] : null;
        },
      };
      stack[stack.length - 1].children.push(node);
      if (!selfClosing) stack.push(node);
    }
    if (stack.length !== 1 || root.children.length !== 1) {
      return makeParserErrorDoc("Unclosed or non-single root XML document");
    }
    return {
      documentElement: root.children[0],
      querySelector() {
        return null;
      },
    };
  }
}

export function installTestDomParser() {
  if (typeof globalThis.DOMParser !== "function") {
    globalThis.DOMParser = TestDomParser;
  }
}
