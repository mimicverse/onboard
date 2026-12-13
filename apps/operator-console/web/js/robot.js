/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  STARTUP_READ_RETRY_MS,
  consoleFetch,
  element,
  formatMeasurement,
  mediaOrigin,
} from "./api.js";
import { services } from "./bus.js";

export function initRobot() {
  const canvas = element("robot-canvas");
  if (!canvas) return;
  const status = element("robot-status");
  const turn = element("robot-turn");
  const poseDetails = element("robot-pose-details");
  const sampleDetail = element("robot-sample");
  const root = `${mediaOrigin}/api/media/robot/`;
  const EPSILON = 1e-8;

  function viewStatus(state, label) {
    status.dataset.state = state;
    if (status.textContent !== label) status.textContent = label;
  }

  async function load(url, read) {
    for (;;) {
      const signal = AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS);
      try {
        const response = await consoleFetch(url, { signal });
        if (response.ok) return await read(response);
        if (response.status !== 503) throw new Error("Preview asset is unavailable");
      } catch (error) {
        if (
          !(error instanceof TypeError) &&
          error.name !== "TimeoutError" &&
          error.name !== "AbortError"
        ) {
          throw error;
        }
      }
      if (status.dataset.state !== "unavailable") {
        status.dataset.state = "unavailable";
        status.textContent = "Preview asset unavailable · retrying";
      }
      await new Promise((resolve) => setTimeout(resolve, STARTUP_READ_RETRY_MS));
    }
  }

  function assert(condition, message) {
    if (!condition) throw new Error(message);
  }

  function direct(node, name) {
    return [...node.children].filter((item) => item.localName === name);
  }

  function field(node, name, fallback) {
    const value = node?.getAttribute(name);
    if (value == null) return fallback;
    const values = value.trim().split(/\s+/).map(Number);
    assert(
      value.trim() && values.length === fallback.length && values.every(Number.isFinite),
      `Invalid ${name}`,
    );
    return values;
  }

  const zero = [0, 0, 0];
  const one = [1, 1, 1];
  const axisX = [1, 0, 0];
  const axisY = [0, 1, 0];
  const axisZ = [0, 0, 1];
  const identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  const unitCylinder = Symbol("unit cylinder");

  function multiply(a, b) {
    return b.map((_, i) => {
      const column = i & ~3;
      const row = i % 4;
      return (
        a[row] * b[column] +
        a[row + 4] * b[column + 1] +
        a[row + 8] * b[column + 2] +
        a[row + 12] * b[column + 3]
      );
    });
  }

  function translation([x, y, z]) {
    const matrix = identity.slice();
    matrix.splice(12, 3, x, y, z);
    return matrix;
  }

  function rotation([x, y, z], angle) {
    const c = Math.cos(angle);
    const s = Math.sin(angle);
    const d = 1 - c;
    return [
      c + x * x * d, y * x * d + z * s, z * x * d - y * s, 0,
      x * y * d - z * s, c + y * y * d, z * y * d + x * s, 0,
      x * z * d + y * s, y * z * d - x * s, c + z * z * d, 0,
      0, 0, 0, 1,
    ];
  }

  function worldTransform([x, y, z], [w, i, j, k]) {
    return [
      1 - 2 * (j * j + k * k), 2 * (i * j + w * k), 2 * (i * k - w * j), 0,
      2 * (i * j - w * k), 1 - 2 * (i * i + k * k), 2 * (j * k + w * i), 0,
      2 * (i * k + w * j), 2 * (j * k - w * i), 1 - 2 * (i * i + j * j), 0,
      x, y, z, 1,
    ];
  }

  function scale([x, y, z]) {
    return [x, 0, 0, 0, 0, y, 0, 0, 0, 0, z, 0, 0, 0, 0, 1];
  }

  function origin(node) {
    const source = direct(node, "origin")[0];
    const [roll, pitch, yaw] = field(source, "rpy", zero);
    return [
      translation(field(source, "xyz", zero)),
      rotation(axisZ, yaw),
      rotation(axisY, pitch),
      rotation(axisX, roll),
    ].reduce(multiply);
  }

  function point(matrix, [x, y, z]) {
    return [0, 1, 2].map(
      (i) => matrix[i] * x + matrix[i + 4] * y + matrix[i + 8] * z + matrix[i + 12],
    );
  }

  function box(min, max) {
    return {
      center: min.map((v, i) => (v + max[i]) / 2),
      half: min.map((v, i) => (max[i] - v) / 2),
    };
  }

  function projectedHalf(matrix, half, axis) {
    return (
      Math.abs(matrix[axis]) * half[0] +
      Math.abs(matrix[4 + axis]) * half[1] +
      Math.abs(matrix[8 + axis]) * half[2]
    );
  }

  async function loadRobot() {
    const manifest = await load(root + "manifest", (response) => response.json());
    const urdfUrl = new URL(root + manifest.urdf);
    const urdf = await load(urdfUrl, (response) => response.text());
    const doc = new DOMParser().parseFromString(urdf, "application/xml");
    const robot = doc.documentElement;
    assert(robot.localName === "robot", "Invalid URDF");
    const files = new Set(manifest.meshes.map((path) => root + path));
    const materials = new Map(
      direct(robot, "material").map((item) => [
        item.getAttribute("name"),
        field(direct(item, "color")[0], "rgba", [0.64, 0.76, 0.8, 1]),
      ]),
    );
    const links = new Map();
    for (const item of direct(robot, "link")) {
      const name = item.getAttribute("name");
      assert(name && !links.has(name), "Duplicate or unnamed URDF link");
      const visuals = direct(item, "visual").map((visual) => {
        const geometry = direct(visual, "geometry")[0];
        assert(geometry?.children.length === 1, "Invalid URDF visual geometry");
        const shape = geometry.firstElementChild;
        const material = direct(visual, "material")[0];
        const color = field(
          material && direct(material, "color")[0],
          "rgba",
          materials.get(material?.getAttribute("name")) ?? [0.64, 0.76, 0.8, 1],
        );
        const transform = origin(visual);
        if (shape.localName === "cylinder") {
          const radius = Number(shape.getAttribute("radius"));
          const length = Number(shape.getAttribute("length"));
          assert(
            [radius, length].every((size) => Number.isFinite(size) && size > 0),
            "Invalid URDF cylinder dimensions",
          );
          return {
            source: unitCylinder,
            transform: multiply(transform, scale([radius, radius, length])),
            color,
          };
        }
        assert(shape.localName === "mesh", "Unsupported URDF visual geometry");
        const filename = shape.getAttribute("filename");
        assert(filename, "URDF visual mesh has no filename");
        const url = new URL(filename, urdfUrl);
        assert(!url.search && !url.hash && files.has(url.href), "URDF mesh is outside the paired assets");
        const sizing = field(shape, "scale", one);
        assert(sizing.every((size) => size > 0), "Invalid mesh scale");
        return { source: url.href, transform: multiply(transform, scale(sizing)), color };
      });
      links.set(name, { visuals, children: [] });
    }
    const childLinks = new Set();
    const joints = new Map();
    for (const item of direct(robot, "joint")) {
      const name = item.getAttribute("name");
      const type = item.getAttribute("type");
      const parent = links.get(direct(item, "parent")[0]?.getAttribute("link"));
      const child = links.get(direct(item, "child")[0]?.getAttribute("link"));
      assert(
        name && !joints.has(name) && parent && child && !childLinks.has(child),
        "Invalid URDF joint tree",
      );
      assert(["fixed", "revolute", "continuous"].includes(type), "Unsupported URDF joint type");
      const axis = field(direct(item, "axis")[0], "xyz", axisX);
      const length = Math.hypot(...axis);
      assert(length > EPSILON, "Invalid URDF joint axis");
      const joint = {
        name,
        type,
        child,
        axis: axis.map((value) => value / length),
        transform: origin(item),
      };
      childLinks.add(child);
      joints.set(name, joint);
      parent.children.push(joint);
    }
    for (const { name } of Object.values(manifest.joints)) {
      assert(joints.has(name) && joints.get(name).type !== "fixed", "Mapping refers to an unknown movable joint");
    }
    const roots = [...links.values()].filter((link) => !childLinks.has(link));
    assert(roots.length === 1, "URDF must have a single root");
    let visited = 0;
    const traverse = (link, transform, positions, show, owner) => {
      visited++;
      for (const visual of link.visuals) show(visual, multiply(transform, visual.transform), owner);
      for (const joint of link.children) {
        const offset = multiply(transform, joint.transform);
        const angle = positions.get(joint.name);
        traverse(
          joint.child,
          angle === undefined ? offset : multiply(offset, rotation(joint.axis, angle)),
          positions,
          show,
          joint.type === "fixed" ? owner : joint.name,
        );
      }
    };
    traverse(roots[0], identity, new Map(), () => {});
    assert(visited === links.size, "Disconnected URDF joint tree");
    return {
      manifest,
      links,
      draw(positions, rootTransform, show) {
        visited = 0;
        traverse(roots[0], rootTransform, positions, show);
      },
    };
  }

  function uploadGeometry(gl, vertices, bounds) {
    const buffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, vertices, gl.STATIC_DRAW);
    assert(gl.getError() === gl.NO_ERROR, "Could not upload model geometry");
    return { buffer, vertices: vertices.length / 6, ...bounds };
  }

  function meshBuffer(gl, data) {
    const view = new DataView(data);
    assert(data.byteLength >= 84, "Truncated binary STL");
    const count = view.getUint32(80, true);
    assert(count && data.byteLength === 84 + 50 * count, "Invalid binary STL triangle count");
    const vertices = new Float32Array(count * 18);
    const min = [Infinity, Infinity, Infinity];
    const max = [-Infinity, -Infinity, -Infinity];
    for (let triangle = 0; triangle < count; triangle++) {
      const start = 84 + triangle * 50;
      for (let vertex = 0; vertex < 3; vertex++) {
        for (let axis = 0; axis < 3; axis++) {
          const position = view.getFloat32(start + 12 + vertex * 12 + axis * 4, true);
          const normal = view.getFloat32(start + axis * 4, true);
          assert(
            Number.isFinite(position) && Number.isFinite(normal),
            "Invalid binary STL vertex",
          );
          const offset = triangle * 18 + vertex * 6 + axis;
          vertices[offset] = position;
          vertices[offset + 3] = normal;
          min[axis] = Math.min(min[axis], position);
          max[axis] = Math.max(max[axis], position);
        }
      }
    }
    return uploadGeometry(gl, vertices, box(min, max));
  }

  function cylinderBuffer(gl) {
    const segments = 32;
    const vertices = [];
    const bottom = -0.5;
    const top = 0.5;
    const down = [0, 0, -1];
    const vertex = ([x, y], z, normal) => vertices.push(x, y, z, ...normal);
    for (let index = 0; index < segments; index++) {
      const angle = (index * 2 * Math.PI) / segments;
      const next = (((index + 1) % segments) * 2 * Math.PI) / segments;
      const a = [Math.cos(angle), Math.sin(angle), 0];
      const b = [Math.cos(next), Math.sin(next), 0];
      vertex(a, bottom, a);
      vertex(b, bottom, b);
      vertex(b, top, b);
      vertex(a, bottom, a);
      vertex(b, top, b);
      vertex(a, top, a);
      vertex(zero, bottom, down);
      vertex(b, bottom, down);
      vertex(a, bottom, down);
      vertex(zero, top, axisZ);
      vertex(a, top, axisZ);
      vertex(b, top, axisZ);
    }
    return uploadGeometry(gl, new Float32Array(vertices), box([-1, -1, bottom], [1, 1, top]));
  }

  const STAGE_BG_RGB = [0.102, 0.098, 0.118];

  function makeProgram(gl) {
    const program = gl.createProgram();
    function add(type, source) {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      assert(gl.getShaderParameter(shader, gl.COMPILE_STATUS), "Could not compile model shader");
      gl.attachShader(program, shader);
      gl.deleteShader(shader);
    }
    add(
      gl.VERTEX_SHADER,
      `#version 300 es
      layout(location = 0) in vec3 position;
      layout(location = 1) in vec3 normal;
      uniform mat4 model;
      uniform mat4 view;
      uniform highp int pass;
      uniform float floorZ;
      out vec3 surface;
      out vec3 lightingNormal;
      void main() {
        surface = (model * vec4(position, 1.0)).xyz;
        if (pass == 2) {
          float lift = max(0.0, surface.z - floorZ);
          surface.xy += lift * vec2(-0.30, 0.36);
          surface.z = floorZ + 0.00015;
        }
        gl_Position = view * vec4(surface, 1.0);
        lightingNormal = transpose(inverse(mat3(model))) * normal;
      }`,
    );
    add(
      gl.FRAGMENT_SHADER,
      `#version 300 es
      precision highp float;
      in vec3 surface;
      in vec3 lightingNormal;
      uniform highp int pass;
      uniform vec3 color;
      uniform vec3 eye;
      uniform bool picking;
      out vec4 pixel;
      void main() {
        if (picking) { pixel = vec4(color, 1.0); return; }
        if (pass == 3) { pixel = vec4(0.98, 0.76, 0.30, 1.0); return; }
        if (pass == 1 || pass == 2) {
          vec2 minorCell = surface.xy / 0.10;
          vec2 minorWidth = max(fwidth(minorCell), vec2(0.0001));
          vec2 minorEdge = abs(fract(minorCell + 0.5) - 0.5) / minorWidth;
          float minorGrid = 1.0 - smoothstep(0.0, 1.15, min(minorEdge.x, minorEdge.y));
          float minorFade = 1.0 - smoothstep(0.10, 0.55, max(minorWidth.x, minorWidth.y));

          vec2 majorCell = surface.xy / 0.50;
          vec2 majorWidth = max(fwidth(majorCell), vec2(0.0001));
          vec2 majorEdge = abs(fract(majorCell + 0.5) - 0.5) / majorWidth;
          float majorGrid = 1.0 - smoothstep(0.0, 1.25, min(majorEdge.x, majorEdge.y));
          float majorFade = 1.0 - smoothstep(0.08, 0.50, max(majorWidth.x, majorWidth.y));

          float checker = mod(floor(minorCell.x) + floor(minorCell.y), 2.0);
          vec3 bg = vec3(${STAGE_BG_RGB.join(", ")});
          vec3 floorColor = vec3(0.133, 0.129, 0.153)
            + vec3(0.010, 0.010, 0.012) * checker * minorFade
            + vec3(0.052, 0.051, 0.060) * minorGrid * minorFade
            + vec3(0.105, 0.102, 0.118) * majorGrid * majorFade;

          vec2 axisWidth = max(fwidth(surface.xy), vec2(0.0001));
          float xAxis = (1.0 - smoothstep(0.0, 1.5, abs(surface.y) / axisWidth.y))
            * step(0.0, surface.x) * (1.0 - smoothstep(0.25, 0.55, surface.x));
          float yAxis = (1.0 - smoothstep(0.0, 1.5, abs(surface.x) / axisWidth.x))
            * step(0.0, surface.y) * (1.0 - smoothstep(0.25, 0.55, surface.y));
          floorColor = mix(floorColor, vec3(0.80, 0.38, 0.42), xAxis * 0.65);
          floorColor = mix(floorColor, vec3(0.32, 0.72, 0.62), yAxis * 0.65);

          if (pass == 2) floorColor *= 0.42;
          float fog = smoothstep(1.4, 7.2, 1.0 / gl_FragCoord.w);
          pixel = vec4(mix(floorColor, bg, fog), 1.0);
          return;
        }
        vec3 n = normalize(lightingNormal);
        vec3 v = normalize(eye - surface);
        vec3 keyDir = normalize(vec3(0.42, -0.52, 0.95));
        vec3 fillDir = normalize(vec3(-0.70, 0.60, 0.35));
        float key = max(dot(n, keyDir), 0.0);
        float fill = max(dot(n, fillDir), 0.0);
        float hemi = 0.5 + 0.5 * n.z;
        vec3 ambient = mix(vec3(0.25, 0.25, 0.27), vec3(0.46, 0.46, 0.48), hemi);
        vec3 halfRaw = keyDir + v;
        float spec = length(halfRaw) > 1e-4
          ? pow(max(dot(n, normalize(halfRaw)), 0.0), 28.0) * 0.14
          : 0.0;
        float fresnel = clamp(1.0 - dot(n, v), 0.0, 1.0);
        float rim = fresnel * fresnel * fresnel * 0.16;
        vec3 lit = color * (ambient + vec3(0.58, 0.57, 0.55) * key + vec3(0.19, 0.20, 0.22) * fill)
          + vec3(0.96, 0.96, 0.98) * (spec + rim);
        pixel = vec4(min(lit, vec3(1.0)), 1.0);
      }`,
    );
    gl.linkProgram(program);
    assert(gl.getProgramParameter(program, gl.LINK_STATUS), "Could not link model shaders");
    gl.useProgram(program);
    return Object.fromEntries(
      ["model", "view", "color", "picking", "pass", "eye", "floorZ"].map((name) => [
        name,
        gl.getUniformLocation(program, name),
      ]),
    );
  }

  async function render() {
    const gl = canvas.getContext("webgl2", { alpha: false, antialias: true });
    assert(gl, "WebGL 2 is unavailable");
    const robot = await loadRobot();
    const sources = new Set(
      [...robot.links.values()].flatMap(({ visuals }) => visuals.map(({ source }) => source)),
    );
    const meshBytes = new Map(
      await Promise.all(
        [...sources]
          .filter((source) => source !== unitCylinder)
          .map(async (source) => [
            source,
            await load(source, (response) => response.arrayBuffer()),
          ]),
      ),
    );
    const worldView = canvas.dataset.pose === "world";
    const floorVertices = new Float32Array(
      [[-1, -1], [1, -1], [1, 1], [-1, -1], [1, 1], [-1, 1]].flatMap(([x, y]) => [
        x, y, 0, 0, 0, 1,
      ]),
    );
    const geometry = new Map();
    let floor;
    let uniforms;
    let maxBufferSize;
    let pickTarget;
    let contextLost = false;
    let savedStatus;

    function setupGlResources() {
      geometry.clear();
      for (const source of sources) {
        const buffer =
          source === unitCylinder
            ? cylinderBuffer(gl)
            : meshBuffer(gl, meshBytes.get(source));
        geometry.set(source, buffer);
      }
      floor = uploadGeometry(gl, floorVertices, box([-1, -1, 0], [1, 1, 0]));
      uniforms = makeProgram(gl);
      gl.enable(gl.DEPTH_TEST);
      gl.enableVertexAttribArray(0);
      gl.enableVertexAttribArray(1);
      gl.disable(gl.DITHER);
      maxBufferSize = Math.min(
        gl.getParameter(gl.MAX_RENDERBUFFER_SIZE),
        gl.getParameter(gl.MAX_TEXTURE_SIZE),
      );
      pickTarget = undefined;
    }

    setupGlResources();

    function measure(positions, rootTransform) {
      const min = [Infinity, Infinity, Infinity];
      const max = [-Infinity, -Infinity, -Infinity];
      robot.draw(positions, rootTransform, ({ source }, model) => {
        const mesh = geometry.get(source);
        point(model, mesh.center).forEach((center, axis) => {
          const half = projectedHalf(model, mesh.half, axis);
          min[axis] = Math.min(min[axis], center - half);
          max[axis] = Math.max(max[axis], center + half);
        });
      });
      return box(min, max);
    }

    let positions = new Map();
    let rootTransform = identity;
    let bounds = measure(positions, rootTransform);
    const modelRadius = Math.hypot(...bounds.half);
    assert(Number.isFinite(modelRadius) && modelRadius > EPSILON, "Model has no visible geometry");

    const map = new Map(Object.entries(robot.manifest.joints));
    const pickNames = [undefined, ...map.keys()];
    const pickIndices = new Map(
      pickNames.slice(1).map((name, index) => [map.get(name).name, index + 1]),
    );
    const jointSelect = element("jog-joint");
    const selectedMotor = () => {
      const jointMode = services.getJointMode();
      return jointMode?.binding === robot.manifest.binding && jointMode.joint_limits?.length
        ? jointSelect?.value
        : undefined;
    };
    let selected = selectedMotor();
    const defaultYaw = -0.60;
    const defaultPitch = -1.24;
    let yaw = defaultYaw;
    let pitch = defaultPitch;
    let zoom = 1;
    let cameraCenter;
    let frameCenter;
    let contacts;
    const follow = element("robot-follow");
    if (follow) follow.hidden = !worldView;

    function ensurePickTarget() {
      const width = gl.drawingBufferWidth;
      const height = gl.drawingBufferHeight;
      if (!width || !height) return null;
      if (pickTarget && pickTarget.width === width && pickTarget.height === height) {
        return pickTarget.fbo;
      }
      if (pickTarget) {
        gl.deleteFramebuffer(pickTarget.fbo);
        gl.deleteTexture(pickTarget.color);
        gl.deleteRenderbuffer(pickTarget.depth);
        pickTarget = undefined;
      }
      const fbo = gl.createFramebuffer();
      const color = gl.createTexture();
      const depth = gl.createRenderbuffer();
      gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
      gl.bindTexture(gl.TEXTURE_2D, color);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, width, height, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
      gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, color, 0);
      gl.bindRenderbuffer(gl.RENDERBUFFER, depth);
      gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT24, width, height);
      gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, depth);
      const ready = gl.checkFramebufferStatus(gl.FRAMEBUFFER) === gl.FRAMEBUFFER_COMPLETE;
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      if (!ready) {
        gl.deleteFramebuffer(fbo);
        gl.deleteTexture(color);
        gl.deleteRenderbuffer(depth);
        return null;
      }
      pickTarget = { fbo, color, depth, width, height };
      return fbo;
    }

    function syncSize(entry) {
      const rect = canvas.getBoundingClientRect();
      if (!rect.width || !rect.height) return false;
      const dpBox = entry?.devicePixelContentBoxSize?.[0];
      const maxScaledW = Math.max(1, Math.round(rect.width * 2));
      const maxScaledH = Math.max(1, Math.round(rect.height * 2));
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const rawWidth = dpBox ? Math.round(dpBox.inlineSize) : Math.round(rect.width * dpr);
      const rawHeight = dpBox ? Math.round(dpBox.blockSize) : Math.round(rect.height * dpr);
      const width = Math.min(maxBufferSize, maxScaledW, Math.max(1, rawWidth));
      const height = Math.min(maxBufferSize, maxScaledH, Math.max(1, rawHeight));
      if (canvas.width === width && canvas.height === height) return false;
      canvas.width = width;
      canvas.height = height;
      return true;
    }

    function draw(picking = false) {
      if (contextLost || gl.isContextLost()) return;
      const width = gl.drawingBufferWidth;
      const height = gl.drawingBufferHeight;
      if (!width || !height) return;
      gl.clearColor(...(picking ? [0, 0, 0, 1] : [...STAGE_BG_RGB, 1]));
      gl.uniform1i(uniforms.picking, picking);
      gl.viewport(0, 0, width, height);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      const radius = worldView ? modelRadius : Math.max(modelRadius, Math.hypot(...bounds.half));
      const center = worldView ? (cameraCenter ?? bounds.center) : bounds.center;
      const aspect = width / height;
      const focal = 1 / Math.tan((35 * Math.PI) / 360);
      const fitFocal = aspect < 1 ? focal / aspect : focal;
      const distance = (radius * (fitFocal + 0.50)) / zoom;
      const near = radius * 0.04;
      const far = Math.max(radius * 80, distance * 8);
      const projection = [
        focal / aspect, 0, 0, 0,
        0, focal, 0, 0,
        0, 0, (far + near) / (near - far), -1,
        0, 0, (2 * far * near) / (near - far), 0,
      ];
      const view = [
        projection,
        translation([0, 0, -distance]),
        rotation(axisX, pitch),
        rotation(axisZ, yaw),
        translation(center.map((value) => -value)),
      ].reduce(multiply);
      const eyeY = distance * Math.sin(pitch);
      gl.uniform3f(
        uniforms.eye,
        center[0] + eyeY * Math.sin(yaw),
        center[1] + eyeY * Math.cos(yaw),
        center[2] + distance * Math.cos(pitch),
      );
      gl.uniformMatrix4fv(uniforms.view, false, view);

      function bindMesh(mesh, model) {
        gl.bindBuffer(gl.ARRAY_BUFFER, mesh.buffer);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
        gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
        gl.uniformMatrix4fv(uniforms.model, false, model);
      }

      const floorZ = worldView ? 0 : bounds.center[2] - bounds.half[2];
      gl.uniform1f(uniforms.floorZ, floorZ);
      if (floor && (!worldView || frameCenter)) {
        gl.uniform1i(uniforms.pass, 1);
        gl.uniform3f(uniforms.color, 0, 0, 0);
        bindMesh(floor, multiply(translation([center[0], center[1], floorZ]), scale([far, far, 1])));
        gl.drawArrays(gl.TRIANGLES, 0, floor.vertices);
        if (!picking) {
          gl.uniform1i(uniforms.pass, 2);
          robot.draw(positions, rootTransform, ({ source }, model) => {
            const mesh = geometry.get(source);
            bindMesh(mesh, model);
            gl.drawArrays(gl.TRIANGLES, 0, mesh.vertices);
          });
        }
      }
      gl.uniform1i(uniforms.pass, 0);
      robot.draw(positions, rootTransform, ({ source, color }, model, owner) => {
        const mesh = geometry.get(source);
        bindMesh(mesh, model);
        const index = pickIndices.get(owner) ?? 0;
        if (picking) {
          gl.uniform3f(
            uniforms.color,
            (index & 255) / 255,
            ((index >> 8) & 255) / 255,
            ((index >> 16) & 255) / 255,
          );
        } else if (selected && pickNames[index] === selected) {
          gl.uniform3f(uniforms.color, 0.28, 0.72, 0.62);
        } else {
          gl.uniform3f(uniforms.color, ...color.slice(0, 3));
        }
        gl.drawArrays(gl.TRIANGLES, 0, mesh.vertices);
      });
      if (!picking && contacts?.length) {
        // Draw measured contacts above the floor shadow, including those under a foot.
        gl.disable(gl.DEPTH_TEST);
        gl.uniform1i(uniforms.pass, 3);
        for (const position of contacts) {
          bindMesh(floor, multiply(translation(position), scale([0.004, 0.004, 1])));
          gl.drawArrays(gl.TRIANGLES, 0, floor.vertices);
        }
        gl.enable(gl.DEPTH_TEST);
      }
    }

    let drawFrame;
    function scheduleDraw() {
      if (drawFrame !== undefined || contextLost) return;
      drawFrame = requestAnimationFrame(() => {
        drawFrame = undefined;
        draw();
      });
    }

    function updateSelection() {
      const next = selectedMotor();
      element("view-help").textContent =
        next && !jointSelect.disabled
          ? "Click a link to select its motor · Drag to orbit"
          : "Drag to orbit · Scroll to zoom";
      if (next === selected) return;
      selected = next;
      scheduleDraw();
    }
    window.addEventListener("onboard-motor-selection", updateSelection);
    updateSelection();

    function selectAt(event) {
      if (contextLost || gl.isContextLost()) return;
      const jointMode = services.getJointMode();
      if (!selectedMotor() || jointSelect.disabled) return;
      const rect = canvas.getBoundingClientRect();
      const width = gl.drawingBufferWidth;
      const height = gl.drawingBufferHeight;
      if (!rect.width || !rect.height || !width || !height) return;
      const x = Math.floor(((event.clientX - rect.left) * width) / rect.width);
      const y = height - 1 - Math.floor(((event.clientY - rect.top) * height) / rect.height);
      if (x < 0 || x >= width || y < 0 || y >= height) return;
      // Only the clicked pixel needs a depth-tested joint ID in a non-MSAA buffer.
      const pixel = new Uint8Array(4);
      const fbo = ensurePickTarget();
      if (fbo) gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
      gl.enable(gl.SCISSOR_TEST);
      gl.scissor(x, y, 1, 1);
      draw(true);
      gl.readPixels(x, y, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixel);
      gl.disable(gl.SCISSOR_TEST);
      if (fbo) {
        gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      } else {
        draw();
      }
      const name = pickNames[pixel[0] | (pixel[1] << 8) | (pixel[2] << 16)];
      if (
        name &&
        name !== selected &&
        jointMode?.joint_limits?.some((limit) => limit.joint === name)
      ) {
        jointSelect.value = name;
        jointSelect.dispatchEvent(new Event("change"));
      }
    }

    function orbit(dx, dy) {
      yaw += dx;
      pitch = Math.max(-Math.PI + 0.04, Math.min(-0.04, pitch + dy));
      scheduleDraw();
    }
    function magnify(factor) {
      zoom = Math.max(0.5, Math.min(3, zoom * factor));
      scheduleDraw();
    }
    function resetView() {
      yaw = defaultYaw;
      pitch = defaultPitch;
      zoom = 1;
      if (frameCenter) cameraCenter = frameCenter.slice();
      scheduleDraw();
    }

    const zoomIn = element("robot-zoom-in");
    const zoomOut = element("robot-zoom-out");
    const fitView = element("robot-fit");
    follow?.addEventListener("click", () => {
      const enabled = follow.getAttribute("aria-pressed") !== "true";
      follow.setAttribute("aria-pressed", String(enabled));
      if (enabled && frameCenter) cameraCenter = frameCenter.slice();
      scheduleDraw();
    });
    turn.addEventListener("click", () => orbit(Math.PI / 4, 0));
    zoomIn.addEventListener("click", () => magnify(1.25));
    zoomOut.addEventListener("click", () => magnify(1 / 1.25));
    fitView.addEventListener("click", resetView);
    canvas.addEventListener("keydown", (event) => {
      if (event.altKey || event.ctrlKey || event.metaKey) return;
      switch (event.key) {
        case "ArrowLeft": orbit(-0.15, 0); break;
        case "ArrowRight": orbit(0.15, 0); break;
        case "ArrowUp": orbit(0, 0.15); break;
        case "ArrowDown": orbit(0, -0.15); break;
        case "=":
        case "+": magnify(1.25); break;
        case "-": magnify(1 / 1.25); break;
        case "Home": resetView(); break;
        default: return;
      }
      event.preventDefault();
    });

    let drag;
    canvas.addEventListener("pointerdown", (event) => {
      if (!event.isPrimary || event.button !== 0 || drag) return;
      drag = { id: event.pointerId, x: event.clientX, y: event.clientY, moved: false };
      canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener("pointermove", (event) => {
      if (event.pointerId !== drag?.id) return;
      const dx = event.clientX - drag.x;
      const dy = event.clientY - drag.y;
      if (!drag.moved && Math.hypot(dx, dy) < 4) return;
      drag.moved = true;
      drag.x = event.clientX;
      drag.y = event.clientY;
      if (canvas.clientWidth > 0 && canvas.clientHeight > 0) {
        orbit((dx * Math.PI) / canvas.clientWidth, (dy * Math.PI) / canvas.clientHeight);
      }
    });
    canvas.addEventListener("pointerup", (event) => {
      if (event.pointerId !== drag?.id) return;
      if (!drag.moved) selectAt(event);
      drag = undefined;
    });
    canvas.addEventListener("lostpointercapture", () => {
      drag = undefined;
    });
    canvas.addEventListener(
      "wheel",
      (event) => {
        if (event.ctrlKey || !event.deltaY) return;
        event.preventDefault();
        magnify(event.deltaY < 0 ? 1.12 : 1 / 1.12);
      },
      { passive: false },
    );
    zoomIn.disabled = zoomOut.disabled = fitView.disabled = false;

    function project(next, name, angle) {
      const joint = map.get(name);
      if (joint && Number.isFinite(angle)) {
        next.set(joint.name, joint.direction * angle + joint.offset_rad);
      }
    }

    function update(value) {
      const paired = value?.started?.binding === robot.manifest.binding;
      const stamp = value?.feedback?.finished_at;
      if (paired && stamp) {
        sampleDetail.textContent = `Last sample · ${stamp.ns} ns · ${stamp.boot}`;
        poseDetails.hidden = false;
      }
      const recent =
        value?.feedback_fresh === true ||
        (value?.feedback_fresh == null && value?.feedback_recently_received);
      const next = new Map();
      if (paired && recent) {
        for (const [, name, reading] of value.feedback?.samples ?? []) {
          project(next, name, reading.Measured?.position_rad);
        }
      }
      const gimbalSource = value?.gimbal_observation ?? value;
      const gimbal =
        gimbalSource?.gimbal_recently_received && !gimbalSource?.gimbal?.fault
          ? gimbalSource.gimbal
          : undefined;
      const projectGimbal = (name, deg) => {
        if (!Number.isFinite(deg)) return;
        const joint = map.get(name);
        if (joint && !next.has(joint.name)) {
          project(next, name, (deg * Math.PI) / 180);
        }
      };
      if (gimbal?.body_joints) {
        // Unified body-relative coordinate frame across all 3 head axes when bound to body.
        const bj = gimbal.body_joints;
        projectGimbal("head_yaw_joint", bj.yaw_deg ?? bj.yaw_target_deg ?? gimbal.estimate?.yaw_deg);
        projectGimbal(
          "head_pitch_joint",
          bj.pitch_deg ?? bj.pitch_target_deg ?? gimbal.estimate?.pitch_deg,
        );
        projectGimbal("head_roll_joint", bj.roll_deg);
      } else if (gimbal?.estimate) {
        projectGimbal("head_yaw_joint", gimbal.estimate.yaw_deg);
        projectGimbal("head_pitch_joint", gimbal.estimate.pitch_deg);
      }
      const q = paired ? value?.body_feedback?.orientation_wxyz : undefined;
      const qNorm =
        Array.isArray(q) && q.length === 4 && q.every(Number.isFinite) ? Math.hypot(...q) : 0;
      const validQuat = qNorm > 0.5;
      const nextRoot = validQuat
        ? worldTransform(zero, q.map((component) => component / qNorm))
        : identity;
      const rootChanged = nextRoot.some((component, index) => component !== rootTransform[index]);
      const changed =
        rootChanged ||
        next.size !== positions.size ||
        [...next].some(([name, angle]) => positions.get(name) !== angle);
      rootTransform = nextRoot;
      positions = next;
      const orientationLabel = validQuat ? "IMU orientation" : "relative to base";
      const label = next.size
        ? `${next.size} ${next.size === 1 ? "joint" : "joints"} · ${orientationLabel}${value.feedback_fresh ? "" : " · age unknown"}`
        : value?.connected && !paired
          ? "Reference pose · source mismatch"
          : value?.connected
            ? "Reference pose · waiting for feedback"
            : "Reference pose · disconnected";
      viewStatus(next.size ? "available" : "stale", label);
      if (changed) {
        bounds = measure(positions, rootTransform);
        scheduleDraw();
      }
    }

    if (canvas.dataset.pose === "world") {
      let lastSample;
      const motionStatus = element("body-motion-status");
      const motionSource = element("body-motion-source");
      const fields = {
        root_position_m: element("body-motion-position"),
        root_orientation_wxyz: element("body-motion-orientation"),
        angular_velocity_rad_s: element("body-motion-angular-velocity"),
        projected_gravity: element("body-motion-gravity"),
      };
      function setMotionStatus(state, label) {
        motionStatus.dataset.state = state;
        if (motionStatus.textContent !== label) motionStatus.textContent = label;
      }
      function showMotionSample(frame, sample) {
        services.voiceBody = {
          observedAt: performance.now(),
          value: {
            position_m: frame.root_position_m,
            orientation_wxyz: frame.root_orientation_wxyz,
            projected_gravity: frame.projected_gravity,
          },
        };
        for (const [key, fieldNode] of Object.entries(fields)) {
          fieldNode.textContent =
            frame[key]?.map((value) => formatMeasurement(value)).join(", ") ??
            "Unavailable in frame";
        }
        motionSource.textContent = `Robot pose feed · ${frame.binding} · sample ${sample} ns`;
        setMotionStatus("available", "Live");
      }
      function clearMotionSample(state, label) {
        services.voiceBody = undefined;
        for (const fieldNode of Object.values(fields)) fieldNode.textContent = "—";
        motionSource.textContent = "Robot pose feed";
        setMotionStatus(state, label);
      }
      function updateWorldPose(frame) {
        if (!frame) {
          services.showMotorMeasurements();
          clearMotionSample("unavailable", "Pose source unavailable");
          viewStatus(
            "unavailable",
            lastSample === undefined
              ? "Reference pose · source unavailable"
              : "Last world pose · source unavailable",
          );
          return;
        }
        try {
          const sample = BigInt(frame.sampled_at_ns);
          if (lastSample !== undefined && sample < lastSample) {
            throw new Error("World pose out of order");
          }
          if (sample !== lastSample) {
            const next = new Map();
            for (const [name, angle] of Object.entries(frame.joint_positions_rad)) {
              project(next, name, angle);
            }
            contacts = frame.ground_contacts_m;
            const contactLabel = element("robot-contacts");
            contactLabel.hidden = !Array.isArray(contacts);
            if (!contactLabel.hidden) {
              contactLabel.textContent = `Ground contacts · ${contacts.length}`;
            }
            rootTransform = worldTransform(frame.root_position_m, frame.root_orientation_wxyz);
            positions = next;
            bounds = measure(positions, rootTransform);
            // Fixed height and scale keep falls and forward motion visible in world coordinates.
            frameCenter = [
              frame.root_position_m[0],
              frame.root_position_m[1],
              modelRadius * 0.62,
            ];
            if (!cameraCenter || follow?.getAttribute("aria-pressed") === "true") {
              cameraCenter = frameCenter.slice();
            }
            const height = element("robot-height");
            if (height) {
              height.textContent = `Base height · ${formatMeasurement(frame.root_position_m[2], " m")}`;
            }
            lastSample = sample;
            scheduleDraw();
            const base = element("robot-base");
            base.textContent = `Last base XYZ (m) · ${frame.root_position_m.map((value) => formatMeasurement(value)).join(", ")}`;
            base.hidden = false;
            sampleDetail.textContent = `Last sample · ${sample} ns · ${frame.binding}`;
            poseDetails.hidden = false;
            services.showMotorMeasurements(frame.binding, (name) => frame.joint_positions_rad[name]);
            showMotionSample(frame, sample);
            viewStatus("available", `World pose · ${next.size} joints`);
          } else {
            services.showMotorMeasurements();
            clearMotionSample("stale", "Awaiting next sample");
            viewStatus("stale", "Last world pose · waiting for update");
          }
        } catch {
          services.showMotorMeasurements();
          clearMotionSample("unavailable", "Pose source unavailable");
          viewStatus(
            "unavailable",
            lastSample === undefined
              ? "Reference pose · source unavailable"
              : "Last world pose · source unavailable",
          );
        }
      }
      status.textContent = "Reference pose · awaiting world pose";
      window.addEventListener("onboard-observations", (event) => {
        updateWorldPose(event.detail?.world_pose ?? null);
      });
    } else {
      window.addEventListener("onboard-observations", (event) => update(event.detail));
      update();
    }
    canvas.addEventListener("webglcontextlost", (event) => {
      event.preventDefault();
      if (!contextLost) {
        savedStatus = { state: status.dataset.state ?? "", text: status.textContent };
      }
      contextLost = true;
      if (drawFrame !== undefined) {
        cancelAnimationFrame(drawFrame);
        drawFrame = undefined;
      }
      pickTarget = undefined;
      turn.disabled = zoomIn.disabled = zoomOut.disabled = fitView.disabled = true;
      status.dataset.state = "unavailable";
      status.textContent = "3D view context lost";
    });
    canvas.addEventListener("webglcontextrestored", () => {
      try {
        setupGlResources();
        contextLost = false;
        turn.disabled = zoomIn.disabled = zoomOut.disabled = fitView.disabled = false;
        if (savedStatus) {
          if (savedStatus.state) status.dataset.state = savedStatus.state;
          else delete status.dataset.state;
          status.textContent = savedStatus.text;
          savedStatus = undefined;
        }
        syncSize();
        draw();
      } catch (error) {
        status.dataset.state = "unavailable";
        status.textContent = error.message || "3D view recovery failed.";
      }
    });
    canvas.hidden = false;
    syncSize();
    draw();
    let observeDevicePixels = false;
    if (typeof ResizeObserver === "function") {
      const observer = new ResizeObserver((entries) => {
        if (syncSize(entries[0])) draw();
      });
      try {
        observer.observe(canvas, { box: "device-pixel-content-box" });
        observeDevicePixels = true;
      } catch {
        observer.observe(canvas);
      }
    }
    if (!observeDevicePixels && typeof window.matchMedia === "function") {
      const watchDpr = () => {
        const dpr = window.devicePixelRatio || 1;
        const media = window.matchMedia(`(resolution: ${dpr}dppx)`);
        const onChange = () => {
          if (syncSize()) draw();
          watchDpr();
        };
        if (typeof media.addEventListener === "function") {
          media.addEventListener("change", onChange, { once: true });
        }
      };
      watchDpr();
    }
    turn.disabled = false;
  }

  render().catch((error) => {
    status.dataset.state = "unavailable";
    status.textContent = error.message || "Robot preview is unavailable.";
  });
}
