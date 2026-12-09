/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

import {
  BROWSER_READ_TIMEOUT_MS,
  FEEDBACK_REFRESH_MS,
  STARTUP_READ_RETRY_MS,
  call,
  consoleFetch,
  element,
  formatMeasurement,
  isConsoleChanged,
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
      out vec3 surface;
      out vec3 lightingNormal;
      void main() {
        surface = (model * vec4(position, 1.0)).xyz;
        if (pass == 2) {
          surface.xy += surface.z * vec2(-0.30, 0.36);
          surface.z = 0.00015;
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
      uniform bool picking;
      out vec4 pixel;
      void main() {
        if (picking) { pixel = vec4(color, 1.0); return; }
        if (pass == 3) { pixel = vec4(1.0, 0.66, 0.16, 1.0); return; }
        if (pass == 1 || pass == 2) {
          vec2 cell = surface.xy / 0.10;
          vec2 width = max(fwidth(cell), vec2(0.0001));
          vec2 edge = abs(fract(cell + 0.5) - 0.5) / width;
          float grid = 1.0 - smoothstep(0.0, 1.0, min(edge.x, edge.y));
          float fade = 1.0 - smoothstep(0.12, 0.65, max(width.x, width.y));
          float checker = mod(floor(cell.x) + floor(cell.y), 2.0);
          vec3 floorColor = vec3(0.29, 0.33, 0.36) + (checker * 0.047 + grid * 0.042) * fade;
          if (pass == 2) floorColor *= 0.70;
          pixel = vec4(mix(floorColor, vec3(0.19, 0.22, 0.25),
                           smoothstep(1.4, 7.0, 1.0 / gl_FragCoord.w)), 1.0);
          return;
        }
        vec3 n = normalize(lightingNormal);
        float key = max(dot(n, normalize(vec3(0.30, -0.36, 1.0))), 0.0);
        float fill = max(dot(n, normalize(vec3(-0.65, 0.72, 0.2))), 0.0);
        vec3 lit = color * (0.43 + 0.53 * key + 0.18 * fill);
        pixel = vec4(lit, 1.0);
      }`,
    );
    gl.linkProgram(program);
    assert(gl.getProgramParameter(program, gl.LINK_STATUS), "Could not link model shaders");
    gl.useProgram(program);
    return Object.fromEntries(
      ["model", "view", "color", "picking", "pass"].map((name) => [
        name,
        gl.getUniformLocation(program, name),
      ]),
    );
  }

  async function render() {
    const gl = canvas.getContext("webgl2", { alpha: false, antialias: false });
    assert(gl, "WebGL 2 is unavailable");
    const robot = await loadRobot();
    const sources = new Set(
      [...robot.links.values()].flatMap(({ visuals }) => visuals.map(({ source }) => source)),
    );
    const geometry = new Map();
    for (const source of sources) {
      const buffer =
        source === unitCylinder
          ? cylinderBuffer(gl)
          : meshBuffer(gl, await load(source, (response) => response.arrayBuffer()));
      geometry.set(source, buffer);
    }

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
    const worldView = canvas.dataset.pose === "world";
    const floor = worldView
      ? uploadGeometry(
          gl,
          new Float32Array(
            [[-1, -1], [1, -1], [1, 1], [-1, -1], [1, 1], [-1, 1]].flatMap(([x, y]) => [
              x, y, 0, 0, 0, 1,
            ]),
          ),
          box([-1, -1, 0], [1, 1, 0]),
        )
      : undefined;
    const uniforms = makeProgram(gl);
    gl.enable(gl.DEPTH_TEST);
    gl.enableVertexAttribArray(0);
    gl.enableVertexAttribArray(1);
    gl.disable(gl.DITHER);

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
    const defaultYaw = -0.55;
    const defaultPitch = -1.2;
    let yaw = defaultYaw;
    let pitch = defaultPitch;
    let zoom = 1;
    let cameraCenter;
    let frameCenter;
    let contacts;
    const follow = element("robot-follow");
    if (follow) follow.hidden = !worldView;

    function draw(picking = false) {
      gl.clearColor(...(picking ? [0, 0, 0, 1] : [0.19, 0.22, 0.25, 1]));
      gl.uniform1i(uniforms.picking, picking);
      gl.viewport(0, 0, canvas.width, canvas.height);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      const radius = worldView ? modelRadius : Math.max(modelRadius, Math.hypot(...bounds.half));
      const center = worldView ? (cameraCenter ?? bounds.center) : bounds.center;
      const aspect = canvas.width / canvas.height;
      const focal = 1 / Math.tan((35 * Math.PI) / 360);
      const distance = (radius * (focal + 0.65)) / zoom;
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
      gl.uniformMatrix4fv(uniforms.view, false, view);

      function bindMesh(mesh, model) {
        gl.bindBuffer(gl.ARRAY_BUFFER, mesh.buffer);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, 24, 0);
        gl.vertexAttribPointer(1, 3, gl.FLOAT, false, 24, 12);
        gl.uniformMatrix4fv(uniforms.model, false, model);
      }

      if (floor && frameCenter) {
        gl.uniform1i(uniforms.pass, 1);
        gl.uniform3f(uniforms.color, 0, 0, 0);
        bindMesh(floor, multiply(translation([center[0], center[1], 0]), scale([far, far, 1])));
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
          gl.uniform3f(uniforms.color, 0.22, 0.82, 0.99);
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

    function updateSelection() {
      const next = selectedMotor();
      element("view-help").textContent =
        next && !jointSelect.disabled
          ? "Click a link to select its motor · Drag to orbit"
          : "Drag to orbit · Scroll to zoom";
      if (next === selected) return;
      selected = next;
      draw();
    }
    window.addEventListener("onboard-motor-selection", updateSelection);
    updateSelection();

    function selectAt(event) {
      const jointMode = services.getJointMode();
      if (!selectedMotor() || jointSelect.disabled) return;
      const rect = canvas.getBoundingClientRect();
      const x = Math.floor(((event.clientX - rect.left) * canvas.width) / rect.width);
      const y =
        canvas.height - 1 - Math.floor(((event.clientY - rect.top) * canvas.height) / rect.height);
      if (x < 0 || x >= canvas.width || y < 0 || y >= canvas.height) return;
      // Only the clicked pixel needs a depth-tested joint ID.
      const pixel = new Uint8Array(4);
      gl.enable(gl.SCISSOR_TEST);
      gl.scissor(x, y, 1, 1);
      draw(true);
      gl.readPixels(x, y, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixel);
      gl.disable(gl.SCISSOR_TEST);
      draw();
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
      draw();
    }
    function magnify(factor) {
      zoom = Math.max(0.5, Math.min(3, zoom * factor));
      draw();
    }
    function resetView() {
      yaw = defaultYaw;
      pitch = defaultPitch;
      zoom = 1;
      if (frameCenter) cameraCenter = frameCenter.slice();
      draw();
    }

    const zoomIn = element("robot-zoom-in");
    const zoomOut = element("robot-zoom-out");
    const fitView = element("robot-fit");
    follow?.addEventListener("click", () => {
      const enabled = follow.getAttribute("aria-pressed") !== "true";
      follow.setAttribute("aria-pressed", String(enabled));
      if (enabled && frameCenter) cameraCenter = frameCenter.slice();
      draw();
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
      orbit((dx * Math.PI) / canvas.clientWidth, (dy * Math.PI) / canvas.clientHeight);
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
      const changed =
        next.size !== positions.size ||
        [...next].some(([name, angle]) => positions.get(name) !== angle);
      positions = next;
      const label = next.size
        ? `${next.size} ${next.size === 1 ? "joint" : "joints"} · relative to base${value.feedback_fresh ? "" : " · age unknown"}`
        : value?.connected && !paired
          ? "Reference pose · source mismatch"
          : value?.connected
            ? "Reference pose · waiting for feedback"
            : "Reference pose · disconnected";
      viewStatus(next.size ? "available" : "stale", label);
      if (changed) {
        bounds = measure(positions, rootTransform);
        draw();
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
      let refreshTimer;
      let refreshInFlight = false;
      async function refresh() {
        if (refreshInFlight || document.hidden || isConsoleChanged()) return;
        refreshTimer = undefined;
        refreshInFlight = true;
        try {
          const result = await call(root + "pose", {
            signal: AbortSignal.timeout(BROWSER_READ_TIMEOUT_MS),
          });
          if (result.status !== 200) throw new Error("World pose unavailable");
          const frame = result.value;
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
            draw();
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
        } finally {
          refreshInFlight = false;
          if (!isConsoleChanged() && !document.hidden) {
            refreshTimer = setTimeout(refresh, FEEDBACK_REFRESH_MS);
          } else {
            refreshTimer = undefined;
          }
        }
      }
      document.addEventListener("visibilitychange", () => {
        if (document.hidden) {
          if (refreshTimer !== undefined) {
            clearTimeout(refreshTimer);
            refreshTimer = undefined;
          }
        } else if (!isConsoleChanged() && !refreshInFlight && refreshTimer === undefined) {
          void refresh();
        }
      });
      status.textContent = "Reference pose · awaiting world pose";
      void refresh();
    } else {
      window.addEventListener("onboard-observations", (event) => update(event.detail));
      update();
    }
    draw();
    canvas.hidden = false;
    turn.disabled = false;
  }

  render().catch((error) => {
    status.dataset.state = "unavailable";
    status.textContent = error.message || "Robot preview is unavailable.";
  });
}
