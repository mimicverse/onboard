/*
SPDX-FileCopyrightText: 2026 mimicverse.ai
SPDX-License-Identifier: GPL-3.0-only
*/

/**
 * Native MuJoCo contact point overlay (Layer 3 simulation-only).
 *
 * Renders each active MuJoCo contact as a crisp, unlit contact-plane diamond
 * drawn above the floor shadow and foot soles (`depthTest: false`),
 * with 100% zero-hardcode sizing and color derived strictly from `MjModel` (`visual.stat.meansize`,
 * `visual.scale.contactheight`, and `visual.rgba.contactpoint`) and dynamic instance capacity.
 */

export function extractContactVisualParams(visual) {
  const meansize = visual?.stat?.meansize;
  const contactHeight = visual?.scale?.contactheight;
  const rgba = visual?.rgba?.contactpoint;
  if (
    !Number.isFinite(meansize) ||
    meansize <= 0 ||
    !Number.isFinite(contactHeight) ||
    contactHeight <= 0 ||
    !Array.isArray(rgba) ||
    rgba.length !== 4 ||
    !rgba.every(Number.isFinite)
  ) {
    return null;
  }
  return {
    size: contactHeight * meansize,
    rgba: rgba.slice(),
  };
}

export function createContactOverlay(THREE, parent, visual) {
  const params = extractContactVisualParams(visual);
  const group = new THREE.Group();
  group.name = "mujoco_contacts";
  group.visible = false;
  parent.add(group);

  let visible = true;
  let latestContacts = [];

  if (!params) {
    return {
      update(contacts) {
        latestContacts = Array.isArray(contacts) ? contacts : [];
      },
      setVisible(next) {
        visible = Boolean(next);
      },
      isVisible() {
        return visible;
      },
      hasVisualParams() {
        return false;
      },
    };
  }

  // Flat unit quad in local XY (+Z normal) aligned to each MuJoCo contact normal.
  // Drawn unlit with depthTest=false so contacts under feet glow cleanly as crisp diamonds.
  const quadGeo = new THREE.PlaneGeometry(1, 1);
  const [r, g, b, a] = params.rgba;
  const quadMat = new THREE.MeshBasicMaterial({
    color: new THREE.Color(r, g, b),
    opacity: a,
    transparent: a < 1,
    side: THREE.DoubleSide,
    depthTest: false,
    depthWrite: false,
  });

  let mesh = null;
  let capacity = 0;

  const zAxis = new THREE.Vector3(0, 0, 1);
  const normalVec = new THREE.Vector3();
  const posVec = new THREE.Vector3();
  const quat = new THREE.Quaternion();
  const scaleVec = new THREE.Vector3(params.size, params.size, 1);
  const mat = new THREE.Matrix4();

  function ensureCapacity(needed) {
    if (mesh && needed <= capacity) return;
    if (mesh) {
      group.remove(mesh);
      mesh.dispose?.();
    }
    capacity = Math.max(needed, capacity * 2);
    mesh = new THREE.InstancedMesh(quadGeo, quadMat, capacity);
    mesh.count = 0;
    mesh.frustumCulled = false;
    mesh.renderOrder = 1;
    group.add(mesh);
  }

  function redraw() {
    if (!visible || latestContacts.length === 0) {
      if (mesh) mesh.count = 0;
      group.visible = false;
      return;
    }

    const valid = [];
    for (const c of latestContacts) {
      if (!Array.isArray(c) || c.length < 6) continue;
      const [px, py, pz, nx, ny, nz] = c;
      if (!Number.isFinite(px) || !Number.isFinite(py) || !Number.isFinite(pz)) continue;
      if (!Number.isFinite(nx) || !Number.isFinite(ny) || !Number.isFinite(nz)) continue;
      const nLen = Math.hypot(nx, ny, nz);
      if (nLen <= 0) continue;
      valid.push([px, py, pz, nx / nLen, ny / nLen, nz / nLen]);
    }

    if (valid.length === 0) {
      if (mesh) mesh.count = 0;
      group.visible = false;
      return;
    }

    ensureCapacity(valid.length);
    for (let i = 0; i < valid.length; i++) {
      const [px, py, pz, nx, ny, nz] = valid[i];
      normalVec.set(nx, ny, nz);
      quat.setFromUnitVectors(zAxis, normalVec);
      posVec.set(px, py, pz);
      mat.compose(posVec, quat, scaleVec);
      mesh.setMatrixAt(i, mat);
    }
    mesh.count = valid.length;
    mesh.instanceMatrix.needsUpdate = true;
    group.visible = true;
  }

  return {
    update(contacts) {
      latestContacts = Array.isArray(contacts) ? contacts : [];
      redraw();
    },
    setVisible(next) {
      visible = Boolean(next);
      redraw();
    },
    isVisible() {
      return visible;
    },
    hasVisualParams() {
      return true;
    },
    getCapacity() {
      return capacity;
    },
  };
}
