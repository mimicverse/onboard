# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Fixed-base MuJoCo contact task. Distances are in metres, steps are 1 ms."""

import os
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

HALF = np.array([0.028, 0.032, 0.043])
TABLE = -0.110
X = 0.125
Z = TABLE + HALF[2]
ZONE = np.array([0.049, 0.048])
TIP = 0.03038  # Control point along the wrist roll axis.
STEP = 0.015
START = 0.045
GRIP = 0.042
OPEN = 0.098


def vec(values):
    return " ".join(map(str, values))


def solve(m, side, goal, seed=None):
    d = mj.MjData(m)
    s = 1 if side == "right" else -1
    sl = slice(0, 6) if s > 0 else slice(6, 12)
    # Damped least squares aligns the wrist tip and its long axis with the grasp.
    start = np.array([-0.26, -0.08, -1.57, 1.65, 0.0, 0.36]) * s
    q = seed.copy() if seed is not None else start.copy()
    jid = m.geom(side + "_wrist_roll_link_col").id
    j1, j2 = np.empty((3, m.nv)), np.empty((3, m.nv))
    lo, hi = m.jnt_range[sl].T
    lower = np.where(hi > lo, lo + 0.03, -3.12)
    upper = np.where(hi > lo, hi - 0.03, 3.12)
    for _ in range(90):
        d.qpos[sl] = q
        mj.mj_forward(m, d)
        axis = -s * d.geom_xmat[jid].reshape(3, 3)[:, 1]
        tip = d.geom_xpos[jid] + axis * TIP
        mj.mj_jac(m, d, j1, j2, tip, m.geom_bodyid[jid])
        delta = np.r_[np.array(goal) - tip, 0.034 * (np.array([1, 0, 0]) - axis)]
        J = np.vstack([j1[:, sl], 0.034 * np.cross(j2[:, sl].T, axis).T])
        # Use the redundant degree of freedom to leave shoulder clearance.
        if -s * q[1] > 0.48:
            J = np.vstack([J, np.eye(6)[1] * 0.04])
            delta = np.r_[delta, 0.04 * (-s * 0.48 - q[1])]
        step = np.linalg.solve(
            J.T @ J + 3e-6 * np.eye(6), J.T @ delta + 3e-7 * (start - q)
        )
        if np.linalg.norm(step) < 1e-6:
            break
        q += np.clip(step, -0.2, 0.2)
        q = np.clip(q, lower, upper)
    # Validate the returned pose, including the last clamped update.
    d.qpos[sl] = q
    mj.mj_forward(m, d)
    axis = -s * d.geom_xmat[jid].reshape(3, 3)[:, 1]
    return q, d.geom_xpos[jid] + axis * TIP, axis


def scene(side, friction=1.0):
    if side not in (-1, 1):
        raise ValueError("Expected a target side of -1 or 1")
    model_dir = Path(os.environ["ONBOARD_RUNTIME"]) / "payload/scene/mjcf"
    tree = ET.parse(model_dir / "robot.xml")
    top = tree.getroot()
    tree.find("option").attrib.update(timestep=".001", cone="elliptic", impratio="120")
    world = tree.find("worldbody")
    for mesh in tree.iter("mesh"):
        mesh.set("file", str((model_dir / mesh.get("file")).resolve()))
    root = world.find("body")
    root.remove(root.find("freejoint"))
    for j in root.iter("joint"):
        j.attrib.update(armature=".002", damping=".42")
    for s in tree.iter("site"):
        s.set("rgba", "0 0 0 0")
    for g in root.iter("geom"):
        if g.get("group") == "3":
            g.set("rgba", "0 0 0 0")
    contact = ET.SubElement(top, "contact")
    ET.SubElement(contact, "exclude", body1="base_link", body2="head_pitch_link")
    for prefix in ("left", "right"):
        ET.SubElement(
            contact, "exclude", body1="base_link", body2=prefix + "_shoulder_pitch_link"
        )
        for axis in ("yaw", "roll"):
            g = root.find(f".//geom[@name='{prefix}_wrist_{axis}_link_col']")
            g.set("friction", vec([friction, 0.002, 0.0001]))
            if axis == "roll":
                g.set("solref", ".004 1")
    # Decorative geometry is non-colliding. The free parcel has explicit box inertia.
    top.append(
        ET.fromstring("""
        <visual>
          <global offwidth="1024" offheight="576"/>
          <quality shadowsize="2048" offsamples="4"/>
          <headlight ambient=".4 .4 .45" diffuse=".46 .46 .5" specular=".08 .08 .08"/>
          <map znear=".005" zfar="20" shadowscale="1"/>
        </visual>""")
    )
    world.extend(
        ET.fromstring(f"""
        <worldbody>
          <light pos=".17 -.32 .8" dir="0 .36 -1" diffuse=".74 .69 .6" cutoff="42"/>
          <light pos="-.45 .34 .6" dir=".5 -.6 -1" diffuse=".35 .38 .48" castshadow="false"/>
          <geom type="plane" pos="0 0 -.33" size="0 0 .1" rgba=".12 .18 .26 1"/>
          <geom name="desk" type="box" pos="{X} 0 {TABLE - 0.008}" size=".073 .205 .008"
                rgba=".76 .58 .40 1" solref=".004 1"/>
          <geom type="box" pos="{X} {side * START} {TABLE + 0.00006}" size="{vec(ZONE)} .00005"
                rgba=".06 .75 .32 1" contype="0" conaffinity="0"/>
          <body name="parcel" pos="{X} {-side * START} {Z + 0.0001}">
            <freejoint/>
            <inertial pos="0 0 0" mass=".065" diaginertia="{vec(0.065 / 3 * (sum(HALF**2) - HALF**2))}"/>
            <geom name="red" type="box" size="{vec(HALF)}" rgba=".92 .048 .06 1"
                  friction="{min(0.55, friction)} .001 .0001" condim="4" solref=".004 1"/>
            <geom type="box" pos="0 0 .025" size=".02825 .03225 .002"
                  rgba=".99 .82 .64 1" contype="0" conaffinity="0"/>
          </body>
          <camera name="wide" pos=".55 -.33 .178" xyaxes=".33 .487 0  -.115419 .07821 .346069" fovy="39"/>
          <camera name="plan" pos=".125 0 .54" fovy="23"/>
        </worldbody>""")
    )
    for x in (X - 0.06, X + 0.06):
        for y in (-0.189, 0.189):
            ET.SubElement(
                world,
                "geom",
                type="box",
                pos=vec([x, y, -0.227]),
                size=".007 .007 .101",
                rgba=".12 .19 .26 1",
                contype="0",
                conaffinity="0",
            )
    head = root.find(".//body[@name='head_roll_link']")
    ET.SubElement(
        head,
        "camera",
        name="eyes",
        pos="0 .023 .025",
        xyaxes="-1 0 0  0 .921061 .389418",
        fovy="75",
    )
    return mj.MjModel.from_xml_string(ET.tostring(top, encoding="unicode"))


class Transfer:
    def __init__(self, side=1, friction=1.0):
        self.m = scene(side, friction)
        # The arm slices and head pitch below refer to the v0.5.0 joint layout.
        expected = [
            f"{arm}_{joint}_joint"
            for arm in ("right", "left")
            for joint in (
                "shoulder_pitch",
                "shoulder_roll",
                "shoulder_yaw",
                "elbow_pitch",
                "wrist_yaw",
                "wrist_roll",
            )
        ]
        if (
            self.m.nq != 33
            or self.m.nv != 32
            or self.m.joint(23).name != "head_pitch_joint"
            or [self.m.joint(i).name for i in range(12)] != expected
        ):
            raise ValueError("Unsupported arm or head layout")
        self.d = mj.MjData(self.m)
        self.side = side
        self.steps = np.array([-4, 0, 0])
        self.closed = False
        self.goal = np.zeros(26)
        self.goal[23] = 0.39
        self.goal[:12] = self.ik(self.steps, closed=False, seed=False)
        self.d.qpos[:26] = self.goal
        self.peak = 0
        self.lifting = False
        self.bilateral_ms = 0
        self.carry = 0.0
        self.lift_start = 0.0
        self.rest = 0
        self.completed_carry = False
        self.landed = False
        self.set_down = False
        self.advance(350)

    def ik(self, steps, closed, seed=True):
        x, y, z = steps * STEP + [X, 0, Z]
        result = []
        for side, sgn, i in [("right", -1, 0), ("left", 1, 6)]:
            pos = np.array([x + TIP, y + sgn * (GRIP if closed else OPEN), z])
            q, tip, axis = solve(
                self.m, side, pos, self.goal[i : i + 6] if seed else None
            )
            if np.linalg.norm(tip - pos) > 0.002 or axis[0] < 0.985:
                raise ValueError("Outside arm workspace")
            result.extend(q)
        return np.array(result)

    def target(self, key):
        steps = self.steps.copy()
        closed = self.closed
        if len(key) == 1 and key in "wsadeq":
            steps["wsadeq".index(key) // 2] += 1 if key in "wae" else -1
        elif key in ("f", "r"):
            closed = key == "f"
        else:
            raise ValueError("Unknown input")
        if np.any(steps < [-4, -4, 0]) or np.any(steps > [1, 4, 5]):
            raise ValueError("Travel limit")
        goal = self.ik(steps, closed)
        if key == "r" and self.closed:
            self.set_down = self.landed and self.inside and self.on_table
            self.rest = 0
            if not self.set_down:
                self.completed_carry = False
        elif key == "f":
            self.set_down = False
        self.steps = steps
        self.closed = closed
        return goal

    def move(self, key, draw=None):
        """Apply a single tap. If supplied, draw() runs every 50 simulated ms."""
        start = self.goal[:12].copy()
        end = self.target(key)
        duration = 400 if key in "fr" else 250
        for k in range(10, duration + 1, 10):
            u = k / duration
            self.goal[:12] = start + (end - start) * u * u * (3 - 2 * u)
            self.advance(10)
            if draw and k % 50 == 0:
                draw()

    def advance(self, n):
        d = self.d
        for _ in range(n):
            d.qfrc_applied[:26] = np.clip(
                d.qfrc_bias[:26] + 45 * (self.goal - d.qpos[:26]), -2.0, 2.0
            )
            mj.mj_step(self.m, d)
            self.measure()

    def measure(self):
        """Score a single uninterrupted lift, controlled landing and release."""
        d = self.d
        obj = d.geom("red")
        span = np.abs(obj.xmat.reshape(3, 3)) @ HALF
        clearance = float(obj.xpos[2] - span[2] - TABLE)
        touched = set()
        for c in d.contact:
            if c.efc_address < 0:
                continue
            a, b = self.m.geom(c.geom1).name, self.m.geom(c.geom2).name
            if b == "red":
                a, b = b, a
            if a == "red":
                touched.add(b)
        left, right = [
            any(name.startswith(p + "_wrist_") for name in touched)
            for p in ("left", "right")
        ]
        deck = "desk" in touched
        self.on_table = deck
        secure = left and right and self.closed and not deck and clearance > 0.010
        if secure:
            if not self.lifting:
                self.bilateral_ms = 0
                self.lift_start = float(obj.xpos[1])
                self.carry = 0.0
                self.peak = 0.0
                self.completed_carry = False
            self.carry = max(
                self.carry, float(self.side * (obj.xpos[1] - self.lift_start))
            )
            self.bilateral_ms += 1
            self.peak = max(self.peak, clearance)
            if self.bilateral_ms >= 300 and self.peak > 0.025 and self.carry >= 0.060:
                self.completed_carry = True
        self.lifting = secure
        self.inside = bool(
            np.all(np.abs(obj.xpos[:2] - [X, self.side * START]) + span[:2] <= ZONE)
        )
        stable = (
            deck
            and touched == {"desk"}
            and self.inside
            and obj.xmat[8] > 0.995
            and np.linalg.norm(d.qvel[-6:-3]) < 0.005
            and np.linalg.norm(d.qvel[-3:]) < 0.05
        )
        self.rest = self.rest + 1 if self.set_down and stable else 0
        # A controlled landing needs both wrists on the first table contact.
        # Once the table takes the load, wrist contacts can alternate.
        if self.completed_carry and deck and self.inside and left and right:
            self.landed = True
        if (
            (deck and not self.inside)
            or (not self.landed and not (left and right))
            or (self.landed and clearance > 0.001)
        ):
            self.completed_carry = False
            self.set_down = False
            self.landed = False
        self.delivered = self.set_down and self.rest >= 500
