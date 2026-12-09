# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Render the selected camera from read-only simulation poses."""

from contextlib import ExitStack, contextmanager
import ctypes
from html.parser import HTMLParser
import json
from pathlib import Path
from time import monotonic_ns
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener

import mujoco
import numpy as np

from simulation.mujoco.scene_assets import read_scene


POSE_BYTES = 64 * 1024
PAGE_BYTES = 256 * 1024


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class MediaOrigin(HTMLParser):
    def __init__(self):
        super().__init__()
        self.values = {}

    def handle_starttag(self, tag, attributes):
        fields = dict(attributes)
        if tag == "meta" and fields.get("name") in {"media-origin", "console-instance"}:
            name = fields["name"]
            if name in self.values:
                raise ValueError("Console repeated its media identity")
            self.values[name] = fields["content"]


def origin(value, path):
    parsed = urlsplit(value)
    if (parsed.scheme != "http" or parsed.hostname != "127.0.0.1"
            or parsed.port is None or parsed.netloc != f"127.0.0.1:{parsed.port}"
            or parsed.path != path or parsed.query or parsed.fragment):
        raise ValueError("Expected the current loopback Console origin")
    return f"http://{parsed.netloc}"


@contextmanager
def offscreen_context(width, height):
    egl = ctypes.CDLL("libEGL.so.1")
    handle, integer = ctypes.c_void_p, ctypes.c_int
    int_pointer = ctypes.POINTER(integer)
    handle_pointer = ctypes.POINTER(handle)

    def call(name, result, arguments, *values):
        function = getattr(egl, name)
        function.restype = result
        function.argtypes = arguments
        value = function(*values)
        if not value:
            raise RuntimeError(f"{name} failed with EGL error 0x{egl.eglGetError():04x}")
        return value

    def attributes(*values):
        return (integer * (len(values) + 1))(*values, 0x3038)  # EGL_NONE

    with ExitStack() as resources:
        egl.eglGetPlatformDisplay.restype = handle
        egl.eglGetPlatformDisplay.argtypes = (ctypes.c_uint, handle, handle)
        display = egl.eglGetPlatformDisplay(0x31DD, None, None)  # EGL_PLATFORM_SURFACELESS_MESA
        if not display:
            raise RuntimeError("The EGL driver did not provide a surfaceless display")
        major, minor, count = integer(), integer(), integer()
        call("eglInitialize", integer, (handle, int_pointer, int_pointer),
             display, ctypes.byref(major), ctypes.byref(minor))
        resources.callback(call, "eglTerminate", integer, (handle,), display)
        call("eglBindAPI", integer, (integer,), 0x30A2)  # EGL_OPENGL_API
        configuration = handle()
        choose = attributes(0x3033, 1, 0x3040, 8)  # EGL_PBUFFER_BIT, EGL_OPENGL_BIT
        call("eglChooseConfig", integer, (handle, int_pointer, handle_pointer, integer, int_pointer),
             display, choose, ctypes.byref(configuration), 1, ctypes.byref(count))
        if count.value != 1:
            raise RuntimeError("The EGL driver has no offscreen OpenGL configuration")
        surface = call("eglCreatePbufferSurface", handle, (handle, handle, int_pointer),
                       display, configuration, attributes(0x3057, width, 0x3056, height))
        resources.callback(call, "eglDestroySurface", integer, (handle, handle), display, surface)
        context = call("eglCreateContext", handle, (handle, handle, handle, int_pointer),
                       display, configuration, None, attributes())
        resources.callback(call, "eglDestroyContext", integer, (handle, handle), display, context)
        call("eglMakeCurrent", integer, (handle, handle, handle, handle), display, surface, surface, context)
        resources.callback(call, "eglMakeCurrent", integer, (handle, handle, handle, handle),
                           display, None, None, None)
        yield


def nv12(rgb, stride):
    red, green, blue = rgb.astype(float).transpose(2, 0, 1)
    height, width = red.shape
    output = np.empty((height + height // 2, stride), dtype=np.uint8)
    output[:height, :width] = np.rint(
        16 + (65.738 * red + 129.057 * green + 25.064 * blue) / 256
    ).clip(16, 235)
    output[:height, width:] = 16
    output[height:, width:] = 128
    cb = 128 + (-37.945 * red - 74.203 * green + 112.0 * blue) / 256
    cr = 128 + (112.0 * red - 93.786 * green - 18.214 * blue) / 256
    for index, plane in enumerate((cb, cr)):
        output[height:, index:width:2] = np.rint(
            plane.reshape(height // 2, 2, width // 2, 2).mean(axis=(1, 3))
        ).clip(16, 240)
    return output.tobytes()


class Renderer:
    def __init__(self, runtime, camera):
        runtime = json.loads(runtime)
        camera = json.loads(camera)
        scene = runtime["scene"]
        sealed = read_scene(Path(scene["path"]), scene["sha256"])
        spec = sealed.spec(enable_gimbal=runtime["head_axes_enabled"])
        parent = spec.worldbody if camera["parent_body"] == "world" else spec.body(camera["parent_body"])
        if parent is None:
            raise ValueError("The configured simulation camera body is absent")
        parent.add_camera(name="onboard-main-camera", pos=camera["position_m"],
                          xyaxes=camera["xyaxes"], fovy=camera["vertical_fov_deg"])
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.joints = tuple(sealed.joint_order)
        if runtime["head_axes_enabled"]:
            self.joints += tuple(sealed.simulation["gimbal_joints"])
        self.joint_addresses = [self.model.joint(name).qposadr[0] for name in self.joints]
        [self.root_address] = [
            self.model.jnt_qposadr[index] for index in range(self.model.njnt)
            if self.model.jnt_type[index] == mujoco.mjtJoint.mjJNT_FREE
        ]
        self.view = mujoco.MjvCamera()
        self.view.type = mujoco.mjtCamera.mjCAMERA_FIXED
        self.view.fixedcamid = self.model.camera("onboard-main-camera").id
        self.draw_scene = mujoco.MjvScene(self.model, maxgeom=self.model.ngeom + 1)
        self.options = mujoco.MjvOption()
        self.width, self.height = camera["width_px"], camera["height_px"]
        self.stride = camera["stride_bytes"]
        self.model.vis.global_.offwidth = self.width
        self.model.vis.global_.offheight = self.height
        self.viewport = mujoco.MjrRect(0, 0, self.width, self.height)
        self.pixels = np.empty((self.height, self.width, 3), dtype=np.uint8)
        self.console = origin(runtime["console_origin"], "/")
        self.world_binding = runtime["world_binding"]
        self.client = build_opener(ProxyHandler({}), NoRedirect())
        self.timeout = runtime["io_timeout_ms"]
        self.pose_request = None
        self.last_sample = 0
        self.resources = ExitStack()

    def open(self):
        with ExitStack() as resources:
            resources.enter_context(offscreen_context(self.width, self.height))
            self.context = mujoco.MjrContext(self.model, mujoco.mjtFontScale.mjFONTSCALE_150)
            resources.callback(self.context.free)
            mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN, self.context)
            if self.context.currentBuffer != mujoco.mjtFramebuffer.mjFB_OFFSCREEN:
                raise RuntimeError("The simulation camera requires an offscreen framebuffer")
            self.resources = resources.pop_all()

    def close(self):
        self.resources.close()

    def read(self, request, maximum):
        with self.client.open(request, timeout=self.timeout / 1000) as response:
            body = response.read(maximum + 1)
        if len(body) > maximum:
            raise ValueError("Console media response is too large")
        return body

    def connect(self):
        page = MediaOrigin()
        page.feed(self.read(self.console + "/", PAGE_BYTES).decode())
        media = origin(page.values["media-origin"], "")
        instance = page.values["console-instance"]
        if not instance or any(character in instance for character in "\r\n"):
            raise ValueError("The Console media instance is invalid")
        self.pose_request = Request(
            media + "/api/media/robot/pose",
            headers={"Origin": self.console, "X-Console-Instance": instance},
        )

    def frame(self):
        try:
            if self.pose_request is None:
                self.connect()
            pose = json.loads(self.read(self.pose_request, POSE_BYTES))
        except HTTPError as error:
            if error.code != 503:
                raise
            error.close()
            return None
        except TimeoutError:
            return None
        except URLError as error:
            if not isinstance(error.reason, TimeoutError):
                raise
            return None
        timestamp = pose["sampled_at_ns"]
        if (pose["binding"] != self.world_binding or type(timestamp) is not int
                or not 0 < timestamp <= monotonic_ns() or timestamp < self.last_sample
                or set(pose["joint_positions_rad"]) != set(self.joints)):
            raise ValueError("The simulation camera received an invalid pose")
        if monotonic_ns() - timestamp > self.timeout * 1_000_000:
            return None
        position = np.asarray(pose["root_position_m"], dtype=float)
        orientation = np.asarray(pose["root_orientation_wxyz"], dtype=float)
        joints = np.asarray([pose["joint_positions_rad"][name] for name in self.joints], dtype=float)
        if (position.shape != (3,) or orientation.shape != (4,) or not np.isfinite(position).all()
                or not np.isfinite(joints).all() or not np.isclose(np.linalg.norm(orientation), 1.0)):
            raise ValueError("The simulation camera received invalid pose coordinates")
        root = self.root_address
        self.data.qpos[root:root + 3] = position
        self.data.qpos[root + 3:root + 7] = orientation
        self.data.qpos[self.joint_addresses] = joints
        self.last_sample = timestamp
        mujoco.mj_forward(self.model, self.data)
        mujoco.mjv_updateScene(self.model, self.data, self.options, None, self.view,
                              mujoco.mjtCatBit.mjCAT_ALL, self.draw_scene)
        mujoco.mjr_render(self.viewport, self.draw_scene, self.context)
        mujoco.mjr_readPixels(self.pixels, None, self.viewport, self.context)
        return timestamp, nv12(self.pixels[::-1], self.stride)
