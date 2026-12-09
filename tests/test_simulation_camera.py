# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Camera pose-read transport tests (scoped stubs) and real NumPy/MuJoCo conversion tests."""

import importlib
import importlib.util
import json
import math
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import DEFAULT, patch
from urllib.error import HTTPError, URLError
from urllib.request import Request

def _has_module(name: str) -> bool:
    try:
        return importlib.util.find_spec(name) is not None
    except ModuleNotFoundError:
        return False


_HAS_REAL_SIM_DEPS = (
    _has_module("numpy")
    and _has_module("mujoco")
    and _has_module("simulation.mujoco.scene_assets")
)


def _build_transport_stubs() -> dict[str, ModuleType]:
    class _StubArray:
        def __init__(self, data, shape):
            self._data = data
            self.shape = shape

        def __getitem__(self, key):
            return self._data[key] if isinstance(key, int) else self

        def __setitem__(self, key, value):
            vals = list(value._data if isinstance(value, _StubArray) else value)
            if isinstance(key, slice):
                start, stop, step = key.indices(len(self._data))
                for idx, item in zip(range(start, stop, step), vals, strict=True):
                    self._data[idx] = item
            elif isinstance(key, list):
                for idx, item in zip(key, vals, strict=True):
                    self._data[idx] = item
            else:
                self._data[key] = vals[0]

        def all(self) -> bool:
            return all(self._data)

    stub_np = ModuleType("numpy")
    stub_np.uint8 = int
    stub_np.zeros = lambda shape, dtype=None: (
        _StubArray([0.0] * shape, (shape,))
        if isinstance(shape, int)
        else _StubArray(bytearray(math.prod(shape)), tuple(shape))
    )
    stub_np.asarray = lambda values, dtype=None: _StubArray([float(v) for v in values], (len(values),))
    stub_np.isfinite = lambda arr: _StubArray([math.isfinite(x) for x in arr._data], arr.shape)
    stub_np.isclose = lambda a, b: math.isclose(a, b, rel_tol=1e-5, abs_tol=1e-8)
    stub_np.linalg = SimpleNamespace(norm=lambda arr: math.sqrt(sum(x * x for x in arr._data)))

    stub_mj = ModuleType("mujoco")
    stub_mj.mjtCatBit = SimpleNamespace(mjCAT_ALL=0)
    for attr in ("mj_forward", "mjv_updateScene", "mjr_render", "mjr_readPixels"):
        setattr(stub_mj, attr, lambda *args, **kwargs: None)

    stub_pkg = ModuleType("simulation.mujoco")
    stub_assets = ModuleType("simulation.mujoco.scene_assets")
    stub_assets.read_scene = lambda *_args, **_kwargs: None
    return {
        "numpy": stub_np,
        "mujoco": stub_mj,
        "simulation.mujoco": stub_pkg,
        "simulation.mujoco.scene_assets": stub_assets,
    }


def _import_render_with_scoped_stubs(test_case: unittest.TestCase):
    saved = {
        name: sys.modules.get(name)
        for name in ("numpy", "mujoco", "simulation.mujoco", "simulation.mujoco.scene_assets", "simulation.camera.render")
    }

    def restore():
        for name, mod in saved.items():
            if mod is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = mod

    test_case.addCleanup(restore)
    sys.modules.pop("simulation.camera.render", None)
    sys.modules.update(_build_transport_stubs())
    return importlib.import_module("simulation.camera.render")


class CameraTransportStubTests(unittest.TestCase):
    """Transport, timeout, and rejection tests with scoped renderer stubs (no global sys.modules leak)."""

    def setUp(self):
        self.render = _import_render_with_scoped_stubs(self)
        self.camera = self.render.Renderer.__new__(self.render.Renderer)
        self.camera.pose_request = Request(
            "http://127.0.0.1:8124/api/media/robot/pose",
            headers={"X-Console-Instance": "console-instance"},
        )
        self.camera.world_binding = "world-binding"
        self.camera.joints = ("joint",)
        self.camera.last_sample = 0
        self.camera.timeout = 75

    def test_pose_read_timeouts_leave_the_original_request_ready_for_a_new_frame(self):
        render = self.render
        camera = self.camera
        request = camera.pose_request
        pose = {
            "binding": camera.world_binding,
            "sampled_at_ns": 1,
            "joint_positions_rad": {"joint": 0.25},
            "root_position_m": [0.0, 0.0, 0.4],
            "root_orientation_wxyz": [1.0, 0.0, 0.0, 0.0],
        }
        camera.model = camera.options = camera.view = camera.draw_scene = camera.viewport = camera.context = None
        camera.root_address = 0
        camera.joint_addresses = [7]
        camera.data = SimpleNamespace(qpos=render.np.zeros(8))
        camera.pixels = render.np.zeros((2, 2, 3), dtype=render.np.uint8)
        camera.stride = 2
        with (
            patch.object(camera, "read", side_effect=[
                TimeoutError(), URLError(TimeoutError()), json.dumps(pose).encode(),
            ]) as read,
            patch.object(render, "monotonic_ns", return_value=2),
            patch.multiple(render.mujoco, mj_forward=DEFAULT, mjv_updateScene=DEFAULT,
                           mjr_render=DEFAULT, mjr_readPixels=DEFAULT),
            patch.object(render, "nv12", side_effect=lambda pixels, stride: bytes(stride * pixels.shape[0] * 3 // 2)),
        ):
            for _ in range(2):
                self.assertIsNone(camera.frame())
                self.assertIs(camera.pose_request, request)
                self.assertEqual(camera.last_sample, 0)
            timestamp, pixels = camera.frame()
        self.assertEqual(timestamp, 1)
        self.assertEqual(len(pixels), 6)
        self.assertEqual(camera.data.qpos[7], 0.25)
        self.assertTrue(all(call.args[0] is request for call in read.call_args_list))

    def test_startup_timeout_allows_rediscovery(self):
        camera = self.camera
        camera.pose_request = None
        with patch.object(camera, "connect", side_effect=URLError(TimeoutError())):
            self.assertIsNone(camera.frame())
        self.assertIsNone(camera.pose_request)

    def test_console_identity_rejection_propagates(self):
        camera = self.camera
        rejection = HTTPError(camera.pose_request.full_url, 403, "Console identity rejected", None, None)
        with patch.object(camera, "read", side_effect=rejection):
            with self.assertRaises(HTTPError) as error:
                camera.frame()
        self.assertIs(error.exception, rejection)


@unittest.skipUnless(_HAS_REAL_SIM_DEPS, "Requires installed numpy, mujoco, and simulation.mujoco")
class CameraRealDependencyTests(unittest.TestCase):
    """Real NumPy + MuJoCo NV12 and pose-update verification with zero stubs."""

    def test_real_nv12_conversion_and_pose_read(self):
        render = importlib.import_module("simulation.camera.render")
        camera = render.Renderer.__new__(render.Renderer)
        camera.pose_request = Request(
            "http://127.0.0.1:8124/api/media/robot/pose",
            headers={"X-Console-Instance": "console-instance"},
        )
        camera.world_binding = "world-binding"
        camera.joints = ("joint",)
        camera.last_sample = 0
        camera.timeout = 75
        camera.model = camera.options = camera.view = camera.draw_scene = camera.viewport = camera.context = None
        camera.root_address = 0
        camera.joint_addresses = [7]
        camera.data = SimpleNamespace(qpos=render.np.zeros(8))
        camera.pixels = render.np.zeros((2, 2, 3), dtype=render.np.uint8)
        camera.stride = 2
        pose = {
            "binding": camera.world_binding,
            "sampled_at_ns": 7,
            "joint_positions_rad": {"joint": 0.25},
            "root_position_m": [0.0, 0.0, 0.4],
            "root_orientation_wxyz": [1.0, 0.0, 0.0, 0.0],
        }
        with (
            patch.object(camera, "read", return_value=json.dumps(pose).encode()),
            patch.object(render, "monotonic_ns", return_value=10),
            patch.multiple(render.mujoco, mj_forward=DEFAULT, mjv_updateScene=DEFAULT,
                           mjr_render=DEFAULT, mjr_readPixels=DEFAULT),
        ):
            timestamp, pixels = camera.frame()
        self.assertEqual(timestamp, 7)
        self.assertEqual(len(pixels), 6)
        self.assertAlmostEqual(float(camera.data.qpos[7]), 0.25)


if __name__ == "__main__":
    unittest.main()
