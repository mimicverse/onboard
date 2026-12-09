# SPDX-FileCopyrightText: 2026 mimicverse.ai
# SPDX-License-Identifier: GPL-3.0-only

"""Camera transport regressions using the installed simulation dependencies."""

import json
from types import SimpleNamespace
import unittest
from unittest.mock import DEFAULT, patch
from urllib.error import HTTPError, URLError
from urllib.request import Request

from simulation.camera import render


class CameraPoseReadTests(unittest.TestCase):
    def setUp(self):
        self.camera = render.Renderer.__new__(render.Renderer)
        self.camera.pose_request = Request(
            "http://127.0.0.1:8124/api/media/robot/pose",
            headers={"X-Console-Instance": "console-instance"},
        )
        self.camera.world_binding = "world-binding"
        self.camera.joints = ("joint",)
        self.camera.last_sample = 0
        self.camera.timeout = 75

    def test_pose_read_timeouts_leave_the_original_request_ready_for_a_new_frame(self):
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


if __name__ == "__main__":
    unittest.main()
