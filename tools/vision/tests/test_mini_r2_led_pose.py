import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

VISION = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION))
import mini_r2_led_pose as pose  # noqa: E402


class MiniR2PoseTest(unittest.TestCase):
    def test_board_datum_and_placements(self):
        path = VISION.parents[1] / "hardware/mini_r2_0/cad/HM_Nightfall-mini-2e_v1.brd"
        root = ET.parse(path)
        for name in ("U4", "LED1", "LED2", "LED3"):
            element = root.find(f".//elements/element[@name='{name}']")
            xy = float(element.get("x")), float(element.get("y"))
            self.assertEqual(xy, (0, 0) if name == "U4" else getattr(pose, name))
        self.assertAlmostEqual(pose.MIDPOINT_FORWARD_MM, 1.17475)

    def test_turns_and_either_missing_rear_marker(self):
        yaw = np.deg2rad([-180, -90, -27, 0, 90, 143, 360])
        forward = np.column_stack((np.cos(yaw), np.sin(yaw)))
        right = np.column_stack((np.sin(yaw), -np.cos(yaw)))
        origin = np.arange(14).reshape(-1, 2) * 23.0
        front, rear_r, rear_l = (
            origin + x * right + y * forward
            for x, y in (pose.LED1, pose.LED2, pose.LED3)
        )
        mid = (front + (rear_l + rear_r) / 2) / 2
        np.testing.assert_allclose(pose.axle_from_midpoint(mid, yaw), origin, atol=1e-10)
        for led, point in ((2, rear_r), (3, rear_l)):
            axle, angle = pose.axle_from_pair(front, point, rear_led=led)
            np.testing.assert_allclose(axle, origin, atol=1e-10)
            np.testing.assert_allclose(np.exp(1j * angle), np.exp(1j * yaw))

    def test_degenerate_pair(self):
        with self.assertRaises(ValueError):
            pose.axle_from_pair([1, 1], [1, 1], rear_led=2)
        with self.assertRaises(ValueError):
            pose.axle_from_pair([1, 1], [2, 2], rear_led=1)
