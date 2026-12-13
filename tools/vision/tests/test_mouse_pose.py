"""The training and inference checks run only in the optional CNN environment."""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    import torch
except ImportError:
    torch = None


@unittest.skipIf(torch is None, "needs requirements-mouse.txt")
class TestMousePose(unittest.TestCase):
    def test_heatmap_coordinates(self):
        import mouse_pose

        heat = np.zeros((1, 2, 16, 16))
        heat[0, 0, 0, 0] = 0.8
        heat[0, 1, 5, 8:10] = [0.75, 0.25]
        # An unrelated distant peak must not bias the local centroid.
        heat[0, 1, 14, 12] = 0.7
        points, scores = mouse_pose.peaks(heat)
        np.testing.assert_allclose(points, [[[0, 0], [16.5, 10]]])
        np.testing.assert_allclose(scores, [[0.8, 0.75]])

    def test_augmented_labels_follow_input(self):
        import mouse_pose

        torch.manual_seed(123)
        images = torch.zeros((2, 3, 96, 96))
        images[0, :, 45:52, 45:52] = 1
        points = torch.tensor([[[48.0, 48.0], [60.0, 48.0]]])
        inputs, target = mouse_pose.batch(images, points, 1, 32)
        self.assertEqual(target.shape, mouse_pose.network()(inputs).shape)
        positive = target[:, 0].amax((1, 2)) > 0.5
        self.assertTrue(positive.any() and (~positive).any())
        p, _ = mouse_pose.peaks(target[positive].numpy())
        for img, xy in zip(inputs[positive], p):
            x, y = np.rint(xy[0]).astype(int)
            self.assertGreater(float(img[:, y, x].mean()), 0.35)
            self.assertAlmostEqual(np.linalg.norm(xy[1] - xy[0]), 12, delta=1)
