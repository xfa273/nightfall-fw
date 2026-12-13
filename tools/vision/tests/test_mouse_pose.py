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

    def test_pts_reordering_and_fallback(self):
        from unittest.mock import patch

        import track_mouse

        decoded = np.array([0.0, 0.004, 0.009])
        with (
            patch("track_mouse.subprocess.run") as probe,
            patch("track_mouse.video_timestamps") as fallback,
        ):
            probe.return_value.stdout = "0.000000\n0.009000\n0.004000\n"
            np.testing.assert_allclose(
                track_mouse.presentation_times("clip", decoded), decoded
            )
            fallback.assert_not_called()
            probe.return_value.stdout = "0.000000\n0.004000\n0.004000\n"
            fallback.return_value = decoded, "frame"
            np.testing.assert_allclose(
                track_mouse.presentation_times("clip", decoded), decoded
            )
            fallback.assert_called_once_with("clip", 3)

    def test_export_does_not_fill_long_gaps_or_overwrite(self):
        import csv
        import tempfile

        import track_mouse

        t = np.arange(720) / 240
        points = np.zeros((len(t), 2, 2))
        points[:, 1, 0] = 24
        points[:, :, 0] += np.clip(t - 0.5, 0, 1)[:, None] * 300
        scores = np.ones((len(t), 2))
        scores[190] = 0
        scores[590:600] = 0
        result = track_mouse.track(t, points, scores)
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp) / "result"
            runs = track_mouse.export(dest, t, points, scores, result)
            self.assertEqual(len(runs), 1)
            with (dest / "tracks.csv").open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(rows[190]["pose_valid"], "0")
            self.assertEqual(rows[190]["interpolated"], "1")
            self.assertEqual(rows[592]["x_mm"], "")
            self.assertEqual(rows[592]["segment"], "0")
            with (dest / "run001" / "trajectory.csv").open() as stream:
                first = next(csv.DictReader(stream))
            self.assertEqual(int(first["frame"]), result.runs[0].first)
            self.assertAlmostEqual(
                float(first["video_pts_s"]), t[result.runs[0].first], places=5
            )
            with self.assertRaises(FileExistsError):
                track_mouse.export(dest, t, points, scores, result)

    def test_watcher_ignores_archive_and_incomplete_transfers(self):
        import tempfile
        from unittest.mock import patch

        import track_mouse

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for name in ("existing", ".new.partial"):
                d = folder / name
                d.mkdir()
                (d / "hfr_capture.mp4").touch()
                (d / "hfr_report.json").touch()
            events = track_mouse.watch_transfers(folder)
            calls = 0

            def publish(_):
                nonlocal calls
                calls += 1
                if calls == 2:
                    (folder / ".new.partial").rename(folder / "new")
                if calls == 3:
                    raise KeyboardInterrupt

            with patch("track_mouse.time.sleep", side_effect=publish):
                self.assertEqual(next(events), folder / "new/hfr_capture.mp4")
                self.assertEqual(calls, 2)
                with self.assertRaises(KeyboardInterrupt):
                    next(events)

    def test_low_color_mix(self):
        import mouse_pose

        torch.manual_seed(5)
        images = torch.rand(2, 3, 96, 96)
        points = torch.tensor([[[48.0, 48.0], [60.0, 48.0]]])
        crops, _ = mouse_pose.batch(images, points, 1, 64, low_color=True)
        mono = (crops[:, 0] == crops[:, 2]).all((1, 2))
        self.assertTrue(mono.any() and (~mono).any())

    def test_rotated_view_needs_agreement_on_both_labels(self):
        from unittest.mock import patch

        import mouse_pose

        frames = [np.zeros((90, 100, 3), np.uint8) for _ in range(5)]
        points = np.tile(np.array([[[10.0, 20.0], [22.0, 20.0]]]), (5, 1, 1))
        scores = np.array([[0.8, 0.2], [0.8, 0.2], [0.8, 0.2], [0.3, 0.2], [0.9, 0.9]])
        other = points[:3].copy() + 0.5
        other[1, 1] += 8
        other[2, 0] += 8
        with patch.object(
            mouse_pose,
            "predict_view",
            side_effect=[(points, scores), ([99, 89] - other, np.full((3, 2), 0.75))],
        ) as predict:
            actual, strength = mouse_pose.predict(None, frames)
        self.assertEqual(len(predict.call_args.args[1]), 3)
        np.testing.assert_allclose(actual[:, 0], np.tile([10, 20], (5, 1)))
        np.testing.assert_allclose(actual[0, 1], [22.5, 20.5])
        np.testing.assert_allclose(strength[:, 1], [0.75, 0.2, 0.2, 0.2, 0.9])
