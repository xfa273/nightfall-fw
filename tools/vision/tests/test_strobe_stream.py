"""No device needed. Exercise the Pixel packet reader, LED gate and MP4 mux."""
from __future__ import annotations

import csv
import io
import json
import sys
import tempfile
import threading
import unittest
from fractions import Fraction
from pathlib import Path

import av
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "android_camera_probe"))
from strobe_detector import StrobeGate
from strobe_stream import HEADER, Recorder, samples


def synthetic_usb():
    """Red triangles on a gray field. Travel, stop, return, then a second run."""
    enc = av.CodecContext.create("libx264", "w")
    enc.width, enc.height, enc.pix_fmt = 320, 180, "yuv420p"
    enc.time_base = Fraction(1, 60)
    enc.framerate = 60
    enc.options = {"preset": "ultrafast", "tune": "zerolatency", "g": "60",
                   "bf": "0", "sc_threshold": "0", "crf": "12"}
    output = io.BytesIO(b"NFS1")
    output.seek(4)
    for i in range(900):
        ns = 481_760_000_000_000 + round(i * 16_664_062.5)
        t = i / 60
        active = 1 <= t < 9 or 11 <= t < 13
        yuv = np.full((270, 320), 128, np.uint8)
        yuv[:180] = 45
        if active and (ns % 5_005_000) < 4_100_000 and not 6 <= t < 6.33:
            x = int(100 + 60 * min(1, t - 1, 9 - t)) if t < 9 else 230
            for px, py in ((x, 52), (x - 16, 124), (x + 16, 124)):
                yuv[py - 3:py + 3, px - 3:px + 3] = 165
                yuv[225:].reshape(90, 160)[py//2 - 2:py//2 + 2, px//2 - 2:px//2 + 2] = 212
        frame = av.VideoFrame.from_ndarray(yuv, format="yuv420p")
        frame.pts = i
        packet, = enc.encode(frame)
        data = bytes(packet)
        if packet.is_keyframe:
            # Keep SPS and PPS in a separate MediaCodec configuration buffer.
            pps = data.index(b"\0\0\1\x68")
            split = data.index(b"\0\0\1", pps + 4)
            if data[split - 1] == 0:
                split -= 1
            output.write(HEADER.pack(split, 2, 0, 0, 0, 0) + data[:split])
            data = data[split:]
        output.write(HEADER.pack(len(data), int(packet.is_keyframe), ns, 4_100_000, 200, 1.03))
        output.write(data)
    return output.getvalue()


class StreamTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.video = synthetic_usb()

    def test_pause_and_rearm(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = Recorder(tmp)
            with self.assertRaises(EOFError):
                r.receive(io.BytesIO(self.video), threading.Event())
            self.assertEqual(r.count, 2)
            for index, (begin, end) in enumerate(((1, 9), (11, 13)), 1):
                path = r.root / f"run-{index:04d}"
                meta = json.loads((path / "stream.json").read_text())
                self.assertTrue(meta["complete"])
                offset = (meta["first_sensor_ns"] - 481_760_000_000_000) / 1e9
                self.assertLessEqual(offset, begin - .45)
                self.assertAlmostEqual(offset + meta["strobe_start_s"], begin, delta=.15)
                self.assertAlmostEqual(offset + meta["strobe_end_s"], end, delta=.15)
                with av.open(str(path / "hfr_capture.mp4")) as movie:
                    times = [frame.time for frame in movie.decode(video=0)]
                with (path / "frames.csv").open() as f:
                    rows = list(csv.DictReader(f))
                self.assertEqual(len(times), meta["frames"])
                self.assertGreater(times[-1] + offset, end + .6)
                np.testing.assert_allclose(times, [float(x["video_pts_s"]) for x in rows], atol=1e-6)

    def test_cut_cable(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = Recorder(tmp)
            with self.assertRaises(EOFError):
                r.receive(io.BytesIO(self.video[:len(self.video)//3]), threading.Event())
            self.assertEqual(r.count, 0)
            path = r.root / "run-0001"
            self.assertFalse(json.loads((path / "stream.json").read_text())["complete"])
            self.assertFalse((path / "hfr_capture.mp4").exists())
            with av.open(str(path / "partial.mp4")) as movie:
                self.assertGreater(len(list(movie.decode(video=0))), 60)

    def test_reject_invalid_input(self):
        with self.assertRaises(ValueError):
            next(samples(io.BytesIO(b"NFS1" + HEADER.pack(0xffffffff, 2, 0, 0, 0, 0))))

    def test_steady_light(self):
        gate = StrobeGate()
        for i in range(900):
            self.assertIsNone(gate.update(i / 60, 320 if 120 <= i < 600 else 0))

    def test_long_stationary_pulses(self):
        for fps in (60.009375, 60, 48):
            gate = StrobeGate()
            events = []
            for i in range(4800):
                t = i / fps
                event = gate.update(t, 300 if t % .005005 < .0041 else 180)
                if event:
                    events.append(event)
            self.assertEqual(events, ["start"])


if __name__ == "__main__":
    unittest.main()
