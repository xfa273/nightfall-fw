"""Red LED constellation and temporal strobe detection, independent of motion."""
from __future__ import annotations

import json
import math
from collections import deque
from pathlib import Path

import cv2
import numpy as np


class Triangle:
    """Fit one front LED and a rear pair in the native 4:2:0 chroma grid."""

    def __init__(self, machine="mini_r2_1", px_mm=1.09):
        if not math.isfinite(px_mm) or px_mm <= 0:
            raise ValueError("px/mm must be positive")
        layouts = json.loads(Path(__file__).with_name("strobe_leds.json").read_text())
        front, left, right = np.array(layouts[machine]) * px_mm / 2
        self.width = np.linalg.norm(left - right)
        self.side = (np.linalg.norm(front - left) + np.linalg.norm(front - right)) / 2
        self.block = np.ones((2, 2), np.uint8)
        self.local = np.ones((7, 7), np.uint8)

    def measure(self, frame):
        if frame.format.name not in ("yuvj420p", "yuv420p"):
            raise ValueError("Expected planar YUV420")
        y, cr = (np.frombuffer(p, np.uint8).reshape(p.height, p.line_size)[:, :p.width]
                 for p in (frame.planes[0], frame.planes[2]))
        # No blue-channel input or initial position. Bound work even under glare.
        bright = cv2.dilate(y, self.block, anchor=(0, 0))[::2, ::2]
        red = cv2.addWeighted(bright, 1, cr, 1.4, -128 * 1.4, dtype=cv2.CV_16S)
        mask = cv2.bitwise_and(cv2.inRange(cr, 138, 255), cv2.inRange(bright, 84, 255))
        red[mask == 0] = 0
        peaks = cv2.bitwise_and(cv2.inRange(red, 140, 512),
                                cv2.compare(red, cv2.dilate(red, self.local), cv2.CMP_EQ))
        pts = cv2.findNonZero(peaks)
        if pts is None or len(pts) < 3:
            return 0., ()
        xy = pts[:, 0]
        values = red[xy[:, 1], xy[:, 0]]
        if len(xy) > 72:
            keep = np.argpartition(values, -72)[-72:]
            xy, values = xy[keep], values[keep]
        dx = xy[:, 0, None] - xy[:, 0]
        dy = xy[:, 1, None] - xy[:, 1]
        dist = np.sqrt(dx * dx + dy * dy)
        w = (dist / self.width - 1) * (15.5 / 1.45)
        l = (dist / self.side - 1) * (36.5 / 2)
        a, b = np.nonzero(np.triu(np.abs(w) < 2.5, 1))
        pair, c = np.nonzero((np.abs(l[a]) < 2.75) & (np.abs(l[b]) < 2.75))
        if not len(c):
            return 0., ()
        a, b = a[pair], b[pair]
        err = w[a, b]**2 + l[a, c]**2 + l[b, c]**2 + ((l[a, c] - l[b, c]) / .8)**2
        leds = values[[a, b, c]]
        scores = leds.min(0) + .16 * np.minimum(leds, 230).sum(0) - 6 * err
        scores[err > 15] = 0
        i = scores.argmax()
        return float(scores[i]), tuple((xy[[c[i], a[i], b[i]]] * 2 + .5).ravel())


class StrobeGate:
    """Confirm modulated light, keep recording while pulses remain visible."""

    def __init__(self):
        self.window = deque()
        self.last_flash = self.start = self.candidate = None
        self.last_modulation = None

    def update(self, t, score):
        self.window.append((t, score))
        while self.window[0][0] < t - .50:
            self.window.popleft()
        if len(self.window) < 16:
            return None
        ts, signal = np.array(self.window).T
        hits = signal >= 250
        # Require several bright observations. A weak, briefly red background
        # can match the CAD distances while the operator retrieves the robot.
        strong = (signal >= 265).sum() >= 4
        if hits.sum() >= 7 and strong:
            if self.candidate is None:
                self.candidate = ts[hits][0]
            # Match the actual TIM5 period using sensor timestamps, not USB
            # arrival times. At 60 fps the train aliases to about 20 Hz.
            signal = signal.clip(220, 310)
            wave = np.exp((2j * math.pi / .005005) * (ts - ts[0]))
            power = abs((signal - signal.mean()) @ wave) / len(signal)
            rises = np.count_nonzero(hits[1:] & ~hits[:-1])
            if hits.mean() > .28 and rises >= 2 and power > 4:
                self.last_modulation = t
                if self.start is None:
                    self.start = max(t - 2., self.candidate)
                    self.last_flash = ts[hits][-1]
                    return "start"
        else:
            self.candidate = None
        if self.start is not None:
            # A near 3:1 alias can briefly hide dark frames while stopped.
            # Bridge it, but don't let steady UI LEDs hold a run forever.
            if strong and hits.sum() >= 5:
                self.last_flash = ts[hits][-1]
            if t - self.last_flash >= .8 or t - self.last_modulation >= 2.5:
                self.window.clear()
                self.candidate = self.start = None
                return "end"
        return None
