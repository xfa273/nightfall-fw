"""Pixel USB H.264 stream -> bounded pre-roll and one lossless remux per run."""
from __future__ import annotations

import argparse
import csv
import io
import json
import socket
import struct
import subprocess
import threading
import time
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
from fractions import Fraction
from pathlib import Path

import av

from strobe_detector import StrobeGate, Triangle

HEADER = struct.Struct(">IIqIIf")
TIME_BASE = Fraction(1, 1_000_000)


@dataclass
class Sample:
    ns: int
    exposure_ns: int
    iso: int
    focus: float
    key: bool
    data: bytes
    score: float = 0.
    points: tuple = ()

    @property
    def t(self):
        return self.ns * 1e-9


@contextmanager
def connect(serial):
    adb = ["adb", "-s", serial] if serial else ["adb", "-d"]
    port = subprocess.check_output(adb + ["forward", "tcp:0", "localabstract:nightfall.hfr.stream60"],
                                   text=True, timeout=10).strip()
    try:
        with socket.create_connection(("127.0.0.1", int(port)), timeout=10) as sock:
            with sock.makefile("rb") as source:
                yield source
    finally:
        subprocess.run(adb + ["forward", "--remove", "tcp:" + port], timeout=5, check=False)


def samples(source):
    if source.read(4) != b"NFS1":
        raise IOError("PixelでHFR Recorder 0.7以降を開き、他の撮影を終了してください")
    config = b""
    last = -1
    while True:
        header = source.read(HEADER.size)
        if len(header) != HEADER.size:
            raise EOFError("Pixelの映像転送が終了しました")
        size, flags, ns, exposure, iso, focus = HEADER.unpack(header)
        if not 0 < size <= 8_388_608:
            raise ValueError("invalid H.264 packet size")
        data = source.read(size)
        if len(data) != size:
            raise EOFError("USB映像が途中で切断されました")
        if flags & 2:
            config = data
            continue
        key = bool(flags & 1)
        if ns <= last or not config or (last < 0 and not key):
            raise ValueError("invalid sensor time or missing H.264 configuration/keyframe")
        last = ns
        yield Sample(ns, exposure, iso, focus, key, config + data if key else data)


class Clip:
    """Store encoded packets directly. CSV row i describes decoded frame i."""

    def __init__(self, path, first, start, machine, px_mm):
        self.path = path
        path.mkdir(parents=True)
        self.meta = dict(machine=machine, px_mm=px_mm, first_sensor_ns=first.ns,
                         strobe_start_s=start - first.t, frames=0, largest_gap_ms=0.)
        self.first = first
        self.last = None
        self.mp4 = av.open(str(path / "partial.mp4"), "w")
        with av.open(io.BytesIO(first.data), format="h264") as template:
            self.stream = self.mp4.add_stream_from_template(template.streams.video[0])
        self.stream.time_base = TIME_BASE
        self.file = (path / "frames.csv").open("w", newline="")
        self.rows = csv.writer(self.file)
        self.rows.writerow(("frame_0based", "video_pts_s", "sensor_ns", "exposure_ns", "iso",
                            "focus_D", "score", "front_x", "front_y", "rear_a_x", "rear_a_y",
                            "rear_b_x", "rear_b_y"))

    def append(self, sample):
        pkt = av.Packet(sample.data)
        pkt.stream = self.stream
        pkt.time_base = TIME_BASE
        pkt.pts = pkt.dts = round((sample.ns - self.first.ns) / 1000)
        pkt.duration = 16667
        pkt.is_keyframe = sample.key
        pts = pkt.pts
        self.mp4.mux(pkt)
        self.rows.writerow((self.meta["frames"], pts / 1e6, sample.ns, sample.exposure_ns,
                            sample.iso, round(sample.focus, 5), round(sample.score, 2),
                            *(sample.points if sample.score >= 250 else ("",) * 6)))
        self.meta["frames"] += 1
        if self.last is not None:
            self.meta["largest_gap_ms"] = max(self.meta["largest_gap_ms"],
                                               (sample.ns - self.last) / 1e6)
        self.last = sample.ns

    def finish(self, last_flash, reason):
        try:
            self.mp4.close()
        finally:
            self.file.close()
        self.meta.update(strobe_end_s=last_flash - self.first.t, reason=reason,
                         complete=reason == "lights_off")
        if self.meta["complete"]:
            (self.path / "partial.mp4").rename(self.path / "hfr_capture.mp4")
        (self.path / "stream.json").write_text(json.dumps(self.meta, indent=2) + "\n")


class Recorder:
    def __init__(self, root, machine="mini_r2_1", px_mm=1.09):
        self.machine, self.px_mm = machine, px_mm
        self.root = Path(root) / datetime.now().strftime("stream60-%Y%m%d-%H%M%S-%f")
        self.triangle = Triangle(machine, px_mm)
        self.gate = StrobeGate()
        self.ring = deque(maxlen=300)
        self.clip = None
        self.count = 0
        self.last_path = None
        self.last_size = 0
        self.previous_ns = None
        self.gaps = 0
        self.frames = 0
        self.times = deque(maxlen=120)
        self.status = {"state": "starting", "saved": 0}

    def accept(self, sample):
        if self.previous_ns is not None and sample.ns - self.previous_ns > 25_000_000:
            self.gaps += 1
        self.previous_ns = sample.ns
        self.frames += 1
        self.times.append(sample.t)
        # Retain at least 2 s of candidate history, 0.5 s pre-roll and a GOP.
        self.ring.append(sample)
        while self.ring[0].t < sample.t - 4.:
            self.ring.popleft()
        event = self.gate.update(sample.t, sample.score)
        if event == "start":
            keys = [i for i, item in enumerate(self.ring) if item.key]
            if not keys:
                raise ValueError("No keyframe within pre-roll")
            index = max((i for i in keys if self.ring[i].t <= self.gate.start - .5),
                        default=keys[0])
            path = self.root / f"run-{self.count + 1:04d}"
            self.clip = Clip(path, self.ring[index], self.gate.start, self.machine, self.px_mm)
            for item in list(self.ring)[index:-1]:
                self.clip.append(item)
        if self.clip:
            self.clip.append(sample)
        if event == "end":
            self.finish("lights_off")
        if event or self.frames % 15 == 0:
            fps = (len(self.times) - 1) / (self.times[-1] - self.times[0])
            self.status = dict(state="recording" if self.clip else "armed",
                               frames=self.frames, fps=round(fps, 2), saved=self.count,
                               gaps_over_25ms=self.gaps,
                               exposure_us=round(sample.exposure_ns / 1000),
                               iso=sample.iso, focus=round(sample.focus, 3),
                               last_path=self.last_path, video_bytes=self.last_size)

    def finish(self, reason):
        if self.clip:
            clip, self.clip = self.clip, None
            clip.finish(self.gate.last_flash, reason)
            self.last_path = str(clip.path.resolve())
            self.last_size = next(clip.path.glob("*.mp4")).stat().st_size
            if reason == "lights_off":
                self.count += 1
            print("[stream60]", reason, self.last_path, flush=True)

    def receive(self, source, stop):
        decoder = av.CodecContext.create("h264", "r")
        decoder.thread_count = 2
        decoder.thread_type = "SLICE"
        try:
            for sample in samples(source):
                frames = decoder.decode(av.Packet(sample.data))
                if len(frames) != 1:
                    raise ValueError("expected one AVC frame per packet without B frames")
                sample.score, sample.points = self.triangle.measure(frames[0])
                self.accept(sample)
                if stop.is_set():
                    break
        finally:
            partial = self.clip is not None
            self.finish("interrupted")
            self.status = dict(self.status, partial=partial, video_bytes=self.last_size)


class UsbJob:
    def __init__(self, output_root, serial=None, machine="mini_r2_1", px_mm=1.09):
        self.recorder = Recorder(output_root, machine, px_mm)
        self.stop = threading.Event()
        self.serial = serial
        self.error = None
        self.thread = threading.Thread(target=self.run, name="pixel-usb60", daemon=True)

    def run(self):
        try:
            with connect(self.serial) as source:
                self.recorder.receive(source, self.stop)
        except Exception as exc:
            self.error = str(exc)
        finally:
            self.recorder.status = dict(self.recorder.status, state="error" if self.error else "idle",
                                        error=self.error, last_path=self.recorder.last_path)

    def close(self):
        self.stop.set()
        self.thread.join(15)
        if self.thread.is_alive():
            raise TimeoutError("USB転送の終了待ちがタイムアウトしました")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--adb-serial")
    parser.add_argument("--machine", default="mini_r2_1")
    parser.add_argument("--px-mm", default=1.09, type=float)
    parser.add_argument("--seconds", type=float)
    args = parser.parse_args()
    job = UsbJob(args.output_root, args.adb_serial, args.machine, args.px_mm)
    started = time.monotonic()
    job.thread.start()
    try:
        while job.thread.is_alive():
            job.thread.join(2)
            print(job.recorder.status, flush=True)
            if args.seconds and time.monotonic() - started >= args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        job.close()
    if job.error:
        raise SystemExit(job.error)
