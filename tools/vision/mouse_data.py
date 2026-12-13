"""Build a small, local training set from earlier two-label analyses."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import aruco_trajectory as aruco
import board_layout
import cv2
import numpy as np
from markerless_trajectory import sha256_file

# Rectify at 2 mm per input pixel, leaving room for a mouse on the bottom line.
SIDE = 416
SCALE = 2.0
LAYOUT = Path(__file__).with_name("data") / "board_layout_8x8_60mm.json"
BOARD = board_layout.load(LAYOUT, 781)
MARGIN = (SIDE - BOARD.grid.cells * BOARD.grid_pitch_mm / SCALE) / 2
TARGET = np.float32(
    [np.mean(BOARD.target_corners_px[i], axis=0) for i in aruco.FIXED_ORDER]
)
TARGET = (TARGET - 390) / SCALE + SIDE / 2


def centers(frame, detector, border=0):
    seen = aruco.detect_markers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), detector)
    if not all(
        i in seen and aruco.marker_shape_is_valid(seen[i]) for i in aruco.FIXED_ORDER
    ):
        return None
    corners = np.array([seen[i] for i in aruco.FIXED_ORDER]) - border
    if (corners < -0.5).any() or (
        corners >= np.array(frame.shape[1::-1]) - 2 * border - 0.5
    ).any():
        return None
    return np.float32(corners.mean(axis=1))


def transform(source):
    return cv2.getPerspectiveTransform(np.float32(source), TARGET)


def label_points(folder):
    """Use the original marker centres, including on legacy 780-mm layouts."""
    cal = json.loads((folder / "calibration.json").read_text())
    corners = cal["canonical"]["target_corners"]
    h = transform([np.mean(corners[str(i)], axis=0) for i in aruco.FIXED_ORDER])
    with (folder / "trajectory.csv").open(newline="") as stream:
        for r in csv.DictReader(stream):
            if (
                r["pose_valid"] != "1"
                or r["heading_valid"] != "1"
                or r["heading_source"] != "front_label"
                or r["position_source"] != "blue_label"
                or r["homography_used_previous"] != "0"
                or float(r["pose_confidence"]) < 0.75
                or not 30 <= int(r["label_pixel_count"]) <= 110
                or not 38 <= int(r["front_label_pixel_count"]) <= 160
            ):
                continue
            pts = np.float32(
                [[r[k + "_x_px"], r[k + "_y_px"]] for k in ("label", "front_label")]
            )
            pts = cv2.perspectiveTransform(pts[None], h)[0]
            if 10.5 <= np.linalg.norm(pts[0] - pts[1]) <= 14.5:
                yield int(r["frame"]), pts


def sample_frames(folder, rng):
    points = dict(label_points(folder))
    # Limit stationary lead-in and the several thousand frames of optical tail.
    moving = [
        i
        for i in points
        if i - 4 in points and np.linalg.norm(points[i][0] - points[i - 4][0]) > 1.2
    ]

    def choose(items, n):
        return rng.choice(items, min(len(items), n), replace=False).tolist()

    return {
        i: points[i]
        for i in sorted(set(choose(moving, 100) + choose(list(points), 20)))
    }


def patches(path, samples, rng):
    detector = aruco.make_detector()
    cap, _ = aruco.open_video(path)
    anchor = None
    try:
        for i in range(max(samples) + 1):
            if not cap.grab():
                raise ValueError(f"Missing frame {i} in {path}")
            if i not in samples:
                continue
            ok, frame = cap.retrieve()
            if not ok:
                raise ValueError(f"Decode failed at frame {i} in {path}")
            src = centers(frame, detector)
            if src is None:
                continue
            if anchor is None:
                anchor = src
            if np.max(np.abs(src - anchor)) > 3:
                raise ValueError(f"Camera moved in {path}")
            img = cv2.warpPerspective(frame, transform(src), (SIDE, SIDE))
            pts = samples[i]
            # A random background patch is paired with each mouse patch.
            negative = rng.integers(48, SIDE - 48, size=2)
            if np.linalg.norm(negative - pts[0]) < 105:
                negative = np.where(pts[0] < SIDE / 2, SIDE - 65, 65)
            xy = np.rint(pts[0]).astype(int)

            def crop(c, img=img):
                return cv2.getRectSubPix(img, (96, 96), tuple(map(float, c - 0.5)))

            yield crop(xy), crop(negative), (pts - xy + 48).astype(np.float32), i
    finally:
        cap.release()


def prepare(root, sessions, output):
    rng = np.random.default_rng(1729)
    videos = {v.parent.name: v for v in root.rglob("hfr_capture.mp4")}
    used = set()
    records, sources = [], []
    for qa_path in sorted(root.rglob("qa_report.json")):
        qa = json.loads(qa_path.read_text())
        if (
            qa.get("fixed_markers", {}).get("homography_method")
            != "measured_four_marker_centers"
        ):
            continue
        name = Path(qa["input"]["path"]).parent.name
        session = name.split("manual-")[-1].split("-run")[0]
        if session not in sessions or name in used:
            continue
        video = videos[name]
        samples = sample_frames(qa_path.parent, rng)
        if len(samples) < 40:
            continue
        digest = sha256_file(video)
        if digest != qa["input"]["sha256"]:
            raise ValueError(f"Video does not match QA in {qa_path}")
        items = list(patches(video, samples, rng))
        if not items:
            continue
        print(name.split("manual-")[-1], len(items), flush=True)
        records.extend(items)
        used.add(name)
        sources.append(
            {
                "session": session,
                "video_sha256": digest,
                "csv_sha256": sha256_file(qa_path.with_name("trajectory.csv")),
                "frames": [r[3] for r in items],
            }
        )
    if not records:
        raise ValueError("No verified two-label training examples")
    pos, neg, xy, _ = zip(*records)
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez(
        output,
        positive=np.stack(pos),
        negative=np.stack(neg),
        points=np.stack(xy),
        sources=json.dumps(sources),
    )
    print(f"{len(sources)} videos, {len(records)} pairs")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--sessions", nargs="+", required=True)
    args = p.parse_args()
    cv2.setNumThreads(2)
    prepare(args.root, set(args.sessions), args.output)
