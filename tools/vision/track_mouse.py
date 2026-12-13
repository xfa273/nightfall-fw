"""Find micromouse runs on the fixed 8x8 board without LED triggers."""

from __future__ import annotations

import argparse
import base64
import csv
import json
import subprocess
import sys
import time
from pathlib import Path

import aruco_trajectory as aruco
import cv2
import mouse_pose
import numpy as np
from markerless_trajectory import sha256_file, video_timestamps
from mouse_data import LAYOUT, MARGIN, SCALE, SIDE, centers, transform
from mouse_motion import track


def extract(path, model, thumbnails=None):
    """Use one four-centre transform for a fixed camera, checking it throughout."""
    cap, info = aruco.open_video(path)
    detector = aruco.make_detector()
    anchor = None
    checks = []
    frames, originals, poses, scores = [], [], [], []

    def infer():
        points, score = mouse_pose.predict(model, frames)
        poses.append(points)
        scores.append(score)
        if thumbnails is not None:
            for original, (x, y) in zip(originals, points[:, 0]):
                crop = np.array(
                    [[SCALE, 0, 56 - x * SCALE], [0, SCALE, 56 - y * SCALE], [0, 0, 1]]
                )
                thumbnails.append(
                    cv2.warpPerspective(original, crop @ matrix, (112, 112))
                )
            originals.clear()
        frames.clear()

    ref = None
    timestamps = []
    count = 0
    period = max(1, round(info.fps * 0.4))
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            timestamps.append(cap.get(cv2.CAP_PROP_POS_MSEC) / 1000)
            if count % period == 0 or (anchor is None and count % 8 == 0):
                src = centers(frame, detector)
                if src is None:
                    # ArUco rejects contours touching the image border. Only
                    # recover IDs with all corners inside the original frame.
                    border = 32
                    padded = cv2.copyMakeBorder(
                        frame,
                        border,
                        border,
                        border,
                        border,
                        cv2.BORDER_CONSTANT,
                        value=(128, 128, 128),
                    )
                    src = centers(padded, detector, border)
                if src is not None:
                    if anchor is None:
                        # A colour-only model can follow a wall on a monochrome input.
                        if (
                            not model.low_color
                            and np.ptp(frame[::8, ::8], axis=2).max() <= 2
                        ):
                            raise ValueError(
                                "Monochrome video: select --model build/mouse_gray.pt"
                            )
                        anchor = src
                        matrix = transform(anchor)
                        ref = cv2.warpPerspective(
                            frame,
                            np.diag([SCALE, SCALE, 1]) @ matrix,
                            (int(SIDE * SCALE),) * 2,
                        )
                    delta = np.linalg.norm(src - anchor, axis=1).max()
                    if delta > 3:
                        raise ValueError(
                            f"Board moved by {delta:.1f} px at frame {count}"
                        )
                    checks.append(count)
            if anchor is not None:
                frames.append(cv2.warpPerspective(frame, matrix, (SIDE, SIDE)))
                if thumbnails is not None:
                    originals.append(frame)
            if len(frames) == 32:
                infer()
            count += 1
    finally:
        cap.release()

    if not checks or count < 5:
        raise ValueError("Need a fixed view with markers 5, 7, 4 and 6")
    if max(np.diff([0, *checks, count])) > info.fps * 2:
        raise ValueError("Board alignment could not be verified for over 2 seconds")
    if frames:
        infer()
    xy = np.concatenate(poses)
    xy = (xy - [MARGIN, SIDE - MARGIN]) * [SCALE, -SCALE]
    xy = np.pad(xy, ((checks[0], 0), (0, 0), (0, 0)), constant_values=np.nan)
    score = np.pad(np.concatenate(scores), ((checks[0], 0), (0, 0)))
    pts = presentation_times(path, np.array(timestamps))
    return pts, xy, score, ref, checks


def presentation_times(path, decoded):
    # Fast path for our H.264 MP4s. B-frames arrive in decode order, so
    # verify the sorted packet times against the *decoded* display clock.
    result = subprocess.run(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "packet=pts_time",
            "-of",
            "csv=p=0",
            str(path),
        ],
        check=True,
        text=True,
        capture_output=True,
    )
    packets = [s.split(",")[0] for s in result.stdout.splitlines()]
    if len(packets) == len(decoded) and all(p and p != "N/A" for p in packets):
        pts = np.sort(np.array(packets, dtype=float))
        pts -= pts[0]
        if np.all(np.diff(pts) > 0) and np.allclose(
            pts, decoded - decoded[0], rtol=0, atol=2e-6
        ):
            return pts
    return video_timestamps(path, len(decoded))[0]


def write_csv(path, times, xy, scores, result, indices):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "frame",
                "video_pts_s",
                "x_mm",
                "y_mm",
                "yaw_deg_unwrapped",
                "speed_mm_s",
                "pose_valid",
                "heading_valid",
                "segment",
                "interpolated",
                "center_score",
                "front_score",
                "center_raw_x_mm",
                "center_raw_y_mm",
                "front_raw_x_mm",
                "front_raw_y_mm",
            ]
        )

        def fmt(x):
            return f"{x:.6f}" if np.isfinite(x) else ""

        for i in indices:
            valid = int(result.measured[i])
            segment = int(result.segment[i])
            writer.writerow(
                [
                    i,
                    fmt(times[i]),
                    *map(fmt, result.pose[i]),
                    fmt(result.speed[i]),
                    valid,
                    valid,
                    segment,
                    int(segment > 0 and not valid),
                    *map(fmt, scores[i]),
                    *map(fmt, xy[i].ravel()),
                ]
            )


def export(folder, t, xy, scores, result):
    folder.mkdir(parents=True, exist_ok=False)
    write_csv(folder / "tracks.csv", t, xy, scores, result, range(len(t)))
    runs = []
    for i, m in enumerate(result.runs, 1):
        name = ("review" if m.review else "run") + f"{i:03}"
        dest = folder / name
        dest.mkdir()
        write_csv(
            dest / "trajectory.csv", t, xy, scores, result, range(m.first, m.last + 1)
        )
        active = slice(m.start, m.end + 1)
        runs.append(
            {
                "folder": name,
                "review": m.review,
                "rollback_frame": m.start + m.rollback_offset
                if m.rollback_offset is not None
                else None,
                "rollback_mm": m.rollback_mm,
                "motion_frames": [m.start, m.end],
                "csv_frames": [m.first, m.last],
                "motion_pts_s": [float(t[m.start]), float(t[m.end])],
                "start_pose": result.pose[m.start].tolist(),
                "end_pose": result.pose[m.end].tolist(),
                "peak_speed_mm_s": float(result.speed[active].max()),
                "measured_fraction": float(result.measured[active].mean()),
            }
        )
    return runs


def jpeg(image):
    ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
    if not ok:
        raise RuntimeError("Could not encode preview")
    return "data:image/jpeg;base64," + base64.b64encode(data).decode("ascii")


def preview(folder, board, images, offset, runs, times, result, scores):
    template = Path(__file__).with_name("mouse_review.html").read_text()
    motion = []
    for run, m in zip(runs, result.runs):
        section = slice(m.first, m.last + 1)
        pose = result.pose[section]
        # Embed the actual rectified crop at each frame for offline review.
        frames = images[m.first - offset : m.last - offset + 1]
        strips = [
            jpeg(np.hstack(frames[j : j + 64])) for j in range(0, len(frames), 64)
        ]
        data = np.column_stack(
            [
                times[section],
                pose,
                result.speed[section],
                scores[section].min(axis=1),
                result.measured[section],
            ]
        )
        motion.append({**run, "poses": data.round(5).tolist(), "images": strips})
        scene = board.copy()
        pixels = np.rint(
            pose[:, :2] * [1, -1] + [MARGIN * SCALE, (SIDE - MARGIN) * SCALE]
        ).astype(np.int32)
        cv2.polylines(scene, [pixels], False, (33, 32, 25), 7, cv2.LINE_AA)
        cv2.polylines(scene, [pixels], False, (246, 229, 63), 3, cv2.LINE_AA)
        for j, colour in [
            (m.start - m.first, (117, 234, 59)),
            (m.end - m.first, (53, 179, 255)),
        ]:
            cv2.circle(scene, tuple(pixels[j]), 9, (33, 32, 25), -1, cv2.LINE_AA)
            cv2.circle(scene, tuple(pixels[j]), 6, colour, -1, cv2.LINE_AA)
        if not cv2.imwrite(str(folder / run["folder"] / "path.png"), scene):
            raise RuntimeError("Could not write path.png")
    payload = {
        "board": jpeg(board),
        "runs": motion,
        "origin": [MARGIN * SCALE, (SIDE - MARGIN) * SCALE],
        "coverage": round(float(result.measured.mean()) * 100, 1),
    }
    (folder / "review.html").write_text(
        template.replace("/*MOUSE_DATA*/", json.dumps(payload, allow_nan=False))
    )


def analyze(video, model_path, output=None, pause=0.4):
    started = time.monotonic()
    if output is not None and output.exists():
        raise FileExistsError(f"Choose a new output directory: {output}")
    model, used = mouse_pose.load_model(model_path)
    digest = sha256_file(video)
    images = []
    times, xy, scores, board, checks = extract(video, model, images)
    result = track(times, xy, scores, pause)
    if output is None:
        parent = video.parent
        output = parent / (video.stem + "_tracks")
        counter = 1
        while output.exists():
            counter += 1
            output = parent / f"{video.stem}_tracks_{counter}"
    runs = export(output, times, xy, scores, result)
    preview(output, board, images, checks[0], runs, times, result, scores)
    qa = {
        "schema": "nightfall_mouse_review_v1",
        "safety_qualified": False,
        "coordinates": "apparent_board_mm_ccw_deg",
        "trigger": "motion",
        "video_sha256": digest,
        "model_sha256": sha256_file(model_path),
        "board_layout_sha256": sha256_file(LAYOUT),
        "training_video": digest in used,
        "model": mouse_pose.VERSION,
        "low_color_model": model.low_color,
        "device": mouse_pose.device(),
        "frames": len(times),
        "board_check_frames": checks,
        "max_pts_gap_ms": float(np.diff(times).max() * 1000),
        "pause_s": pause,
        "measured_frames": int(result.measured.sum()),
        "interpolated_frames": int(np.sum((result.segment > 0) & ~result.measured)),
        "runs": runs,
        "analysis_s": round(time.monotonic() - started, 3),
    }
    (output / "report.json").write_text(
        json.dumps(qa, indent=2, allow_nan=False) + "\n"
    )
    return output, qa


def watch_transfers(root):
    """Watch only newly published runs. The Pixel collector renames folders atomically."""
    if not root.is_dir():
        raise ValueError(f"Missing transfer directory: {root}")

    def published():
        return {
            p
            for p in root.glob("*/hfr_capture.mp4")
            if not p.parent.name.startswith(".")
            and p.with_name("hfr_report.json").is_file()
        }

    seen = published()
    print(f"転送待ち　{root}　既存 {len(seen)} 本を除外　終了は Ctrl+C", flush=True)
    while True:
        time.sleep(1)
        new = published() - seen
        for video in sorted(new):
            seen.add(video)
            yield video


def present(dest, report, open_page):
    print(
        f"{report['measured_frames']}/{report['frames']} poses in {report['analysis_s']} s"
    )
    for run in report["runs"]:
        lo, hi = run["motion_pts_s"]
        print(f"{run['folder']}  {lo:.3f}–{hi:.3f} s", *run["review"])
    if not report["runs"]:
        print("No motion window found. Check visibility and the four markers.")
    print(dest / "review.html", flush=True)
    if open_page:
        import webbrowser

        webbrowser.open((dest / "review.html").resolve().as_uri())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "path", type=Path, help="MP4 or, with --watch, the transfer root"
    )
    parser.add_argument("--model", type=Path, default=mouse_pose.DEFAULT_MODEL)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument(
        "--pause-s", type=float, default=0.4, help="split runs at this much rest"
    )
    parser.add_argument(
        "--open", action="store_true", help="open the local review page"
    )
    parser.add_argument(
        "--watch",
        action="store_true",
        help="only process newly transferred Pixel clips until Ctrl+C",
    )
    args = parser.parse_args()
    if args.watch and args.output_dir:
        parser.error("--watch writes next to each video, omit --output-dir")
    if not args.model.is_file():
        parser.error(f"Missing model: {args.model}")
    cv2.setNumThreads(3)
    try:
        videos = watch_transfers(args.path) if args.watch else [args.path]
        for video in videos:
            print(f"解析中　{video}", flush=True)
            try:
                dest, report = analyze(video, args.model, args.output_dir, args.pause_s)
                present(dest, report, args.open)
            except (
                ValueError,
                OSError,
                RuntimeError,
                subprocess.CalledProcessError,
            ) as exc:
                if not args.watch:
                    parser.error(str(exc))
                print(f"解析できませんでした　{exc}", file=sys.stderr)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    except KeyboardInterrupt:
        print("終了しました。")
