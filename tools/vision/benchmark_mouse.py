"""Compare continuity against the archived fixed-slot two-label extractions."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import aruco_trajectory as aruco
import cv2
import numpy as np
from markerless_trajectory import sha256_file
from mouse_data import SCALE, transform
from mouse_motion import track
from mouse_pose import DEFAULT_MODEL, load_model
from track_mouse import extract


def held_out(root, model_path, trained):
    sources = json.loads(model_path.with_suffix(".sources.json").read_text())
    if sorted(trained) != sorted(s["video_sha256"] for s in sources):
        raise ValueError("Model and training sources do not match")
    sessions = {s["session"] for s in sources}
    videos = {p.parent.name: p for p in root.rglob("hfr_capture.mp4")}
    selected = {}
    for qa_path in sorted(root.rglob("qa_report.json")):
        qa = json.loads(qa_path.read_text())
        count = qa.get("markerless_pose", {}).get("front_label_detected_frames", 0)
        if not count:
            continue
        video = videos[Path(qa["input"]["path"]).parent.name]
        report = json.loads(video.with_name("hfr_report.json").read_text())
        optical = report.get("optical_trigger") or {}
        if (
            not optical.get("enabled")
            or optical.get("protocol") != "framed-fixed-slot-v1"
        ):
            continue
        name = report["record_nonce"].removeprefix("manual-")
        if name.split("-run")[0] in sessions or qa["input"]["sha256"] in trained:
            continue
        # Give the existing detector its best recorded front-label coverage.
        if name not in selected or count > selected[name][0]:
            selected[name] = (
                count,
                video,
                qa_path.parent,
                qa["input"]["sha256"],
                optical.get("stop_token_type"),
            )
    for name, (_, video, folder, digest, stop) in sorted(selected.items()):
        if sha256_file(video) != digest:
            raise ValueError(f"Input hash mismatch for {name}")
        yield name, video, folder, digest, stop


def compare(folder, t, xy, scores):
    cal = json.loads((folder / "calibration.json").read_text())
    corners = cal["canonical"]["target_corners"]
    h = transform([np.mean(corners[str(i)], axis=0) for i in aruco.FIXED_ORDER])
    with (folder / "trajectory.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != len(t) or not np.allclose(
        [float(r["video_pts_s"]) for r in rows], t, atol=2e-6, rtol=0
    ):
        raise ValueError(f"Archived PTS mismatch in {folder}")
    pixels = np.float32([[r[f"label_{a}_px"] or "nan" for a in "xy"] for r in rows])
    old = cv2.perspectiveTransform(pixels[None], h)[0] * SCALE
    old[~np.isfinite(pixels).all(1)] = np.nan
    # Use exactly the same window on both sides. Never smooth or fill jumps.
    mask = (t >= 1.5) & (t < 4)

    def jumps(pts):
        return int((np.linalg.norm(np.diff(pts[mask], axis=0), axis=1) > 10).sum())

    prev_valid = np.array(
        [r["pose_valid"] == "1" and r["heading_valid"] == "1" for r in rows]
    )
    pair = np.array(
        [
            r["position_source"] == "blue_label"
            and r["heading_source"] == "front_label"
            for r in rows
        ]
    )
    current = track(t, xy, scores)
    return {
        "frames": len(t),
        "window_frames": int(mask.sum()),
        "old_valid": int(prev_valid[mask].sum()),
        "old_direct_pair": int((prev_valid & pair & mask).sum()),
        "new_measured": int(current.measured[mask].sum()),
        "old_steps_over_10mm": jumps(old),
        "new_steps_over_10mm": jumps(xy[:, 0]),
        "windows": len(current.runs),
        "review": sum(bool(m.review) for m in current.runs),
        "motion_pts_s": [[float(t[m.start]), float(t[m.end])] for m in current.runs],
    }


def evaluate(root, model_path, output):
    model, trained = load_model(model_path)
    results = {}
    for name, video, folder, digest, stop in held_out(root, model_path, trained):
        t, xy, scores, _, _ = extract(video, model)
        results[name] = {
            "video_sha256": digest,
            "old_csv_sha256": sha256_file(folder / "trajectory.csv"),
            "reported_stop": stop,
            **compare(folder, t, xy, scores),
        }
        print(name, results[name]["motion_pts_s"], flush=True)
    if not results:
        raise ValueError("No eligible held-out videos")
    sums = {
        key: sum(s[key] for s in results.values())
        for key, v in next(iter(results.values())).items()
        if isinstance(v, int)
    }
    report = {
        "model_sha256": sha256_file(model_path),
        "videos": len(results),
        "totals": sums,
        "runs": results,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
    print(len(results), sums)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    args = parser.parse_args()
    cv2.setNumThreads(3)
    evaluate(args.root, args.model, args.output)
