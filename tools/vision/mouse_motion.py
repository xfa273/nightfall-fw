"""Recover continuous pose intervals and motion windows from real-time PTS."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from aruco_trajectory import savitzky_golay


@dataclass
class Motion:
    # Inclusive frame numbers in the original video, including a separate crop.
    start: int
    end: int
    first: int
    last: int
    review: list[str]
    rollback_offset: int | None = None  # frames relative to start
    rollback_mm: float | None = None


@dataclass
class Track:
    measured: np.ndarray
    segment: np.ndarray
    pose: np.ndarray  # x mm, y mm, unwrapped yaw deg
    speed: np.ndarray
    runs: list[Motion]


def angle_delta(a, b):
    return (a - b + 180) % 360 - 180


def continuous(t, pose, left, right):
    dt = t[right] - t[left]
    distance = np.linalg.norm(pose[left, :2] - pose[right, :2], axis=-1)
    yaw = np.abs(angle_delta(pose[left, 2], pose[right, 2]))
    # Tolerances are for splitting implausible jumps, not a speed estimate.
    return (distance <= 2 + 3500 * dt) & (yaw <= 5 + 3000 * dt)


def segments(t, pose, valid):
    # Suppress an isolated spike only when its two neighbours agree.
    i = np.arange(1, len(t) - 1)
    spike = (
        valid[i - 1]
        & valid[i + 1]
        & continuous(t, pose, i - 1, i + 1)
        & ~continuous(t, pose, i - 1, i)
        & ~continuous(t, pose, i, i + 1)
    )
    valid[i[spike]] = False
    keep = np.flatnonzero(valid)
    if not len(keep):
        return
    a, b = keep[:-1], keep[1:]
    # Bridge at most two missed observations, never a long PTS gap.
    link = (b - a <= 3) & (t[b] - t[a] <= 0.020) & continuous(t, pose, a, b)
    for good in np.split(keep, np.flatnonzero(~link) + 1):
        if len(good) >= 3:
            yield good


def windows(t, pose, speed, measured, pause):
    """Bracket activity using displacement and yaw over ~40 ms, including spins."""
    half = max(1, round(0.020 / np.median(np.diff(t))))
    idx = np.arange(len(t))
    a, b = np.maximum(idx - half, 0), np.minimum(idx + half, len(t) - 1)
    dt = t[b] - t[a]
    displacement = np.linalg.norm(pose[b, :2] - pose[a, :2], axis=1)
    rotation = np.abs(pose[b, 2] - pose[a, 2])
    activity = np.maximum(displacement / 60, rotation / 150) / dt
    # Include slow settling/back-roll separated by a brief zero crossing.
    # A dip shorter than 60 ms alone cannot establish a stationary endpoint.
    moving = np.flatnonzero(activity > 0.4)
    if not len(moving):
        return
    groups = []
    for span in np.split(moving, np.flatnonzero(np.diff(t[moving]) > 0.06) + 1):
        if activity[span].max() < 1:
            continue
        start, end = int(span[0]), int(span[-1])
        if groups and t[start] - t[groups[-1][1]] <= pause:
            groups[-1][1] = end
        else:
            groups.append([start, end])
    for start, end in groups:
        if t[end] - t[start] < 0.06:
            continue
        moving = pose[start : end + 1]
        travel = np.linalg.norm(np.diff(moving[:, :2], axis=0), axis=1)
        if travel.sum() < 20 and np.ptp(moving[:, 2]) < 30:
            continue
        first = int(np.searchsorted(t, t[start] - 0.22))
        last = int(np.searchsorted(t, t[end] + 0.22, side="right") - 1)
        reasons = []
        if t[start] - t[first] < 0.15 or t[last] - t[end] < 0.15:
            reasons.append("incomplete_rest")
        elif (
            max(np.median(speed[first:start]), np.median(speed[end + 1 : last + 1]))
            > 15
        ):
            reasons.append("unstable_rest")
        if np.mean(measured[first : last + 1]) < 0.98:
            reasons.append("missing_poses")
        # A hand carrying the mouse back to the start is not a forward run.
        offset = rollback = None
        if travel.sum() >= 20:
            heading = np.radians(moving[:-1, 2])
            forward = np.column_stack([np.cos(heading), np.sin(heading)])
            steps = (np.diff(moving[:, :2], axis=0) * forward).sum(1)
            progress = np.cumsum(steps)
            if steps.sum() < 0.65 * travel.sum():
                reasons.append("non_forward_motion")
            elif progress.max() - progress[-1] > 4:
                offset = int(progress.argmax()) + 1
                rollback = float(progress.max() - progress[-1])
                reasons.append("rollback")
        yield Motion(start, end, first, last, reasons, offset, rollback)


def track(t, points, scores, pause=0.4):
    """Keep missing, interpolated and measured rows distinct. No extrapolation."""
    if len(t) < 3 or not np.isfinite(t).all() or not np.all(np.diff(t) > 0):
        raise ValueError("Expected increasing presentation times")
    if np.median(np.diff(t)) > 0.020:
        raise ValueError(
            "Use the original HFR video at capture speed (typically 240 fps)"
        )
    if not np.isfinite(pause) or pause < 0.2:
        raise ValueError("Minimum pause is 0.2 s")
    vector = points[:, 1] - points[:, 0]
    baseline = np.linalg.norm(vector, axis=1)
    valid = (scores.min(axis=1) >= 0.4) & (baseline >= 18) & (baseline <= 33)
    yaw = np.degrees(np.arctan2(vector[:, 1], vector[:, 0]))
    raw = np.column_stack([points[:, 0], yaw])
    pose = np.full_like(raw, np.nan, dtype=float)
    speed = np.full(len(t), np.nan)
    segment = np.zeros(len(t), dtype=int)
    runs = []
    for k, good in enumerate(segments(t, raw, valid), 1):
        lo, hi = int(good[0]), int(good[-1]) + 1
        times = t[lo:hi]
        samples = raw[good].copy()
        samples[:, 2] = np.degrees(np.unwrap(np.radians(samples[:, 2])))
        # Symmetric smoothing avoids a causal filter delay in turn analysis.
        width = max(5, 2 * round(0.018 / np.median(np.diff(times))) + 1)
        for j in range(3):
            v = np.interp(times, t[good], samples[:, j])
            pose[lo:hi, j] = savitzky_golay(v, width)
        segment[lo:hi] = k
        velocity = np.gradient(pose[lo:hi, :2], times, axis=0)
        speed[lo:hi] = np.linalg.norm(velocity, axis=1)
        for m in windows(times, pose[lo:hi], speed[lo:hi], valid[lo:hi], pause):
            runs.append(
                Motion(
                    m.start + lo,
                    m.end + lo,
                    m.first + lo,
                    m.last + lo,
                    m.review,
                    m.rollback_offset,
                    m.rollback_mm,
                )
            )
    return Track(valid & (segment > 0), segment, pose, speed, runs)
