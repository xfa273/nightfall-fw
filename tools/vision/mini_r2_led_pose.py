"""mini r2 CAD reference for the front and two rear strobe LEDs.

Use metric board-plane coordinates (+X right, +Y up), never image row/column.
The camera homography provides the scale. Do not rescale each frame based on
apparent LED spacing, which also changes with blur and partial occlusion.
"""

from __future__ import annotations

import math

import numpy as np

# HM_Nightfall-mini-2e_v1.brd coordinates (right, forward) from the wheel
# cutout centreline and U4. The rear pads are not exactly opposite each other.
LED1 = (0.0, 33.782)
LED2 = (14.224, -31.369)  # right
LED3 = (-14.224, -31.496)  # left
REAR_Y = (LED2[1] + LED3[1]) / 2
MIDPOINT_FORWARD_MM = (LED1[1] + REAR_Y) / 2


def axle_from_midpoint(midpoint_mm, heading_rad):
    """Translate the LED baseline midpoint in the rotating body frame."""
    axis = np.stack((np.cos(heading_rad), np.sin(heading_rad)), axis=-1)
    return np.asarray(midpoint_mm) - MIDPOINT_FORWARD_MM * axis


def axle_from_pair(front_mm, rear_mm, *, rear_led: int):
    """Return the axle centre and CCW heading using LED1 and LED2 or LED3."""
    if rear_led not in (2, 3):
        raise ValueError("rear_led must be 2 (right) or 3 (left)")
    right, forward = LED2 if rear_led == 2 else LED3
    front = np.asarray(front_mm, dtype=float)
    delta = front - np.asarray(rear_mm, dtype=float)
    length = np.linalg.norm(delta, axis=-1)
    if not np.all(np.isfinite(length) & (length > 0)):
        raise ValueError("LED coordinates must be finite and distinct")
    # The measured front-minus-rear vector has a lateral component +right
    # along the CCW normal to the body's forward axis.
    bearing = np.arctan2(delta[..., 1], delta[..., 0])
    yaw = bearing - math.atan2(right, LED1[1] - forward)
    axis = np.stack((np.cos(yaw), np.sin(yaw)), axis=-1)
    return front - LED1[1] * axis, yaw
