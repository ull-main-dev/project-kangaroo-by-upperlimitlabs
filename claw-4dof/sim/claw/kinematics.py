"""Analytic kinematics for the 3 positioning joints (base yaw + 2-link planar arm).

Angles follow the MuJoCo model: shoulder and elbow are measured from vertical and
positive tilts the arm forward. The palm is rigid on the forearm, so the tool
point (between the jaw tips) sits at a fixed offset in the forearm frame.
"""

from __future__ import annotations

import math

import numpy as np

# Measured from the STL parts; must match claw/model/claw.xml (tools/build_model.py).
SHOULDER_OFFSET = 0.014   # shoulder pivot ahead of the base axis
SHOULDER_HEIGHT = 0.0955  # shoulder pivot above the table
UPPER_ARM = 0.100         # shoulder pivot -> elbow pivot
TOOL_LENGTH = 0.148       # elbow pivot -> tool point, along the forearm
TOOL_OFFSET = -0.0067     # tool point offset across the forearm (negative = behind)

_L2 = math.hypot(TOOL_LENGTH, TOOL_OFFSET)
_DELTA = math.atan2(TOOL_OFFSET, TOOL_LENGTH)  # tool direction relative to the forearm


class Unreachable(ValueError):
    pass


def fk(q: np.ndarray) -> np.ndarray:
    """Tool point position (world, m) for joint angles [base, shoulder, elbow, ...]."""
    base, shoulder, elbow = q[0], q[1], q[2]
    tool = shoulder + elbow + _DELTA
    r = SHOULDER_OFFSET + UPPER_ARM * math.sin(shoulder) + _L2 * math.sin(tool)
    z = SHOULDER_HEIGHT + UPPER_ARM * math.cos(shoulder) + _L2 * math.cos(tool)
    return np.array([r * math.cos(base), r * math.sin(base), z])


def ik(target: np.ndarray) -> np.ndarray:
    """Joint angles [base, shoulder, elbow] placing the tool point at `target`.

    Uses the elbow-forward solution, matching the joint range.
    """
    x, y, z = target
    base = math.atan2(y, x)
    r = math.hypot(x, y) - SHOULDER_OFFSET
    h = z - SHOULDER_HEIGHT
    d2 = r * r + h * h
    cos_bend = (d2 - UPPER_ARM**2 - _L2**2) / (2 * UPPER_ARM * _L2)
    if not -1.0 - 1e-9 <= cos_bend <= 1.0 + 1e-9:
        raise Unreachable(f"target {np.round(target, 3)} is out of reach")
    bend = math.acos(min(1.0, max(-1.0, cos_bend)))
    shoulder = math.atan2(r, h) - math.atan2(_L2 * math.sin(bend), UPPER_ARM + _L2 * math.cos(bend))
    return np.array([base, shoulder, bend - _DELTA])
