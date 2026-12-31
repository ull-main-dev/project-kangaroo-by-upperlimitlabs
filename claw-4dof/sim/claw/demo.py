"""Scripted joint-space trajectories, e.g. a pick-and-place demo built from IK waypoints."""

from __future__ import annotations

import numpy as np

from claw.kinematics import ik

OPEN, CLOSED = 0.45, 0.0


def _pose(xyz, grip: float) -> np.ndarray:
    return np.append(ik(np.asarray(xyz, dtype=float)), grip)


def pick_and_place(cube=(0.15, 0.0, 0.009), place=(0.05, 0.15)) -> list[tuple[float, np.ndarray]]:
    """Waypoints as (seconds to reach, [base, shoulder, elbow, gripper])."""
    cx, cy, cz = cube
    px, py = place
    return [
        (1.5, _pose((cx, cy, 0.06), OPEN)),         # above the cube
        (1.0, _pose((cx + 0.002, cy, cz - 0.003), OPEN)),  # straddle it
        (0.8, _pose((cx + 0.002, cy, cz - 0.003), CLOSED)),  # grip
        (0.6, _pose((cx + 0.002, cy, cz - 0.003), CLOSED)),  # let the servo finish closing
        (1.2, _pose((cx, cy, 0.08), CLOSED)),       # lift
        (1.5, _pose((px, py, 0.08), CLOSED)),       # carry
        (1.0, _pose((px, py, cz + 0.004), CLOSED)),  # lower
        (0.6, _pose((px, py, cz + 0.004), OPEN)),    # release
        (1.0, _pose((px, py, 0.07), OPEN)),         # back off
    ]


class Trajectory:
    """Smooth (cosine-eased) interpolation through joint-space waypoints."""

    def __init__(self, start: np.ndarray, waypoints: list[tuple[float, np.ndarray]]):
        self.points = [np.asarray(start, dtype=float)] + [np.asarray(q, dtype=float) for _, q in waypoints]
        self.times = np.cumsum([0.0] + [d for d, _ in waypoints])

    @property
    def duration(self) -> float:
        return float(self.times[-1])

    def __call__(self, t: float) -> np.ndarray:
        if t >= self.duration:
            return self.points[-1].copy()
        i = int(np.searchsorted(self.times, t, side="right")) - 1
        s = (t - self.times[i]) / (self.times[i + 1] - self.times[i])
        s = 0.5 - 0.5 * np.cos(np.pi * s)
        return (1 - s) * self.points[i] + s * self.points[i + 1]
