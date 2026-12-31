"""Joint angle <-> servo pulse width calibration, stored in YAML."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import yaml

from claw import DEFAULT_CALIB_PATH, JOINTS


@dataclass
class JointCalib:
    center_us: float
    direction: int
    us_per_rad: float
    min_rad: float
    max_rad: float

    def to_us(self, q: float) -> int:
        q = min(max(q, self.min_rad), self.max_rad)
        return int(round(self.center_us + self.direction * self.us_per_rad * q))

    def to_rad(self, us: float) -> float:
        return (us - self.center_us) / (self.direction * self.us_per_rad)


@dataclass
class Calibration:
    joints: dict[str, JointCalib]

    @classmethod
    def load(cls, path: str | Path | None = None) -> Calibration:
        """Load `path`, else ./calib.yaml if present, else the packaged defaults."""
        if path is None:
            path = Path("calib.yaml") if Path("calib.yaml").exists() else DEFAULT_CALIB_PATH
        raw = yaml.safe_load(Path(path).read_text())["joints"]
        missing = set(JOINTS) - raw.keys()
        if missing:
            raise ValueError(f"{path}: missing joints {sorted(missing)}")
        return cls({name: JointCalib(**raw[name]) for name in JOINTS})

    def save(self, path: str | Path) -> None:
        data = {"joints": {name: asdict(self.joints[name]) for name in JOINTS}}
        Path(path).write_text(yaml.safe_dump(data, sort_keys=False))

    def to_us(self, q: np.ndarray) -> tuple[int, ...]:
        return tuple(self.joints[name].to_us(float(v)) for name, v in zip(JOINTS, q))

    def to_rad(self, us: tuple[int, ...]) -> np.ndarray:
        return np.array([self.joints[name].to_rad(u) for name, u in zip(JOINTS, us)])

    def clip(self, q: np.ndarray) -> np.ndarray:
        lo = np.array([self.joints[n].min_rad for n in JOINTS])
        hi = np.array([self.joints[n].max_rad for n in JOINTS])
        return np.clip(q, lo, hi)
