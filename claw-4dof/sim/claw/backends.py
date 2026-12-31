"""One control interface for the simulated arm, the real arm, or both at once.

Controllers (teleop, IK scripts, RL policies) only talk to `Backend`:

    backend.command(q)   # joint targets in rad: [base, shoulder, elbow, gripper]
    backend.step(dt)     # advance time (physics for sim, nothing for real)
    backend.joints()     # best-known joint angles
"""

from __future__ import annotations

import socket
import threading
import time
from abc import ABC, abstractmethod

import mujoco
import numpy as np

from claw import JOINTS, MODEL_PATH
from claw.calib import Calibration
from claw.protocol import (
    PORT,
    TELEMETRY_SIZE,
    MsgType,
    ProtocolError,
    Telemetry,
    pack_command,
    unpack_telemetry,
)


class Backend(ABC):
    @abstractmethod
    def command(self, q: np.ndarray) -> None: ...

    def step(self, dt: float) -> None:
        pass

    @abstractmethod
    def joints(self) -> np.ndarray: ...

    def close(self) -> None:
        pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class SimBackend(Backend):
    """MuJoCo digital twin. Exposes `model` and `data` for viewers and RL envs."""

    def __init__(self, model_path=MODEL_PATH, keyframe: str | None = "home"):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self._qpos_adr = [self.model.joint(n).qposadr[0] for n in ("base", "shoulder", "elbow", "jaw_l")]
        self.reset(keyframe)

    def reset(self, keyframe: str | None = "home") -> None:
        if keyframe is None:
            mujoco.mj_resetData(self.model, self.data)
        else:
            mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key(keyframe).id)
        mujoco.mj_forward(self.model, self.data)

    def apply_limits(self, calib: Calibration) -> None:
        """Restrict the twin to the real arm's calibrated range (also limits the viewer sliders)."""
        joints = {"base": ["base"], "shoulder": ["shoulder"], "elbow": ["elbow"], "gripper": ["jaw_l", "jaw_r"]}
        for i, name in enumerate(JOINTS):
            lo, hi = calib.joints[name].min_rad, calib.joints[name].max_rad
            self.model.actuator_ctrlrange[i] = (lo, hi)
            for j in joints[name]:
                self.model.joint(j).range[:] = (lo, hi)
        self.data.ctrl[:] = np.clip(self.data.ctrl, *self.model.actuator_ctrlrange.T)

    def command(self, q: np.ndarray) -> None:
        lo, hi = self.model.actuator_ctrlrange.T
        self.data.ctrl[:] = np.clip(q, lo, hi)

    def step(self, dt: float) -> None:
        for _ in range(max(1, round(dt / self.model.opt.timestep))):
            mujoco.mj_step(self.model, self.data)

    def joints(self) -> np.ndarray:
        return self.data.qpos[self._qpos_adr].copy()

    def tcp(self) -> np.ndarray:
        return self.data.site("tcp").xpos.copy()


class RealBackend(Backend):
    """The physical arm over Wi-Fi UDP. Call `command()` at ~50 Hz to feed the watchdog."""

    def __init__(self, host: str = "claw.local", calib: Calibration | None = None, port: int = PORT):
        self.calib = calib or Calibration.load()
        self.addr = (socket.gethostbyname(host), port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.settimeout(0.2)
        self._seq = 0
        self._last_q = np.zeros(len(JOINTS))
        self.telemetry: Telemetry | None = None
        self.telemetry_time = 0.0
        self._running = True
        self._rx = threading.Thread(target=self._receive, daemon=True)
        self._rx.start()

    def _send(self, msg_type: MsgType, us=(0, 0, 0, 0)) -> None:
        self._seq = (self._seq + 1) & 0xFFFF
        self.sock.sendto(pack_command(msg_type, self._seq, us), self.addr)

    def _receive(self) -> None:
        while self._running:
            try:
                data, _ = self.sock.recvfrom(64)
            except (TimeoutError, socket.timeout):
                continue
            except OSError:
                return  # socket closed
            if len(data) != TELEMETRY_SIZE:
                continue
            try:
                self.telemetry = unpack_telemetry(data)
                self.telemetry_time = time.monotonic()
            except ProtocolError:
                pass

    def command(self, q: np.ndarray) -> None:
        self._last_q = self.calib.clip(np.asarray(q, dtype=float))
        self._send(MsgType.CMD, self.calib.to_us(self._last_q))

    def command_us(self, us: tuple[int, ...] | list[int]) -> None:
        """Raw pulse widths, bypassing calibration (used by the calibration tool)."""
        self._send(MsgType.CMD, us)

    def joints(self) -> np.ndarray:
        """Commanded angles as reported by the ESP32 (servos have no encoders)."""
        if self.telemetry is None:
            return self._last_q.copy()
        return self.calib.to_rad(self.telemetry.us)

    def connected(self, timeout: float = 1.0) -> bool:
        return self.telemetry is not None and time.monotonic() - self.telemetry_time < timeout

    def ping(self, timeout: float = 1.0) -> float | None:
        """Round-trip time in seconds, or None if the arm did not answer."""
        before = self.telemetry_time
        start = time.monotonic()
        self._send(MsgType.PING)
        while time.monotonic() - start < timeout:
            if self.telemetry_time > before:
                return self.telemetry_time - start
            time.sleep(0.001)
        return None

    def estop(self) -> None:
        self._send(MsgType.ESTOP)

    def resume(self) -> None:
        self._send(MsgType.RESUME)

    def close(self) -> None:
        self._running = False
        self.sock.close()


class MirrorBackend(Backend):
    """Drive the twin and the real arm with the same commands."""

    def __init__(self, sim: SimBackend, real: RealBackend):
        self.sim, self.real = sim, real

    def command(self, q: np.ndarray) -> None:
        self.sim.command(q)
        self.real.command(q)

    def step(self, dt: float) -> None:
        self.sim.step(dt)

    def joints(self) -> np.ndarray:
        return self.real.joints()

    def close(self) -> None:
        self.real.close()
