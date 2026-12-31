"""RealBackend against a fake ESP32 on localhost, so the Wi-Fi path is tested without hardware."""

import socket
import threading
import time

import numpy as np

from claw import JOINTS
from claw.backends import RealBackend
from claw.calib import Calibration
from claw.protocol import COMMAND_SIZE, Flags, MsgType, Telemetry, pack_telemetry, unpack_command


class FakeArm(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.1)
        self.port = self.sock.getsockname()[1]
        self.us = (1500, 1500, 1500, 1500)
        self.received = []
        self.running = True

    def run(self):
        while self.running:
            try:
                data, peer = self.sock.recvfrom(64)
            except TimeoutError:
                continue
            if len(data) != COMMAND_SIZE:
                continue
            msg_type, seq, us = unpack_command(data)
            self.received.append(msg_type)
            if msg_type == MsgType.CMD:
                self.us = us
            t = Telemetry(seq=seq, us=self.us, flags=Flags(0), rssi=-50, uptime_ms=1000)
            self.sock.sendto(pack_telemetry(t), peer)


def test_command_and_telemetry_over_udp():
    arm = FakeArm()
    arm.start()
    calib = Calibration.load()
    real = RealBackend("127.0.0.1", calib, port=arm.port)
    try:
        assert real.ping() is not None
        q = np.array([0.3, 0.5, 0.6, 0.2])
        real.command(q)
        deadline = time.monotonic() + 1.0
        while arm.us == (1500,) * 4 and time.monotonic() < deadline:
            time.sleep(0.01)
        assert arm.us == calib.to_us(q)
        time.sleep(0.05)
        np.testing.assert_allclose(real.joints(), q, atol=0.002)
        assert real.connected()
    finally:
        real.close()
        arm.running = False


def test_calibration_clamps_unsafe_targets():
    calib = Calibration.load()
    us = calib.to_us(np.array([10.0, -10.0, 10.0, 10.0]))
    q = calib.to_rad(us)
    np.testing.assert_allclose(q, [calib.joints[n].max_rad if v > 0 else calib.joints[n].min_rad for n, v in zip(JOINTS, [10, -10, 10, 10])], atol=0.002)
