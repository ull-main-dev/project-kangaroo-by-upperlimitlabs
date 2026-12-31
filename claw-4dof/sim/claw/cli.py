"""`claw` command line: run the digital twin, drive the real arm, calibrate.

    claw run                       # sim only, drag the Control sliders in the viewer
    claw run --host claw.local     # sim + real arm mirrored over Wi-Fi
    claw run --demo                # scripted pick-and-place
    claw run --demo --no-viewer    # headless (CI, quick checks)
    claw ping --host claw.local
    claw estop --host claw.local
    claw calibrate --host claw.local
"""

from __future__ import annotations

import argparse
import os
import shutil
import sys
import time
from pathlib import Path

import numpy as np

CONTROL_DT = 0.02  # 50 Hz, also the Wi-Fi command rate


def _ensure_mjpython() -> None:
    """On macOS the MuJoCo viewer must run under `mjpython`; re-launch through it if needed."""
    if sys.platform != "darwin" or os.environ.get("CLAW_MJPYTHON"):
        return
    mjpython = shutil.which("mjpython") or str(Path(sys.executable).with_name("mjpython"))
    if not Path(mjpython).exists():
        sys.exit("mjpython not found; reinstall mujoco in this environment (uv sync).")
    os.environ["CLAW_MJPYTHON"] = "1"
    os.execv(mjpython, [mjpython, "-m", "claw.cli", *sys.argv[1:]])


def _status(sim, real) -> str:
    x, y, z = sim.tcp() * 1000
    line = f"tcp [{x:6.1f} {y:6.1f} {z:6.1f}] mm"
    if real is not None:
        t = real.telemetry
        if real.connected() and t is not None:
            flags = str(t.flags).replace("Flags.", "") if t.flags else "ok"
            line += f" | real: {flags} rssi {t.rssi} dBm us {t.us}"
        else:
            line += " | real: NO LINK"
    return line


def cmd_run(args) -> None:
    from claw.backends import MirrorBackend, RealBackend, SimBackend
    from claw.calib import Calibration
    from claw.demo import Trajectory, pick_and_place

    sim = SimBackend()
    real = None
    if args.host:
        calib = Calibration.load(args.calib)
        real = RealBackend(args.host, calib)
        sim.apply_limits(calib)  # sliders can't ask for more than the real arm allows
        real.resume()
    backend = MirrorBackend(sim, real) if real else sim
    traj = Trajectory(sim.data.ctrl.copy(), pick_and_place()) if args.demo else None

    def tick(t: float, ctrl: np.ndarray) -> None:
        q = traj(t) if traj else ctrl
        backend.command(q)
        backend.step(CONTROL_DT)

    try:
        if args.no_viewer:
            steps = int((traj.duration if traj else args.duration) / CONTROL_DT)
            for k in range(steps):
                start = time.perf_counter()
                tick(k * CONTROL_DT, sim.data.ctrl.copy())
                if real:  # pace real time only when hardware is listening
                    time.sleep(max(0.0, CONTROL_DT - (time.perf_counter() - start)))
            print(_status(sim, real))
            cube = sim.data.body("cube").xpos * 1000
            print(f"cube at [{cube[0]:.1f} {cube[1]:.1f} {cube[2]:.1f}] mm")
            return

        import mujoco.viewer

        with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
            t0 = time.perf_counter()
            last_print = 0.0
            while viewer.is_running():
                start = time.perf_counter()
                with viewer.lock():
                    tick(start - t0, sim.data.ctrl.copy())
                viewer.sync()
                if start - last_print > 0.5:
                    print("\r" + _status(sim, real).ljust(110), end="", flush=True)
                    last_print = start
                time.sleep(max(0.0, CONTROL_DT - (time.perf_counter() - start)))
            print()
    finally:
        backend.close()


def cmd_ping(args) -> None:
    from claw.backends import RealBackend

    with RealBackend(args.host) as real:
        for _ in range(args.count):
            rtt = real.ping()
            t = real.telemetry
            if rtt is None or t is None:
                print("timeout")
            else:
                print(f"{rtt * 1000:5.1f} ms  flags={t.flags!s}  us={t.us}  rssi={t.rssi} dBm  up={t.uptime_ms / 1000:.0f}s")
            time.sleep(0.5)


def cmd_estop(args) -> None:
    from claw.backends import RealBackend

    with RealBackend(args.host) as real:
        real.estop()
    print("ESTOP sent: servos released. Run `claw run --host ...` or calibrate to resume.")


def cmd_calibrate(args) -> None:
    from claw.calibrate import run

    run(args.host, args.calib, args.out)


def main(argv: list[str] | None = None) -> None:
    p = argparse.ArgumentParser(prog="claw", description="Upper Limit Labs DeskArm claw")
    sub = p.add_subparsers(dest="cmd", required=True)

    r = sub.add_parser("run", help="run the digital twin (optionally mirrored to the real arm)")
    r.add_argument("--host", help="real arm host or IP, e.g. claw.local or 192.168.4.1")
    r.add_argument("--calib", help="calibration YAML (default ./calib.yaml or packaged defaults)")
    r.add_argument("--demo", action="store_true", help="play the pick-and-place demo")
    r.add_argument("--no-viewer", action="store_true", help="run headless")
    r.add_argument("--duration", type=float, default=5.0, help="headless run time without --demo (s)")
    r.set_defaults(fn=cmd_run)

    for name, fn, help_ in [("ping", cmd_ping, "check the Wi-Fi link"), ("estop", cmd_estop, "release all servos")]:
        s = sub.add_parser(name, help=help_)
        s.add_argument("--host", default="claw.local")
        s.set_defaults(fn=fn)
        if name == "ping":
            s.add_argument("-c", "--count", type=int, default=5)

    c = sub.add_parser("calibrate", help="measure servo zero, scale, direction and limits")
    c.add_argument("--host", default="claw.local")
    c.add_argument("--calib", help="starting calibration YAML")
    c.add_argument("--out", default="calib.yaml", help="where to save (default ./calib.yaml)")
    c.set_defaults(fn=cmd_calibrate)

    args = p.parse_args(argv)
    if args.cmd == "run" and not args.no_viewer:
        _ensure_mjpython()
    args.fn(args)


if __name__ == "__main__":
    main()
