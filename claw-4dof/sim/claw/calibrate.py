"""Interactive per-joint calibration of the real arm over Wi-Fi."""

from __future__ import annotations

import math
from pathlib import Path

from claw import JOINTS
from claw.backends import RealBackend
from claw.calib import Calibration

HELP = """\
  +  / -      jog +10 us / -10 us        ++ / --   jog +50 / -50 us
  <number>    go to that pulse width (e.g. 1450)
  z           this is the ZERO pose for the joint (see calib.yaml header)
  a <deg>     the ARM JOINT is now <deg> degrees from zero (measure the link,
              not the servo: shoulder/elbow are geared) -> sets scale + direction
  lo / hi     this is the joint's safe lower / upper limit
  n           next joint        q   save and quit
"""


def run(host: str, calib_path: str | None, out: str) -> None:
    calib = Calibration.load(calib_path)
    real = RealBackend(host, calib)
    if real.ping() is None:
        print(f"No answer from {host}. Is the arm powered and on the same network?")
        return
    real.resume()

    # Work directly in microseconds so limits from an old calibration don't get in the way.
    us = [round(calib.joints[n].center_us) for n in JOINTS]

    def send() -> None:
        real.command_us(us)

    print(HELP)
    send()
    quit_early = False
    for i, name in enumerate(JOINTS):
        if quit_early:
            break
        j = calib.joints[name]
        print(f"\n== {name} (channel {i}) ==  now {us[i]} us")
        while True:
            cmd = input(f"{name} [{us[i]} us]> ").strip()
            steps = {"+": 10, "-": -10, "++": 50, "--": -50}
            if cmd in steps:
                us[i] += steps[cmd]
            elif cmd.isdigit():
                us[i] = int(cmd)
            elif cmd == "z":
                j.center_us = us[i]
                print(f"  zero = {us[i]} us")
            elif cmd.startswith("a "):
                try:
                    deg = float(cmd.split()[1])
                except ValueError:
                    print("  usage: a <degrees>, e.g. a 90")
                    continue
                if deg == 0 or us[i] == j.center_us:
                    print("  move away from zero first, and give a non-zero angle")
                    continue
                per_rad = (us[i] - j.center_us) / math.radians(deg)
                j.direction = 1 if per_rad > 0 else -1
                j.us_per_rad = abs(per_rad)
                print(f"  direction {j.direction}, {j.us_per_rad:.1f} us/rad")
            elif cmd in ("lo", "hi"):
                q = round(j.to_rad(us[i]), 3)
                if cmd == "lo":
                    j.min_rad = q
                else:
                    j.max_rad = q
                print(f"  {cmd} limit = {q} rad")
            elif cmd == "n":
                break
            elif cmd == "q":
                quit_early = True
                break
            else:
                print(HELP)
                continue
            send()

    for j in calib.joints.values():
        if j.min_rad > j.max_rad:  # recorded before a direction flip
            j.min_rad, j.max_rad = j.max_rad, j.min_rad
    calib.save(out)
    print(f"Saved {Path(out).resolve()}")
    real.close()
