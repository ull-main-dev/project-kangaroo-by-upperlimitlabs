"""Upper Limit Labs DeskArm claw: digital twin and Wi-Fi control."""

from pathlib import Path

JOINTS = ("base", "shoulder", "elbow", "gripper")
MODEL_PATH = Path(__file__).parent / "model" / "claw.xml"
DEFAULT_CALIB_PATH = Path(__file__).parent / "calib.yaml"
