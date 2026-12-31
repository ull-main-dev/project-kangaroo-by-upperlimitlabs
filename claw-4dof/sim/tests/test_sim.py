import numpy as np

from claw import JOINTS
from claw.backends import SimBackend
from claw.demo import Trajectory, pick_and_place


def test_model_has_one_actuator_per_joint():
    sim = SimBackend()
    assert [sim.model.actuator(i).name for i in range(sim.model.nu)] == list(JOINTS)


def test_tracks_position_targets():
    sim = SimBackend()
    target = np.array([0.6, 0.4, 1.0, 0.3])
    sim.command(target)
    sim.step(2.0)
    np.testing.assert_allclose(sim.joints(), target, atol=0.05)


def test_commands_are_clamped_to_joint_limits():
    sim = SimBackend()
    sim.command(np.array([9.0, -9.0, 9.0, 9.0]))
    assert np.all(sim.data.ctrl <= sim.model.actuator_ctrlrange[:, 1])
    assert np.all(sim.data.ctrl >= sim.model.actuator_ctrlrange[:, 0])


def test_apply_limits_restricts_twin_to_calibration():
    from claw.calib import Calibration

    sim = SimBackend()
    calib = Calibration.load()
    sim.apply_limits(calib)
    sim.command(np.array([9.0, 9.0, 9.0, 9.0]))
    assert sim.data.ctrl[1] == calib.joints["shoulder"].max_rad


def test_jaws_move_together():
    sim = SimBackend()
    sim.command(np.array([0, 0.2, 1.4, 0.5]))
    sim.step(1.0)
    jl, jr = sim.data.joint("jaw_l").qpos[0], sim.data.joint("jaw_r").qpos[0]
    assert abs(jl - jr) < 0.01


def test_pick_and_place_moves_the_cube():
    sim = SimBackend()
    start = sim.data.body("cube").xpos.copy()
    traj = Trajectory(sim.data.ctrl.copy(), pick_and_place())
    dt, t, max_z = 0.02, 0.0, 0.0
    while t < traj.duration + 1.0:
        sim.command(traj(t))
        sim.step(dt)
        max_z = max(max_z, sim.data.body("cube").xpos[2])
        t += dt
    end = sim.data.body("cube").xpos
    assert max_z > 0.05, "cube was never lifted"
    assert np.linalg.norm(end[:2] - np.array([0.05, 0.15])) < 0.03, f"cube ended at {end}"
    assert np.linalg.norm(end[:2] - start[:2]) > 0.1
