import mujoco
import numpy as np
import pytest

from claw.backends import SimBackend
from claw.kinematics import Unreachable, fk, ik


# Working poses with the tool in front of the base axis and the elbow bent forward.
# (Reaching back over the top, or bending the elbow backwards, has an equivalent
# mirrored solution, which IK returns instead.)
@pytest.mark.parametrize("q", [(0, 0.1, 0.3), (0.5, 0.3, 1.2), (-1.0, 1.0, 1.9), (1.2, -0.2, 0.9)])
def test_ik_inverts_fk(q):
    q = np.array(q, dtype=float)
    np.testing.assert_allclose(ik(fk(q)), q, atol=1e-9)


def test_fk_matches_mujoco_model():
    sim = SimBackend(keyframe=None)
    rng = np.random.default_rng(0)
    for _ in range(20):
        q = rng.uniform([-1.3, -0.8, 0.0], [1.3, 1.4, 2.3])
        for name, value in zip(("base", "shoulder", "elbow"), q):
            sim.data.joint(name).qpos[0] = value
        mujoco.mj_forward(sim.model, sim.data)
        np.testing.assert_allclose(sim.tcp(), fk(q), atol=1e-6)


def test_unreachable():
    with pytest.raises(Unreachable):
        ik(np.array([1.0, 0.0, 0.1]))
