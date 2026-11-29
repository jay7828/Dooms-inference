import numpy as np
from scipy.spatial.transform import Rotation

from dooms.perception.self_calibration import kabsch


def test_kabsch_recovers_pose():
    rng = np.random.default_rng(0)
    R = Rotation.from_euler("xyz", [20, -35, 110], degrees=True).as_matrix()
    t = np.array([0.3, -0.2, 1.1])
    src = rng.uniform(-0.3, 0.3, (12, 3))
    T = kabsch(src, src @ R.T + t + rng.normal(0, 1e-4, (12, 3)))
    assert np.allclose(T[:3, :3], R, atol=2e-3)
    assert np.allclose(T[:3, 3], t, atol=2e-3)
    assert np.isclose(np.linalg.det(T[:3, :3]), 1.0)
