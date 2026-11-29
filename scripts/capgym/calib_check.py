"""Self-calibration check (no model calls): how well does the robot recover a moved camera's pose by itself?

Pass 1 (camera as installed): measures the gripper constant `tip_offset` (TCP -> centre of the lowest visible slab of
the fingertips) against the true pose. Pass 2 (camera moved, system not told): calibrates with that constant and
reports the pose error and the resulting error of points on the table, before and after calibration."""
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from dooms.config import deep_update, load_config                      # noqa: E402
from dooms.execution.runtime import Runtime                            # noqa: E402
from dooms.perception import self_calibration as sc                   # noqa: E402
from dooms.sim.capx_robosuite import CapxRobosuiteEnv, make_task       # noqa: E402


def make(task, perturb):
    spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"][task]
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]}})
    env = CapxRobosuiteEnv(spec["env_class"], make_task(task, spec["instruction"]), cfg, 10 ** 6, spec["privileged"],
                           perturb=perturb)
    return env, cfg


def table_err(T_est, T_true):
    """Where a table point seen through the camera lands with the estimated pose vs the truth (grid over the work area)."""
    errs = []
    for x in np.linspace(0.35, 0.75, 5):
        for y in np.linspace(-0.2, 0.2, 5):
            p = np.array([x, y, 0.04, 1.0])
            q = np.linalg.inv(T_true) @ p                 # the point in true camera coordinates (what the camera sees)
            errs.append(np.linalg.norm((T_est @ q)[:3] - p[:3]))
    return 1000 * float(np.mean(errs)), 1000 * float(np.max(errs))


def pose_err(T_est, T_true):
    dt = 1000 * np.linalg.norm(T_est[:3, 3] - T_true[:3, 3])
    da = np.degrees(Rotation.from_matrix(T_est[:3, :3].T @ T_true[:3, :3]).magnitude())
    return dt, da


task = sys.argv[1] if len(sys.argv) > 1 else "cube_stack"
env, cfg = make(task, "none")
env.reset(0)
rt = Runtime(env, cfg, env.q_home)
r0 = sc.calibrate(env, rt, lambda: env.render(hide_sites=True))
T_true0 = env._camera_pose()
# tip offset from pass 1: the slab centre seen (true pose) minus the TCP, averaged
print(f"pass 1 (as installed): rms {1000 * r0.rms:.1f} mm over {r0.n_points} views; pose err "
      f"{pose_err(r0.T_world_cam, T_true0)[0]:.1f} mm / {pose_err(r0.T_world_cam, T_true0)[1]:.2f} deg")
TIP_OFFSET = np.mean((r0.seen @ T_true0[:3, :3].T + T_true0[:3, 3]) - r0.known, axis=0)
print("tip offset (gripper constant):", np.round(TIP_OFFSET, 4))
env.close()

seeds = [int(s) for s in (sys.argv[2:] or ["0", "1", "2"])]
for seed in seeds:
    env, cfg = make(task, "camera_stale")
    env.reset(seed)
    rt = Runtime(env, cfg, env.q_home)
    T_true = env._camera_pose()
    before = table_err(env._T_believed, T_true)
    # tip offset measured in pass 1, expressed as the constant the fit absorbed: refit with it known
    offset = TIP_OFFSET
    res = sc.calibrate(env, rt, lambda: env.render(hide_sites=True), tip_offset=offset)
    after = table_err(res.T_world_cam, T_true)
    print(f"seed {seed}: stale pose -> table error mean {before[0]:.0f} mm (max {before[1]:.0f}); "
          f"self-calibrated ({res.n_points} views, rms {1000 * res.rms:.1f} mm) -> mean {after[0]:.1f} mm "
          f"(max {after[1]:.1f}); pose err {pose_err(res.T_world_cam, T_true)[0]:.1f} mm / "
          f"{pose_err(res.T_world_cam, T_true)[1]:.2f} deg; steps {env.steps}")
    env.close()
