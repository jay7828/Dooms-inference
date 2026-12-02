"""CaP-Gym's two-arm robosuite tasks (CaP-X, unmodified): two Pandas facing each other across the table.

One `step()` moves both arms. Everything is expressed in ARM 0's frame (origin under its base at table height, x toward
arm 1): that is also the frame CaP-X's own two-arm API uses. The environment itself behaves as arm 0 for code that knows
only one arm; `arms[i]` is the view of one arm (state, kinematics, targets, gripper).
"""
from __future__ import annotations

import mujoco
import numpy as np

from ..robots import FRANKA_TWO_ARM
from .base import RobotInterface, RobotState
from .capx_robosuite import (WIDTH_TOL, CapxRobosuiteEnv, EpisodeOver, StepBudgetExhausted)

# Where the arms wait while the camera looks: folded back over their own base, out of the view of the table.
LOOK_Q = np.array([0.0, -1.2, 0.0, -2.75, 0.0, 1.75, 0.785])


# Working posture: hand pointing down, fingers opening sideways (across the line between the two arms).
WORK_Q = np.array([0.0, 0.0, 0.0, -1.9, 0.0, 1.9, 0.785])


class ArmView(RobotInterface):
    """One of the two arms."""

    n_joints = 7
    force_sensor = True

    def __init__(self, env: "CapxTwoArmEnv", i: int):
        self.env, self.i, self.max_width = env, i, env.max_width
        self._width_cmd = self.max_width
        self._target: np.ndarray | None = None
        self.q_posture = WORK_Q.copy()
        self.q_home = LOOK_Q.copy()

    def bind(self) -> None:
        m, i = self.env.m, self.i
        jid = [m.joint(f"robot{i}_joint{k}").id for k in range(1, 8)]
        self._qadr = np.array([m.jnt_qposadr[j] for j in jid])
        self._dadr = np.array([m.jnt_dofadr[j] for j in jid])
        self._lo, self._hi = m.jnt_range[jid, 0].copy(), m.jnt_range[jid, 1].copy()
        self._fq = [m.jnt_qposadr[m.joint(f"gripper{i}_right_finger_joint{k}").id] for k in (1, 2)]
        self._hand = m.body(f"robot{i}_right_hand").id
        self._grip = m.site(f"gripper{i}_right_grip_site").id
        self._ft = m.site(f"gripper{i}_right_ft_frame").id
        self._is_gripper = np.array([m.body(b).name.startswith(f"gripper{i}_") for b in range(m.nbody)])

    def width(self) -> float:
        return float(self.env.d.qpos[self._fq[0]] - self.env.d.qpos[self._fq[1]])

    def _contact_wrench(self) -> np.ndarray:
        m, d = self.env.m, self.env.d
        f6, F, T, p_ft = np.zeros(6), np.zeros(3), np.zeros(3), d.site_xpos[self._ft]
        for k in range(d.ncon):
            c = d.contact[k]
            g1, g2 = self._is_gripper[m.geom_bodyid[c.geom1]], self._is_gripper[m.geom_bodyid[c.geom2]]
            if g1 == g2:
                continue
            mujoco.mj_contactForce(m, d, k, f6)
            f = c.frame.reshape(3, 3).T @ f6[:3]
            f = f if g2 else -f
            F += f
            T += np.cross(c.pos - p_ft, f)
        return np.concatenate([F, T])

    def state(self) -> RobotState:
        e, d = self.env, self.env.d
        w = self._contact_wrench()
        return RobotState(q=d.qpos[self._qadr].copy(), dq=d.qvel[self._dadr].copy(),
                          tcp_pos=e.to_frame(d.site_xpos[self._grip]),
                          tcp_rot=e.rot_to_frame(d.xmat[self._hand].reshape(3, 3)), gripper_width=self.width(),
                          wrench=np.concatenate([e.R.T @ w[:3], e.R.T @ w[3:]]), t=e.steps * e.control_dt)

    def jacobian(self, point: np.ndarray):
        e = self.env
        jp, jr = np.zeros((3, e.m.nv)), np.zeros((3, e.m.nv))
        mujoco.mj_jac(e.m, e.d, jp, jr, e.R @ np.asarray(point, dtype=float) + e.o, self._hand)
        return e.R.T @ jp[:, self._dadr], e.R.T @ jr[:, self._dadr]

    def joint_limits(self):
        return self._lo, self._hi

    def set_joint_targets(self, q: np.ndarray) -> None:
        self._target = np.clip(np.asarray(q, dtype=float), self._lo, self._hi)

    def set_gripper(self, width: float) -> None:
        self._width_cmd = float(np.clip(width, 0.0, self.max_width))

    def action(self) -> np.ndarray:
        q = self._target if self._target is not None else self.env.d.qpos[self._qadr]
        w = self.width()
        g = 1.0 if w > self._width_cmd + WIDTH_TOL else -1.0 if w < self._width_cmd - WIDTH_TOL and self._width_cmd > 0 else 0.0
        return np.concatenate([q, [g]])

    def step(self) -> None:
        self.env.step()


class CapxTwoArmEnv(CapxRobosuiteEnv):
    # ------------------------------------------------ set-up
    def __init__(self, env_class, task, *a, **k):
        super().__init__(env_class, task, *a, **k)
        self.task = task.model_copy(update={"scene_context": (
            f"Two arms. Arm 0's base is at x=0, y=0; arm 1's base is at x={self.base1[0]:.2f}, y={self.base1[1]:.2f}, facing arm 0 "
            "(both mounted about 0.11 m above the table). x points from arm 0 to arm 1, z up, table top at z=0. "
            f"Heights given in the instruction are measured from arm 0's base: add {self.base1[2]:.2f} m to get z here. "
            "Each gripper opens to at most 8.0 cm.")})

    def _bind(self) -> None:
        super()._bind()
        if not hasattr(self, "arms"):
            self.profile = FRANKA_TWO_ARM
            self.dims, self.max_width = self.profile.dims, self.profile.max_width
            self.arms = [ArmView(self, 0), ArmView(self, 1)]
        for a in self.arms:
            a.bind()
        # the hands' base positions in arm 0's frame (the agents are told where arm 1 stands)
        self.base1 = self.to_frame(self.d.xpos[self.m.body("robot1_base").id])

    def reset(self, seed: int) -> None:
        super().reset(seed)
        for a in self.arms:
            a._target, a._width_cmd = None, a.max_width
        self.q_home = self.arms[0].q_home

    # ------------------------------------------------ RobotInterface: the environment behaves as arm 0
    def state(self) -> RobotState:
        return self.arms[0].state()

    def jacobian(self, point):
        return self.arms[0].jacobian(point)

    def set_joint_targets(self, q) -> None:
        self.arms[0].set_joint_targets(q)

    def set_gripper(self, width: float) -> None:
        self.arms[0].set_gripper(width)

    def step(self) -> None:
        if self.steps >= self.max_steps:
            raise StepBudgetExhausted(f"CaP-X step budget of {self.max_steps} steps used up")
        rs = self.capx.robosuite_env
        if rs.done:
            raise EpisodeOver("the environment ended the episode")
        rs.step(np.concatenate([a.action() for a in self.arms]), skip_render_images=True)
        if self.record and self.steps % 4 == 0:
            r = self._renderer(320, 320)
            r.update_scene(self.d, camera=self.camera_name)
            self.frames.append(r.render().copy())
