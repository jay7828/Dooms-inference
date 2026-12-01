"""CaP-Gym robosuite tasks (CaP-X, unmodified) as a Dooms `SimEnv` + `RobotInterface`.

CaP-X builds the scene, seeds it, steps robosuite's joint-position controller and judges success
(`task_completed()`); this adapter only translates between that and the Dooms runtime:

* Frame. robosuite's world has the table top at z~0.8 m and the robot base at x=-0.56. Dooms' agents and controllers
  assume the base at the origin and the table top at z=0, so every pose, Jacobian and camera handed to Dooms is
  expressed in a frame with its origin under the base at table height (axes = the base's axes).
* Control. One `step()` is one robosuite step (control_freq, 20 Hz). Joint targets go to CaP-X's absolute
  joint-position controller. robosuite's Panda gripper only takes open / close / hold, so a commanded opening width is
  tracked by choosing that direction each step.
* Budget. CaP-X gives each task `max_steps` robosuite steps (robosuite's horizon), counted on robosuite's own clock.
  Stepping past it raises `StepBudgetExhausted`; the episode is then judged as it stands.
* Cameras. Only the camera the CaP-X task itself provides (`render_camera_names[0]`). There is no wrist camera.
* Wrist force. robosuite's own F/T sensor does not register contacts in this model, so the wrench is computed as an
  ideal F/T sensor would see it: the sum of contact forces between the gripper (and what it holds) and the world.

Ground truth (object poses) is never exposed unless `dev_ground_truth=True`, which exists only to test the adapter
with the scripted reference planner; benchmark runs must not set it.
"""
from __future__ import annotations

import importlib
import os
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

from ..perception.camera import CameraParams, RGBDObservation
from ..robots import FRANKA, FRANKA_WIPER
from ..task import TaskSpec
from .base import RobotInterface, RobotState, SimEnv

os.environ.setdefault("MUJOCO_GL", "cgl" if sys.platform == "darwin" else "egl")
import mujoco  # noqa: E402  (after MUJOCO_GL)

ROOT = Path(__file__).resolve().parents[3]
CAPX_ROOT = Path(os.environ.get("DOOMS_CAPX_ROOT", ROOT / "external" / "cap-x"))

ARM_JOINTS = [f"robot0_joint{i}" for i in range(1, 8)]
FINGER_JOINTS = ("gripper0_right_finger_joint1", "gripper0_right_finger_joint2")
HAND_BODY = "robot0_right_hand"
GRIP_SITE = "gripper0_right_grip_site"
FT_SITE = "gripper0_right_ft_frame"
WIDTH_TOL = 0.002                       # gripper width tracking dead band (m)
# Posture reference for reaches: the standard Franka ready pose (Dooms' own Panda keyframe), for every task. Home stays
# CaP-X's start pose (chosen to keep the arm out of the task camera's view), but some tasks start folded up (nut
# assembly: q2=-1.59, q4=-2.65) and pulling the arm's redundancy toward that pose stalls reaches.
READY_Q = np.array([0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853])

# The robosuite Panda: same arm and gripper as Dooms' Franka profile, no scene vocabulary of its own.
CAPX_FRANKA = replace(FRANKA, scenes=(), pipeline={"wrist_refine": False})

# Generic scene description, identical for every task (no per-task hints).
CAPX_WIPER = replace(FRANKA_WIPER, scenes=(), pipeline={"wrist_refine": False})
SCENE_CONTEXT_TOOL = ("Robot base is at x=0, y=0, x forward, z up, table top at z=0. A sponge is already attached to the "
                      "end-effector (12 cm x 5 cm); there is no gripper.")
SCENE_CONTEXT = ("Robot base is at x=0, y=0 (mounted about 0.11 m above the table), x forward, z up, table top at z=0. "
                 "The parallel gripper opens to at most 8.0 cm.")

# dev_ground_truth only: Dooms keypoint name -> robosuite body (first one present in the scene is used)
DEV_OBJECTS = {"cube_red": ("cube_main", "cubeA_main"), "cube_green": ("cubeB_main",)}
# dev_ground_truth only: named reference points -> (site or body giving the position, body giving the axis, +z offset)
DEV_POINTS = {"nut_handle_top": ("SquareNut_handle_site", "SquareNut_main", 0.01),
              "nut_hole_center": ("SquareNut_center_site", "SquareNut_main", 0.0),
              "peg_top": ("peg1", "peg1", 0.10)}


# camera_stale: the camera is moved exactly as in "camera" but the system is NOT told (it keeps using the old pose),
# like a bumped camera nobody recalibrated. All others report the true camera pose.
# Gripper constant for self-calibration: robot-frame offset from the TCP to the centre of the closed fingertips' lowest
# visible slab. Measured once with the camera as installed (scripts/capgym/calib_check.py, pass 1).
TIP_OFFSET = np.array([0.0089, 0.0, 0.0032])
PERTURBATIONS = ("none", "camera", "lighting", "table", "all", "camera_stale", "all_stale")


class StepBudgetExhausted(RuntimeError):
    """The task's CaP-X step budget (robosuite horizon) is used up."""


class EpisodeOver(RuntimeError):
    """robosuite ended the episode before the step budget (solved, or a joint limit / arm collision in the wipe task)."""


def make_task(name: str, instruction: str, keypoints: dict[str, str] | None = None) -> TaskSpec:
    """A Dooms task for a CaP-Gym task: the official instruction, no objects or predicates (CaP-X judges success)."""
    return TaskSpec(name=name, instruction=instruction, objects=[], keypoints=keypoints or {},
                    scene_context=SCENE_CONTEXT, success=[])


def make_env(env_class: str, *a, **k) -> "CapxRobosuiteEnv":
    """The adapter for a CaP-X environment class (one arm or two)."""
    if env_class.rsplit(".", 1)[1] in ("RobosuiteTwoArmLiftEnv", "RobosuiteHandoverEnv"):
        from .capx_two_arm import CapxTwoArmEnv
        return CapxTwoArmEnv(env_class, *a, **k)
    return CapxRobosuiteEnv(env_class, *a, **k)


def make_pipeline(env, *a, **k):
    if env.profile.arms == 2:
        from ..pipeline_two_arm import TwoArmPipeline
        return TwoArmPipeline(env, *a, **k)
    from ..pipeline import Pipeline
    return Pipeline(env, *a, **k)


class CapxRobosuiteEnv(SimEnv, RobotInterface):
    def __init__(self, env_class: str, task: TaskSpec, cfg: dict, max_steps: int, privileged: bool = False,
                 dev_ground_truth: bool = False, perturb: str = "none"):
        mod, cls = env_class.rsplit(".", 1)
        cwd = os.getcwd()
        os.chdir(CAPX_ROOT)                  # CaP-X resolves its controller configs relative to its checkout
        try:
            Env = getattr(importlib.import_module(mod), cls)
            self.capx = Env(max_steps=max_steps, privileged=privileged, enable_render=True)
        finally:
            os.chdir(cwd)
        self.max_steps = max_steps
        self.task, self.cfg = task, cfg
        self.profile = CAPX_FRANKA
        if mujoco.mj_name2id(self.capx.robosuite_env.sim.model._model, mujoco.mjtObj.mjOBJ_JOINT, FINGER_JOINTS[0]) < 0:
            self.profile, self.tool_size = CAPX_WIPER, CAPX_WIPER.tool
            self.task = task = task.model_copy(update={"scene_context": SCENE_CONTEXT_TOOL})
        self.dims = self.profile.dims
        self.max_width = self.profile.max_width
        self.force_sensor = True
        self.n_joints = 7
        self.dev_ground_truth = dev_ground_truth
        if perturb not in PERTURBATIONS:
            raise ValueError(f"perturb must be one of {sorted(PERTURBATIONS)}")
        self.perturb = perturb
        self.camera_pose_override: np.ndarray | None = None   # set by self-calibration (adapter frame, 4x4)
        self._T_believed: np.ndarray | None = None              # camera_stale: the pose before the camera moved
        self.ground_truth_env = None          # Pipeline: no Dooms-side grading; CaP-X's task_completed() is the judge
        self.camera_name = self.capx.render_camera_names[0]
        self.width = self.height = 512                                 # CaP-X's render size
        self.record = False
        self.frames: list[np.ndarray] = []
        self.push_hint: dict = {}
        self._renderers: dict[tuple, mujoco.Renderer] = {}
        self._width_cmd = self.max_width
        self.initial_qpos: np.ndarray | None = None
        self._bind()

    # ---------------------------------------------------------------- model handles (robosuite rebuilds the model on reset)
    def _bind(self) -> None:
        rs = self.capx.robosuite_env
        self.m, self.d = rs.sim.model._model, rs.sim.data._data
        m = self.m
        jid = [m.joint(n).id for n in ARM_JOINTS]
        self._qadr = np.array([m.jnt_qposadr[j] for j in jid])
        self._dadr = np.array([m.jnt_dofadr[j] for j in jid])
        self._lo, self._hi = m.jnt_range[jid, 0].copy(), m.jnt_range[jid, 1].copy()
        # a robot may carry a fixed tool (a wiping sponge) instead of a gripper: it has no finger joints
        self.has_gripper = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, FINGER_JOINTS[0]) >= 0
        self._fq = [m.jnt_qposadr[m.joint(n).id] for n in FINGER_JOINTS] if self.has_gripper else []
        self._hand = m.body(HAND_BODY).id
        self._grip = m.site(GRIP_SITE).id
        self._ft = m.site(FT_SITE).id
        self._is_gripper = np.array([m.body(i).name.startswith("gripper0_") for i in range(m.nbody)])
        base = self.d.xpos[m.body("robot0_base").id]
        table_z = float(getattr(rs, "table_offset", (0, 0, base[2]))[2])
        self.R = self.d.xmat[m.body("robot0_base").id].reshape(3, 3).copy()   # frame axes in world
        self.o = np.array([base[0], base[1], table_z])                          # frame origin in world
        self.control_dt = 1.0 / float(rs.control_freq)
        for r in self._renderers.values():
            r.close()
        self._renderers.clear()

    def _apply_perturbation(self) -> None:
        """Environment change for robustness tests (visual only: the physics, the scene layout and CaP-X's success
        check are untouched). Re-applied after every reset because robosuite rebuilds the model."""
        m = self.m
        kinds = {"all": ("camera", "lighting", "table"), "camera_stale": ("camera",),
                 "all_stale": ("camera", "lighting", "table")}.get(self.perturb, (self.perturb,))
        self._T_believed = self._camera_pose() if self.perturb.endswith("_stale") else None
        if "camera" in kinds:                    # moved and turned task camera
            cid = m.camera(self.camera_name).id
            m.cam_pos[cid] += np.array([0.05, 0.06, -0.04])
            q, turn = np.zeros(4), np.zeros(4)
            mujoco.mju_axisAngle2Quat(turn, np.array([0.0, 1.0, 0.0]), np.deg2rad(6.0))
            mujoco.mju_mulQuat(q, m.cam_quat[cid].copy(), turn)
            m.cam_quat[cid] = q
        if "lighting" in kinds:                  # dim light from the side
            m.light_diffuse[:] *= 0.45
            m.light_pos[:] = np.array([0.6, -1.6, 1.0])
            m.vis.headlight.diffuse[:] = 0.15
        if "table" in kinds:                     # dark brown table top instead of white
            for g in range(m.ngeom):
                if m.geom(g).name == "table_visual":
                    if m.geom_matid[g] >= 0:
                        m.mat_rgba[m.geom_matid[g]] = np.array([0.45, 0.32, 0.22, 1.0])
                    m.geom_rgba[g] = np.array([0.45, 0.32, 0.22, 1.0])
        if kinds != ("none",):
            mujoco.mj_forward(m, self.d)

    def _camera_pose(self) -> np.ndarray:
        """The camera's true pose in the adapter frame (4x4, MuJoCo camera axes)."""
        mujoco.mj_forward(self.m, self.d)
        cid = self.m.camera(self.camera_name).id
        T = np.eye(4)
        T[:3, :3] = self.rot_to_frame(self.d.cam_xmat[cid].reshape(3, 3))
        T[:3, 3] = self.to_frame(self.d.cam_xpos[cid])
        return T

    def self_calibrate(self, seed: int = 10 ** 6):
        """Re-measure the camera pose with the robot's own motion (perception/self_calibration.py) and use it from now
        on. Done once, before the episodes (like recalibrating after a camera was bumped); the next reset clears the
        step counter, so it costs no episode any of its step budget."""
        from ..execution.runtime import Runtime
        from ..perception.self_calibration import calibrate
        self.reset(seed)
        res = calibrate(self, Runtime(self, self.cfg, self.q_home), lambda: self.render(hide_sites=True),
                        tip_offset=TIP_OFFSET)
        self.camera_pose_override = res.T_world_cam
        return res

    def to_frame(self, p_world: np.ndarray) -> np.ndarray:
        return self.R.T @ (np.asarray(p_world, dtype=float) - self.o)

    def rot_to_frame(self, R_world: np.ndarray) -> np.ndarray:
        return self.R.T @ R_world

    # ---------------------------------------------------------------- SimEnv
    def reset(self, seed: int) -> None:
        cwd = os.getcwd()
        os.chdir(CAPX_ROOT)
        try:
            self.capx.reset(seed=seed)
        finally:
            os.chdir(cwd)
        self._bind()
        self._apply_perturbation()
        # CaP-X's own reset may already spend control steps (nut assembly settles for 100); they count against the
        # budget for every agent alike. Anything beyond that would mean the clock is not per episode.
        self.steps_at_reset = self.steps
        if self.steps_at_reset > 300:
            raise RuntimeError(f"CaP-X reset left robosuite's clock at {self.steps_at_reset} steps")
        self.capx._set_gripper(1.0)
        self._width_cmd = self.max_width
        self.q_home = self.d.qpos[self._qadr].copy()     # CaP-X's start pose: keeps the arm out of its camera's view
        # ... but reaches are shaped toward the ready pose (a tool-only robot starts at a working posture already)
        self.q_posture = READY_Q.copy() if self.has_gripper else self.q_home.copy()
        self.initial_qpos = self.d.qpos.copy()
        self.frames.clear()
        self.push_hint = {}

    def _renderer(self, w: int, h: int) -> mujoco.Renderer:
        if (w, h) not in self._renderers:
            self._renderers[(w, h)] = mujoco.Renderer(self.m, height=h, width=w)
        return self._renderers[(w, h)]

    def render(self, camera: str = "scene", hide_sites: bool = False) -> RGBDObservation:
        """hide_sites: leave out MuJoCo's site visuals (robosuite draws a debug guide line from the gripper down to the
        table, which a real camera would not see). Used by self-calibration only; the agents get the normal image."""
        if camera != "scene":
            raise ValueError(f"CaP-Gym tasks provide one camera ({self.camera_name}); '{camera}' is not available")
        w, h = self.width, self.height
        r = self._renderer(w, h)
        opt = mujoco.MjvOption()
        if hide_sites:
            opt.sitegroup[:] = 0
        r.update_scene(self.d, camera=self.camera_name, scene_option=opt)
        rgb = r.render().copy()
        r.enable_depth_rendering()
        r.update_scene(self.d, camera=self.camera_name, scene_option=opt)
        depth = r.render().copy().astype(np.float32)
        r.disable_depth_rendering()
        depth[depth >= 0.99 * self.m.vis.map.zfar * self.m.stat.extent] = 0.0
        cid = self.m.camera(self.camera_name).id
        T = (self.camera_pose_override if self.camera_pose_override is not None
             else self._T_believed if self._T_believed is not None else self._camera_pose())
        cam = CameraParams.from_fovy("scene", w, h, float(self.m.cam_fovy[cid]), T)
        return RGBDObservation(rgb=rgb, depth=depth, camera=cam, t=self.state().t)

    # ---------------------------------------------------------------- RobotInterface
    def _gripper_width(self) -> float:
        return float(self.d.qpos[self._fq[0]] - self.d.qpos[self._fq[1]]) if self.has_gripper else 0.0

    def _contact_wrench(self) -> np.ndarray:
        """Wrist wrench as an ideal F/T sensor would see it: the sum of all contact forces between the gripper and
        everything else (a held object's contacts with the fingers included), world frame, torque about the F/T site.

        robosuite's own `gripper0_right_force_ee` sensor does not register contacts in this model (pressing the
        fingers on the table with ~400 N leaves it unchanged), so it cannot be used for guarded moves."""
        m, d = self.m, self.d
        f6 = np.zeros(6)
        F, T = np.zeros(3), np.zeros(3)
        p_ft = d.site_xpos[self._ft]
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = self._is_gripper[m.geom_bodyid[c.geom1]], self._is_gripper[m.geom_bodyid[c.geom2]]
            if g1 == g2:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            f_world = c.frame.reshape(3, 3).T @ f6[:3]          # force geom1 exerts on geom2
            f_on_gripper = f_world if g2 else -f_world
            F += f_on_gripper
            T += np.cross(c.pos - p_ft, f_on_gripper)
        return np.concatenate([F, T])

    def state(self) -> RobotState:
        d = self.d
        w = self._contact_wrench()
        wrench = np.concatenate([self.R.T @ w[:3], self.R.T @ w[3:]])
        return RobotState(q=d.qpos[self._qadr].copy(), dq=d.qvel[self._dadr].copy(),
                          tcp_pos=self.to_frame(d.site_xpos[self._grip]),
                          tcp_rot=self.rot_to_frame(d.xmat[self._hand].reshape(3, 3)),   # z out of the gripper, y = finger axis
                          gripper_width=self._gripper_width(), wrench=wrench,
                          t=self.steps * self.control_dt)

    def jacobian(self, point: np.ndarray):
        jp = np.zeros((3, self.m.nv))
        jr = np.zeros((3, self.m.nv))
        p_world = self.R @ np.asarray(point, dtype=float) + self.o
        mujoco.mj_jac(self.m, self.d, jp, jr, p_world, self._hand)
        return self.R.T @ jp[:, self._dadr], self.R.T @ jr[:, self._dadr]

    def joint_limits(self):
        return self._lo, self._hi

    def set_joint_targets(self, q: np.ndarray) -> None:
        self.capx._current_joints = np.clip(np.asarray(q, dtype=float), self._lo, self._hi)

    def set_gripper(self, width: float) -> None:
        self._width_cmd = float(np.clip(width, 0.0, self.max_width))

    def step(self) -> None:
        if self.steps >= self.max_steps:
            raise StepBudgetExhausted(f"CaP-X step budget of {self.max_steps} steps used up")
        if self.capx.robosuite_env.done:      # robosuite ended the episode itself (success, joint limit, arm collision)
            raise EpisodeOver("the environment ended the episode")
        w = self._gripper_width()
        if w > self._width_cmd + WIDTH_TOL:
            self.capx._set_gripper(0.0)      # close
        elif w < self._width_cmd - WIDTH_TOL and self._width_cmd > 0.0:
            self.capx._set_gripper(1.0)      # open
        else:
            self.capx._set_gripper(0.5)      # robosuite: action 0 = hold the current finger target
        self.capx._step_once()
        if self.record and self.steps % 2 == 0:
            r = self._renderer(320, 320)
            r.update_scene(self.d, camera=self.camera_name)
            self.frames.append(r.render().copy())

    @property
    def steps(self) -> int:
        """Control steps this episode on robosuite's own clock (its horizon = CaP-X max_steps; episode length =
        max_steps / control_freq). CaP-X's `_sim_step_count` is not used: the nut-assembly env adds 2 per step."""
        return int(self.capx.robosuite_env.timestep)

    def task_completed(self) -> bool:
        """CaP-X's own success check."""
        return bool(self.capx.task_completed())

    def close(self) -> None:
        for r in self._renderers.values():
            r.close()
        self._renderers.clear()

    # ---------------------------------------------------------------- dev_ground_truth only (adapter tests)
    def _dev_body(self, obj: str) -> int:
        if not self.dev_ground_truth:
            raise RuntimeError("ground truth is disabled for benchmark runs")
        for b in DEV_OBJECTS.get(obj, ()):
            if mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, b) >= 0:
                return self.m.body(b).id
        raise KeyError(obj)

    def _dev_point(self, name: str):
        """dev_ground_truth only: (position, axis) of nut-assembly reference points, or None."""
        if not self.dev_ground_truth or name not in DEV_POINTS:
            return None
        ref, body, dz = DEV_POINTS[name]
        if mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, body) < 0:
            return None
        if mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, ref) >= 0:
            p = self.d.site_xpos[self.m.site(ref).id]
        else:
            p = self.d.xpos[self.m.body(ref).id]
        axis = self.R.T @ self.d.xmat[self.m.body(body).id].reshape(3, 3)[:, 0]
        return self.to_frame(p + np.array([0.0, 0.0, dz])), axis

    def has_keypoint(self, name: str) -> bool:
        if self._dev_point(name) is not None:
            return True
        if not self.dev_ground_truth or not name.endswith("_top"):
            return False
        try:
            self._dev_body(name[:-4])
            return True
        except KeyError:
            return False

    def _half_height(self, bid: int) -> float:
        geoms = [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == bid and self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
        return float(max(self.m.geom_size[g][2] for g in geoms))

    def gt_keypoint(self, name: str):
        dp = self._dev_point(name)
        if dp is not None:
            return dp[0], np.array([0.0, 0.0, 1.0])
        bid = self._dev_body(name[:-4])
        top = self.d.xpos[bid] + np.array([0, 0, self._half_height(bid)])
        return self.to_frame(top), np.array([0.0, 0.0, 1.0])

    visible_keypoint = gt_keypoint

    def gt_axis(self, name: str):
        dp = self._dev_point(name)
        if dp is not None:
            return dp[1], 90.0
        bid = self._dev_body(name[:-4])
        return self.R.T @ self.d.xmat[bid].reshape(3, 3)[:, 0], 90.0

    def object_pos(self, name: str) -> np.ndarray:
        return self.to_frame(self.d.xpos[self._dev_body(name)])

    def object_vel(self, name: str) -> np.ndarray:
        return self.R.T @ self.d.cvel[self._dev_body(name)][3:]

    def bottle_lying(self, name: str = "bottle") -> bool:
        return False
