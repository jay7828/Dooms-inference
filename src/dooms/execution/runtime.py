"""Runtime: evaluates the compiled controllers every tick and drives the robot interface."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial.transform import Rotation

from ..controllers.base import Context, Keypoint, TaskTerm
from ..controllers.stack import solve_stack
from ..sim.base import RobotInterface
from .compiler import SubtaskScript


STALL_SECONDS = 2.0      # a stage that has not moved (position or orientation) for this long is stuck
PRESS_N = 5.0            # N: fingertips pressing on something below (the table) harder than this jam when closing
PRESS_RAISE = 0.015      # m: raise at most this much to relieve it
STALL_MOVE = 0.003       # ... 'moved' meaning more than 3 mm of end-effector pose change


@dataclass
class SubtaskResult:
    subtask_id: int
    name: str
    success: bool
    reason: str
    sim_seconds: float
    stages_done: int
    gripper_width: float = 0.0
    widths: tuple = ()             # both grippers of a two-armed robot


class Runtime:
    def __init__(self, robot: RobotInterface, cfg: dict, q_home: np.ndarray):
        self.robot, self.cfg, self.q_home = robot, cfg, q_home
        self.dt = 1.0 / cfg["sim"]["control_hz"]
        self._q_des: np.ndarray | None = None

    def hold(self, seconds: float = 0.2) -> None:
        for _ in range(int(seconds / self.dt)):
            self._servo([])
            self.robot.step()

    def _hold_terms(self, s, p_hold, R_hold) -> list[TaskTerm]:
        c = self.cfg["execution"]
        jp, jr = self.robot.jacobian(s.tcp_pos)
        e_rot = Rotation.from_matrix(R_hold @ s.tcp_rot.T).as_rotvec()
        return [TaskTerm(J=jp, e=p_hold - s.tcp_pos, gain=c["pos_gain"], v_max=c["max_lin_speed"]),
                TaskTerm(J=jr, e=e_rot, gain=c["ang_gain"], v_max=c["max_ang_speed"])]

    def go_home(self, seconds: float = 2.5) -> None:
        """Recovery motion: open the gripper and return to the home posture (clears the camera's view)."""
        self._lift_clear()
        self.robot.set_gripper(self.robot.max_width)
        self._joint_move(self.q_home, seconds)

    def _joint_move(self, q_target: np.ndarray, seconds: float = 2.5) -> None:
        """Smooth joint-space move to a posture."""
        q0 = self.robot.state().q.copy()
        n = int(seconds / self.dt)
        for i in range(1, n + 1):
            a = i / n
            self.robot.set_joint_targets(q0 + (q_target - q0) * (a * a * (3 - 2 * a)))
            self.robot.step()
        self._q_des = None
        self.hold(0.3)

    def _pressing(self, f0: float) -> bool:
        return bool(getattr(self.robot, "force_sensor", False)) and float(self.robot.state().wrench[2]) - f0 > PRESS_N

    def _unload(self, f0: float) -> None:
        """Before the fingers close: if they press on the table, raise slowly until they do not. Fingertips held down by
        friction jam half-way and the object is dragged instead of grasped."""
        s0 = self.robot.state()
        goal, R0 = s0.tcp_pos.copy(), s0.tcp_rot.copy()
        while self._pressing(f0) and goal[2] - s0.tcp_pos[2] < PRESS_RAISE:
            goal[2] += 0.001
            for _ in range(2):
                self._servo([self._hold_terms(self.robot.state(), goal, R0)])
                self.robot.step()

    def _only_depth_missing(self, stuck) -> bool:
        """The stage reached its place and is stopped by contact below: only the height (or a slight tilt) is missing."""
        return bool(stuck) and all((c.name == "PosAlign" and c.axis == "z" and c.source == "eef_tcp") or c.name == "AxisAlign"
                                   for c in stuck)

    def _wrist_cost(self, rot: float, p_goal, p_now) -> float:
        """Penalty for a turn that would run the last (wrist) joint into its limit. Moving round the base already turns
        the hand by the change of azimuth; the wrist makes up the rest."""
        s = self.robot.state()
        jz = float(self.robot.jacobian(s.tcp_pos)[1][2, -1])
        if abs(jz) < 0.8:
            return 0.0
        azi = np.arctan2(p_goal[1], p_goal[0]) - np.arctan2(p_now[1], p_now[0])
        q = s.q[-1] + (rot - azi) / jz
        lo, hi = self.robot.joint_limits()
        margin = min(q - lo[-1], hi[-1] - q)
        return 0.0 if margin > 0.35 else 2.0 * (0.35 - margin)

    def _choose_yaw_branches(self, stage, ctx: Context) -> None:
        """A stage that carries a held point OFFSET from the fingers (a ring held by its handle) to a target, while
        turning the gripper to a symmetric edge: the turn decides where the hand ends up. Among the equivalent
        orientations pick the one that keeps the hand nearest the robot base (reach), with a small cost per radian
        of turning. Held points at the fingers (cubes) are left alone: there the choice does not matter."""
        from ..controllers.pos_align import PosAlign, axis_vector
        from ..controllers.yaw_align import YawAlign
        s = ctx.state
        held = [c for c in stage if isinstance(c, PosAlign) and c.source != "eef_tcp" and c._r_tcp is not None]
        yaws = [c for c in stage if isinstance(c, YawAlign) and c._t is not None and c._sym < 360]
        if not yaws:
            return
        if not held:                                            # empty hand: nearest turn the wrist can make
            goal = s.tcp_pos.copy()
            for c in stage:
                if isinstance(c, PosAlign) and c.source == "eef_tcp" and c._target_pos is not None:
                    n = axis_vector(ctx, c.axis)
                    goal = goal + n * (float(n @ c._target_pos) + c.offset - float(n @ goal))
            for y in yaws:
                opts = sorted(y.branches(ctx), key=abs)
                cost = [0.02 * abs(r) + self._wrist_cost(r, goal, s.tcp_pos) for r in opts]
                if int(np.argmin(cost)) != 0:
                    y.choose_branch(ctx, opts[int(np.argmin(cost))])
            return
        r_w = s.tcp_rot @ held[0]._r_tcp                        # fingers -> held point, world frame
        if np.linalg.norm(r_w[:2]) < 0.02:
            return
        p = s.tcp_pos + r_w                                     # where the held point ends up: its PosAlign targets
        for c in held:
            if c.source == held[0].source and c._target_pos is not None:
                n = axis_vector(ctx, c.axis)
                p = p + n * (float(n @ c._target_pos) + c.offset - float(n @ p))
        for y in yaws:
            best = None
            for rot in y.branches(ctx):
                cr, sr = np.cos(rot), np.sin(rot)
                r_new = np.array([cr * r_w[0] - sr * r_w[1], sr * r_w[0] + cr * r_w[1], r_w[2]])
                cost = float(np.linalg.norm((p - r_new)[:2])) + 0.02 * abs(rot) + self._wrist_cost(rot, p - r_new, s.tcp_pos)
                if best is None or cost < best[0]:
                    best = (cost, rot)
            y.choose_branch(ctx, best[1])

    def _leave_home(self) -> None:
        """A robot whose home pose sits against a joint limit (e.g. folded out of a camera's view) first moves to its
        working posture in joint space: task-space reaches starting at a joint limit get stuck. Only from home."""
        q_post = getattr(self.robot, "q_posture", None)
        if q_post is None:
            return
        q = self.robot.state().q
        lo, hi = self.robot.joint_limits()
        at_home = np.linalg.norm(q - self.q_home) < 0.3          # position control stops ~0.15 rad short of a folded pose
        empty = self.robot.state().gripper_width > 0.9 * self.robot.max_width     # nothing held (go_home opens it)
        if at_home and empty and float(np.min(np.minimum(q - lo, hi - q))) < 0.3:
            self._joint_move(q_post)

    def _lift_clear(self, below: float = 0.06, by: float = 0.04, seconds: float = 1.5) -> None:
        """A gripper resting low (on the table, beside an object) first rises straight up: swinging home through
        joint space from there can sweep it through the table or the objects."""
        s = self.robot.state()
        if s.tcp_pos[2] >= below:
            return
        from ..controllers.pos_align import PosAlign
        from .compiler import SubtaskScript
        ctl = PosAlign("eef_tcp", "eef_tcp", "z", by, 1, 0)
        cfg = {**self.cfg, "execution": {**self.cfg["execution"], "max_subtask_seconds": seconds}}
        saved, self.cfg = self.cfg, cfg
        try:
            self.run_subtask(SubtaskScript(0, "lift clear", [[ctl]], {}), {})
        except Exception:  # noqa: BLE001  (best effort: the joint-space move follows anyway)
            pass
        finally:
            self.cfg = saved

    def _servo(self, levels: list) -> None:
        s = self.robot.state()
        if self._q_des is None:
            self._q_des = s.q.copy()
        c = self.cfg["execution"]
        if levels:
            # redundancy is pulled toward the home posture, or toward the robot's own posture reference if it has one
            # (an arm whose start pose is folded out of the camera's view should not be pulled back into it)
            q_post = getattr(self.robot, "q_posture", None)
            q_post = self.q_home if q_post is None else q_post
            dq = solve_stack(levels, self.robot.n_joints, c["damping"], q_post_err=q_post - s.q)
        else:  # nothing to track (e.g. gripper-only stage): hold the pose
            dq = np.zeros(self.robot.n_joints)
        # integrate the target, but never let it run far ahead of the measured joints
        self._q_des = np.clip(self._q_des + dq * self.dt, s.q - 0.12, s.q + 0.12)
        self.robot.set_joint_targets(self._q_des)

    def run_subtask(self, script: SubtaskScript, keypoints, on_stage_done=None) -> SubtaskResult:
        """`keypoints`: dict, or a callable returning the current keypoint snapshot (re-read at every stage)."""
        self._q_des = None
        self._leave_home()
        c = self.cfg["execution"]
        t0 = self.robot.state().t
        # an insertion lowers slowly and may search for the opening: it gets twice the usual time
        from ..controllers.insert import Insert
        limit = c["max_subtask_seconds"] * (2 if any(isinstance(x, Insert) for st in script.stages for x in st) else 1)
        stages_done = 0
        provider = keypoints
        f0 = float(self.robot.state().wrench[2]) if getattr(self.robot, "force_sensor", False) else 0.0
        for i_stage, stage in enumerate(script.stages):
            closes = any(c.gripper_command() is not None and c.name == "Gripper" and c.action == "close" for c in stage)
            closes_next = i_stage + 1 < len(script.stages) and any(c.name == "Gripper" and c.action == "close"
                                                                   for c in script.stages[i_stage + 1])
            if closes and i_stage > 0:
                self._unload(f0)
            keypoints = provider() if callable(provider) else provider
            ctx = Context(self.robot, self.robot.state(), keypoints, self.cfg, 0.0, self.dt)
            for ctl in stage:
                ctl.on_stage_start(ctx)
            limit += sum(c.seconds() * 1.5 for c in stage if c.name == "Wipe")     # a sweep takes as long as its area needs
            self._choose_yaw_branches(stage, ctx)
            grip = [g for g in (ctl.gripper_command() for ctl in stage) if g is not None]
            if grip:
                self.robot.set_gripper(grip[-1])
            ok_ticks, ts = 0, 0.0
            window = deque(maxlen=int(STALL_SECONDS / self.dt))       # recent end-effector pose, to notice "stuck"
            s0 = self.robot.state()
            p_hold, R_hold = s0.tcp_pos.copy(), s0.tcp_rot.copy()
            while True:
                s = self.robot.state()
                if s.t - t0 > limit:
                    tctx = Context(self.robot, s, keypoints, self.cfg, ts, self.dt)
                    stuck = [ctl.describe() for ctl in stage if not ctl.finished(tctx)]
                    why = "timeout" + (f" (not converged: {'; '.join(stuck)})" if stuck else "")
                    return SubtaskResult(script.subtask_id, script.name, False, why,
                                         s.t - t0, stages_done, s.gripper_width)
                window.append(np.concatenate([s.tcp_pos, 0.1 * s.tcp_rot.ravel()]))     # 1 rad of rotation ~ 0.1 m
                if len(window) == window.maxlen and ts > STALL_SECONDS + 0.5:
                    tctx = Context(self.robot, s, keypoints, self.cfg, ts, self.dt)
                    stuck = [ctl.describe() for ctl in stage if not ctl.finished(tctx)]
                    still = float(np.ptp(np.array(window), axis=0).max()) < STALL_MOVE
                    if still and closes_next and self._pressing(f0) and self._only_depth_missing(
                            [ctl for ctl in stage if not ctl.finished(tctx)]):
                        break                                   # as low as it can go: grasp here (after unloading)
                    if stuck and still:
                        why = ("stalled: no progress for 2 s, the target is probably out of reach or blocked "
                               f"(not converged: {'; '.join(stuck)})")
                        return SubtaskResult(script.subtask_id, script.name, False, why, s.t - t0, stages_done, s.gripper_width)
                ctx = Context(self.robot, s, keypoints, self.cfg, ts, self.dt)
                terms = [(ctl.priority, ctl.term(ctx)) for ctl in stage]
                levels = [lv for lv in ([t for p, t in terms if p == pr and t is not None]
                                        for pr in sorted({p for p, _ in terms})) if lv]
                if levels:   # lowest priority: axes nobody commands stay where they were (no posture drift)
                    levels.append(self._hold_terms(s, p_hold, R_hold))
                self._servo(levels)
                self.robot.step()
                ts += self.dt
                ctx = Context(self.robot, self.robot.state(), keypoints, self.cfg, ts, self.dt)
                done = all(ctl.finished(ctx) for ctl in stage)
                ok_ticks = ok_ticks + 1 if done else 0
                if ok_ticks >= 3:
                    break
            stages_done += 1
            if on_stage_done is not None:
                on_stage_done(stage)
        s = self.robot.state()
        return SubtaskResult(script.subtask_id, script.name, True, "converged", s.t - t0, stages_done,
                             s.gripper_width)
