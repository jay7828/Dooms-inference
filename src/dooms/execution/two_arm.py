"""Two arms executing one plan: every controller names its arm; both arms are solved and stepped together."""
from __future__ import annotations

from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from ..controllers.base import Context, Keypoint, TaskTerm
from ..controllers.stack import solve_stack
from ..perception.keypoint_store import KeypointStore
from .compiler import SubtaskScript
from .runtime import STALL_MOVE, STALL_SECONDS, Runtime, SubtaskResult


class TwoArmStore(KeypointStore):
    """Keypoints held by either arm (or both, during a handover)."""

    def __init__(self, arms):
        super().__init__()
        self.arms = arms                         # name -> {arm: (offset, normal)} in that arm's tcp frame
        self._hold: dict[str, dict[int, tuple[np.ndarray, np.ndarray]]] = {}
        self._axes: dict[tuple[str, int], np.ndarray] = {}
        self.fixed: dict[str, Keypoint] = {}     # known points that are never grounded and never held

    def clear(self) -> None:
        super().clear()
        self._hold.clear()
        self._axes.clear()
        self.kps.update(self.fixed)

    def holders(self, name: str) -> list[int]:
        return sorted(self._hold.get(name, {}))

    def _now(self, name: str, s=None) -> Keypoint:
        if name in self._hold:
            arm = self.holders(name)[0]
            r, n = self._hold[name][arm]
            st = self.arms[arm].state()
            return Keypoint(name, st.tcp_pos + st.tcp_rot @ r, st.tcp_rot @ n, self._axis_now(name, arm, st),
                            self.kps[name].axis_sym)
        return self.kps[name]

    def _axis_now(self, name, arm, st):
        a = self._axes.get((name, arm))
        return None if a is None else st.tcp_rot @ a

    def grasp(self, arm: int, names, radius: float) -> None:
        st = self.arms[arm].state()
        for n in names:
            kp = self._now(n)
            if arm in self._hold.get(n, {}) or np.linalg.norm(kp.pos - st.tcp_pos) >= radius:
                continue
            nrm = kp.normal if kp.normal is not None else np.array([0.0, 0.0, 1.0])
            self._hold.setdefault(n, {})[arm] = (st.tcp_rot.T @ (kp.pos - st.tcp_pos), st.tcp_rot.T @ nrm)
            if kp.axis is not None:
                self._axes[(n, arm)] = st.tcp_rot.T @ kp.axis
            self.held[n] = self._hold[n][arm]

    def reattach(self, name: str, pos, s=None) -> float:
        """A held keypoint was seen again at `pos`: correct its offset from the hand(s) holding it."""
        old = self._now(name).pos
        for arm in self._hold[name]:
            st = self.arms[arm].state()
            self._hold[name][arm] = (st.tcp_rot.T @ (np.asarray(pos, float) - st.tcp_pos), self._hold[name][arm][1])
            self.held[name] = self._hold[name][arm]
        return float(np.linalg.norm(np.asarray(pos) - old))

    def release(self, arm: int) -> None:
        for n in [k for k, h in self._hold.items() if arm in h]:
            now = self._now(n)
            del self._hold[n][arm]
            self._axes.pop((n, arm), None)
            if self._hold[n]:                                 # still in the other hand: its offset is the one that counts
                self.held[n] = next(iter(self._hold[n].values()))
            else:
                del self._hold[n]
                self.held.pop(n, None)
                self.kps[n] = now


class TwoArmRuntime(Runtime):
    """`robot.arms`: the two arm views. An arm without controllers in a stage holds its pose."""

    def __init__(self, robot, cfg: dict):
        super().__init__(robot, cfg, robot.arms[0].q_home)
        self.arms = robot.arms
        self._q = [None, None]

    # ------------------------------------------------ helpers
    def _servo_arm(self, i: int, levels: list) -> None:
        a, c = self.arms[i], self.cfg["execution"]
        s = a.state()
        if self._q[i] is None:
            self._q[i] = s.q.copy()
        dq = solve_stack(levels, a.n_joints, c["damping"], q_post_err=a.q_posture - s.q) if levels else np.zeros(a.n_joints)
        self._q[i] = np.clip(self._q[i] + dq * self.dt, s.q - 0.12, s.q + 0.12)
        a.set_joint_targets(self._q[i])

    def _hold_arm(self, i: int, p, R) -> list[TaskTerm]:
        a, c = self.arms[i], self.cfg["execution"]
        s = a.state()
        jp, jr = a.jacobian(s.tcp_pos)
        e = Rotation.from_matrix(R @ s.tcp_rot.T).as_rotvec()
        return [TaskTerm(J=jp, e=p - s.tcp_pos, gain=c["pos_gain"], v_max=c["max_lin_speed"]),
                TaskTerm(J=jr, e=e, gain=c["ang_gain"], v_max=c["max_ang_speed"])]

    def hold(self, seconds: float = 0.2) -> None:
        pose = [(a.state().tcp_pos.copy(), a.state().tcp_rot.copy()) for a in self.arms]
        for _ in range(int(seconds / self.dt)):
            for i in (0, 1):
                self._servo_arm(i, [self._hold_arm(i, *pose[i])])
            self.robot.step()

    def _joint_move(self, targets, seconds: float = 2.5) -> None:
        q0 = [a.state().q.copy() for a in self.arms]
        n = int(seconds / self.dt)
        for k in range(1, n + 1):
            x = k / n
            for a, q, t in zip(self.arms, q0, targets):
                a.set_joint_targets(q + (t - q) * (x * x * (3 - 2 * x)))
            self.robot.step()
        self._q = [None, None]

    def go_home(self, seconds: float = 2.5) -> None:
        """Open both grippers and fold both arms back out of the camera's view. A low hand first rises straight up."""
        for a in self.arms:
            a.set_gripper(a.max_width)
        self._q = [None, None]
        pose = []
        for a in self.arms:
            s = a.state()
            pose.append((np.array([*s.tcp_pos[:2], max(s.tcp_pos[2], 0.25)]), s.tcp_rot.copy()))
        self.hold(0.5)
        for _ in range(int(1.2 / self.dt)):
            for i in (0, 1):
                self._servo_arm(i, [self._hold_arm(i, *pose[i])])
            self.robot.step()
        self._joint_move([a.q_home for a in self.arms], seconds)
        self.hold(0.2)

    def _wrist_cost(self, rot: float, p_goal, p_now) -> float:
        """Also prefer the wrist near the middle of its range: a held object often has to be turned later."""
        s = self.robot.state()
        jz = float(self.robot.jacobian(s.tcp_pos)[1][2, -1])
        if abs(jz) < 0.8:
            return super()._wrist_cost(rot, p_goal, p_now)
        lo, hi = self.robot.joint_limits()
        return super()._wrist_cost(rot, p_goal, p_now) + 0.04 * abs(s.q[-1] + rot / jz - (lo[-1] + hi[-1]) / 2)

    def _near_limit(self, a) -> bool:
        q = a.state().q
        lo, hi = a.joint_limits()
        return float(np.min(np.minimum(q - lo, hi - q))) < 0.4 and np.linalg.norm(q - a.q_home) < 0.6

    # ------------------------------------------------ one subtask
    def run_subtask(self, script: SubtaskScript, keypoints, on_stage_done=None) -> SubtaskResult:
        c = self.cfg["execution"]
        self._q = [None, None]
        for i, a in enumerate(self.arms):          # an arm folded at home unfolds in joint space first (see _leave_home)
            if any(x.arm == i for st in script.stages for x in st if x.name != "Gripper") and self._near_limit(a):
                t = [b.state().q.copy() for b in self.arms]
                t[i] = a.q_posture
                self._joint_move(t)
        t0, done_n = self.robot.state().t, 0

        def result(ok, why):
            w = [a.state().gripper_width for a in self.arms]
            res = SubtaskResult(script.subtask_id, script.name, ok, why, self.robot.state().t - t0, done_n, w[0])
            res.widths = tuple(w)
            return res

        for stage in script.stages:
            kps = keypoints() if callable(keypoints) else keypoints
            mine = [[x for x in stage if x.arm == i] for i in (0, 1)]
            ctx = lambda i, t=0.0: Context(self.arms[i], self.arms[i].state(), kps, self.cfg, t, self.dt)
            for i in (0, 1):
                for x in mine[i]:
                    x.on_stage_start(ctx(i))
                robot, self.robot = self.robot, self.arms[i]      # the branch choice looks at one arm
                try:
                    self._choose_yaw_branches(mine[i], ctx(i))
                finally:
                    self.robot = robot
                grip = [g for g in (x.gripper_command() for x in mine[i]) if g is not None]
                if grip:
                    self.arms[i].set_gripper(grip[-1])
            pose = [(a.state().tcp_pos.copy(), a.state().tcp_rot.copy()) for a in self.arms]
            ok_ticks, ts = 0, 0.0
            window = deque(maxlen=int(STALL_SECONDS / self.dt))
            while True:
                states = [a.state() for a in self.arms]
                stuck = lambda: "; ".join(f"arm {i} {x.describe()}" for i in (0, 1) for x in mine[i] if not x.finished(ctx(i, ts)))
                if states[0].t - t0 > c["max_subtask_seconds"]:
                    return result(False, f"timeout (not converged: {stuck()})")
                window.append(np.concatenate([np.concatenate([s.tcp_pos, 0.1 * s.tcp_rot.ravel()]) for s in states]))
                if len(window) == window.maxlen and ts > STALL_SECONDS + 0.5 and stuck() \
                        and float(np.ptp(np.array(window), axis=0).max()) < STALL_MOVE:
                    return result(False, "stalled: no progress for 2 s, the target is probably out of reach or blocked "
                                         f"(not converged: {stuck()})")
                for i in (0, 1):
                    terms = [(x.priority, x.term(ctx(i, ts))) for x in mine[i]]
                    levels = [lv for lv in ([t for p, t in terms if p == pr and t is not None]
                                            for pr in sorted({p for p, _ in terms})) if lv]
                    levels.append(self._hold_arm(i, *pose[i]))     # axes nobody commands (or the whole arm) stay put
                    self._servo_arm(i, levels)
                self.robot.step()
                ts += self.dt
                ok_ticks = ok_ticks + 1 if all(x.finished(ctx(i, ts)) for i in (0, 1) for x in mine[i]) else 0
                if ok_ticks >= 3:
                    break
            done_n += 1
            if on_stage_done is not None:
                on_stage_done(stage)
        return result(True, "converged")
