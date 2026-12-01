from __future__ import annotations

import numpy as np

from .base import Context, Controller, TaskTerm

Z = np.array([0.0, 0.0, 1.0])


def _fold(x: float, sym: float) -> float:
    return (x + sym / 2) % sym - sym / 2


class YawAlign(Controller):
    """Rotate the gripper about the vertical so the horizontal direction of `source` (eef_y = the direction
    along which the fingers open) makes `angle` with the object's top-face edge `target` (<keypoint>_axis).
    The result is folded by the face's symmetry (90 deg for square faces, 180 deg otherwise)."""

    name = "YawAlign"

    def __init__(self, source: str, target: str, angle: float, priority: int = 2, stage: int = 0):
        self.source, self.target, self.angle = source, target, float(angle)
        self.priority, self.stage = priority, stage
        self._t: np.ndarray | None = None
        self._sym = 180.0
        self._source_tcp: np.ndarray | None = None
        self._s_goal: np.ndarray | None = None   # set by choose_branch: a fixed goal direction for `source`

    def on_stage_start(self, ctx: Context) -> None:
        self._s_goal = None
        # source = direction between two HELD keypoints (a held handle): it turns with the hand, and has a front and a back
        self._source_tcp = ctx.state.tcp_rot.T @ ctx.vector(self.source) if "__to__" in self.source else None
        try:
            self._t = ctx.vector(self.target).copy()
        except KeyError:            # no edge direction (round object / open surface): nothing to align to
            self._t = None
            return
        kp = ctx.keypoints.get(self.target[: -len("_axis")]) if self.target.endswith("_axis") else None
        self._sym = 360.0 if self._source_tcp is not None else kp.axis_sym if kp is not None else 180.0

    def _source(self, ctx: Context) -> np.ndarray:
        return ctx.vector(self.source).copy() if self._source_tcp is None else ctx.state.tcp_rot @ self._source_tcp

    def branches(self, ctx: Context) -> list[float]:
        """Rotations (rad, + = counter-clockwise) that each satisfy the alignment, one per symmetric orientation."""
        if self._t is None:
            return [0.0]
        e0, sym = self._err(ctx), np.deg2rad(self._sym)
        return [float((e0 + k * sym + np.pi) % (2 * np.pi) - np.pi) for k in range(max(1, round(2 * np.pi / sym)))]

    def choose_branch(self, ctx: Context, rotation: float) -> None:
        """Commit to one of `branches`: the source direction must end up rotated by `rotation` from where it is now."""
        s = self._source(ctx)
        s[2] = 0.0
        if np.linalg.norm(s) < 1e-6:
            return
        c, si = np.cos(rotation), np.sin(rotation)
        self._s_goal = np.array([[c, -si, 0], [si, c, 0], [0, 0, 1.0]]) @ (s / np.linalg.norm(s))

    def _err(self, ctx: Context) -> float:
        if self._t is None:
            return 0.0
        s = self._source(ctx)
        s[2] = 0.0
        if self._s_goal is not None:
            if np.linalg.norm(s) < 1e-6:
                return 0.0
            s = s / np.linalg.norm(s)
            return float(np.arctan2(float(Z @ np.cross(s, self._s_goal)), float(s @ self._s_goal)))
        t = self._t.copy()
        t[2] = 0.0
        if np.linalg.norm(s) < 1e-6 or np.linalg.norm(t) < 1e-6:
            return 0.0
        s, t = s / np.linalg.norm(s), t / np.linalg.norm(t)
        phi = np.arctan2(float(Z @ np.cross(s, t)), float(s @ t))
        return _fold(phi - self.angle, np.deg2rad(self._sym))

    def term(self, ctx: Context) -> TaskTerm | None:
        if self._t is None:
            return None
        _, jr = ctx.robot.jacobian(ctx.state.tcp_pos)
        c = ctx.cfg["execution"]
        return TaskTerm(J=(Z @ jr)[None, :], e=np.array([self._err(ctx)]), gain=c["ang_gain"], v_max=c["max_ang_speed"])

    def finished(self, ctx: Context) -> bool:
        return abs(self._err(ctx)) < ctx.cfg["execution"]["ang_tol"]

    def describe(self) -> str:
        return f"YawAlign({self.source}, {self.target}, angle={np.rad2deg(self.angle):.0f} deg)"
