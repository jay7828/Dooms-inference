from __future__ import annotations

import numpy as np

from .base import Context, Controller, TaskTerm

BIAS_SECONDS = 0.2      # average the wrist force at the start of the stage (tool weight etc.)
SPEED = 0.10            # m/s along the sweep
LAG_MAX = 0.02          # m: the sweep waits for a tool that falls further behind than this
CONTACT_SPEED = 0.02    # m/s down until the tool touches
FAST_DOWN, SLOW_BELOW = 0.10, 0.03     # m/s down while still this high (m) above the table
PRESS_GAIN = 0.0006     # m/s per N of force error while pressing
PRESS_V = 0.02          # m/s: fastest height correction while pressing
EDGE = 0.010            # m: overlap of the tool past the edge of the area and between passes


def coverage_path(region: np.ndarray, long_dir: np.ndarray, tool: tuple[float, float]) -> np.ndarray:
    """(M, 2) back-and-forth path of the tool centre that drags a `tool` (long, short side, m) over every cell of
    `region` (N, 2). The tool keeps its orientation: its long side along `long_dir`; passes run along the short side."""
    ld = np.asarray(long_dir, float)[:2]
    ld = ld / np.linalg.norm(ld)
    sd = np.array([-ld[1], ld[0]])
    L, S = region @ ld, region @ sd
    half_l, half_s = tool[0] / 2 - EDGE, tool[1] / 2 - EDGE
    lo, hi = L.min(), L.max()
    n = max(1, int(np.ceil((hi - lo) / (2 * half_l))))
    width = (hi - lo) / n
    pts, flip = [], False
    for k in range(n):
        c = lo + (k + 0.5) * width
        s = S[np.abs(L - c) <= width / 2 + 0.005]
        if len(s) == 0:
            continue
        a, b = s.min() + half_s, s.max() - half_s           # the tool's edge, not its centre, reaches the area's edge
        if a > b:
            a = b = (s.min() + s.max()) / 2
        a, b = a - EDGE, b + EDGE
        pts += [c * ld + t * sd for t in ((b, a) if flip else (a, b))]
        flip = not flip
    return np.array(pts)


class Wipe(Controller):
    """Press the tool on the surface with `force` newtons and drag it back and forth over the whole area of `target`
    (a grounded keypoint whose `region` was measured)."""

    name = "Wipe"

    def __init__(self, target: str, force: float, priority: int = 1, stage: int = 0):
        self.target, self.force = target, float(force)
        self.priority, self.stage = priority, stage
        self._path, self._started, self._i, self._where = None, False, 0, ""

    def on_stage_start(self, ctx: Context) -> None:
        kp = ctx.keypoints[self.target]
        region = kp.region if kp.region is not None and len(kp.region) else kp.pos[None, :2]
        tool = getattr(ctx.robot, "tool_size", None) or (0.05, 0.05)
        path = coverage_path(np.asarray(region, float), ctx.state.tcp_rot[:, 1], tool)
        if np.linalg.norm(path[-1] - ctx.state.tcp_pos[:2]) < np.linalg.norm(path[0] - ctx.state.tcp_pos[:2]):
            path = path[::-1]
        self._path, self._i, self._ref = path, 0, path[0].copy()
        self._acc, self._bias, self._touch, self._done, self._t_air = [], None, False, False, 0.0
        self._started = False

    def seconds(self) -> float:
        """Rough duration of the sweep (the runtime allows at least this)."""
        return float(np.linalg.norm(np.diff(self._path, axis=0), axis=1).sum()) / SPEED if self._path is not None else 0.0

    def term(self, ctx: Context) -> TaskTerm | None:
        s = ctx.state
        if ctx.t_stage < BIAS_SECONDS or self._bias is None:
            self._acc.append(float(s.wrench[2]))
            if ctx.t_stage >= BIAS_SECONDS:
                self._bias = float(np.mean(self._acc))
            return None
        push = max(0.0, float(s.wrench[2]) - self._bias)
        self._where = f", tool at {np.round(s.tcp_pos, 3).tolist()} (yaw {np.degrees(np.arctan2(s.tcp_rot[1, 1], s.tcp_rot[0, 1])):.0f}), next {np.round(self._ref, 3).tolist()}, push {push:.0f} N"
        over = np.linalg.norm(self._path[0] - s.tcp_pos[:2]) < 0.008
        if not self._started:                                # above the first point, then down onto it
            vz = 0.0
            if over or self._touch:
                vz = -CONTACT_SPEED if s.tcp_pos[2] < SLOW_BELOW else -FAST_DOWN
                self._touch = self._touch or push > 0.5 * self.force
                if self._touch:
                    vz = float(np.clip(PRESS_GAIN * (push - self.force), -PRESS_V, PRESS_V))
                    self._started = push > 0.7 * self.force
            ref = self._path[0]
        else:
            vz = float(np.clip(PRESS_GAIN * (push - self.force), -PRESS_V, PRESS_V))
            step = SPEED * ctx.dt if np.linalg.norm(self._ref - s.tcp_pos[:2]) < LAG_MAX else 0.0
            while step > 0 and self._i < len(self._path) - 1:
                d = self._path[self._i + 1] - self._ref
                n = float(np.linalg.norm(d))
                if n <= step:
                    self._ref, self._i, step = self._path[self._i + 1].copy(), self._i + 1, step - n
                else:
                    self._ref, step = self._ref + d / n * step, 0.0
            self._done = self._i >= len(self._path) - 1 and np.linalg.norm(self._ref - s.tcp_pos[:2]) < 0.008
            ref = self._ref
        vxy = 5.0 * (ref - s.tcp_pos[:2])
        n = float(np.linalg.norm(vxy))
        vmax = 0.25 if not self._started else 2 * SPEED
        vxy = vxy if n <= vmax else vxy * (vmax / n)
        jp, _ = ctx.robot.jacobian(s.tcp_pos)
        return TaskTerm(J=jp, e=np.array([vxy[0], vxy[1], vz]), gain=1.0, v_max=0.3)

    def finished(self, ctx: Context) -> bool:
        return self._done

    def describe(self) -> str:
        at = ""
        if self._path is not None:
            at = (", not down on it yet" if not self._started else f", at point {self._i + 1} of {len(self._path)}") + self._where
        return f"Wipe({self.target}, press={self.force:.0f} N{at})"
