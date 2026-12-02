from __future__ import annotations

from collections import deque

import numpy as np

from .base import Context, TaskTerm
from .pos_align import PosAlign

BIAS_SECONDS = 0.2      # average the wrist force at the start of the stage (held object's weight etc.)
F_MAX = 10.0            # N: push down no harder than this; above it, back off slightly
V_DOWN = 0.02           # m/s: insertion speed near the rim (where contact is expected)
V_FREE = 0.05           # m/s: speed with nothing touching, away from the rim
RIM_BAND = 0.015        # m: within this height of the target's top, go at V_DOWN
V_SEARCH = 0.02         # m/s: speed along the search spiral
SPIRAL_PITCH = 0.004    # m: spiral radius grows this much per turn
SPIRAL_MAX = 0.025      # m: give up widening beyond this radius
STUCK_SECONDS = 0.5     # no depth progress for this long while in contact -> search
STUCK_MOVE = 0.002      # m
SEATED_BELOW = 0.02     # m: stuck this far below the target = down the post / in the hole
JIGGLE_R = 0.003        # m: tiny circle used to free a stuck object once it is in
JIGGLE_SECONDS = 1.0    # s: still stuck after jiggling this long = resting on the bottom (seated)
MAX_DEPTH = 0.25        # m: never go further than this below the target
DRIFT_MAX = 0.035       # m: never wander further than this sideways from where the insertion started
ADMIT_GAIN = 0.002      # m/s per N of sideways contact force (yield to it)


class Insert(PosAlign):
    """Guarded insertion along -z: lower `source` (a held keypoint, e.g. the centre of a ring's opening) until it is
    `offset` above/below `target` (e.g. a post's top), the way a careful hand does it: slowly, never pushing harder
    than F_MAX, yielding to sideways contact, and when it stops sinking while in contact (the opening is not yet over
    the post) searching sideways in a small widening spiral until it drops in. Commands x, y and z: do not also put
    PosAlign x/y/z on the same source in the stage."""

    name = "Insert"

    def __init__(self, source: str, target: str, offset: float, priority: int = 1, stage: int = 0):
        # an insertion always goes down until the object rests (seated), at most MAX_DEPTH below the target (a safety
        # stop). The plan's `offset` is not used for the depth: a too-shallow value would leave a ring perched near the
        # top of its post, and a deeper one would pass the safety stop.
        super().__init__(source, target, "z", -MAX_DEPTH, priority, stage)
        self.requested = float(offset)          # what the plan asked for (kept for the log)
        self._acc: list[np.ndarray] = []
        self._bias: np.ndarray | None = None
        self._z_hist: deque = deque()
        self._center: np.ndarray | None = None
        self._phase = 0.0
        self._seated = False
        self._jiggle_t0: float | None = None
        self.start_width: float | None = None

    def on_stage_start(self, ctx: Context) -> None:
        super().on_stage_start(ctx)
        self._acc, self._bias, self._z_hist, self._phase, self._seated = [], None, deque(), 0.0, False
        self._jiggle_t0 = None
        self._center = self._source_now(ctx)[:2].copy()
        self.start_width = float(ctx.state.gripper_width)     # held at the start? (an empty hand cannot insert anything)

    def term(self, ctx: Context) -> TaskTerm | None:
        f = ctx.state.wrench[:3]
        if ctx.t_stage < BIAS_SECONDS:
            self._acc.append(f.copy())
            return None
        if self._bias is None:
            self._bias = np.mean(self._acc, axis=0) if self._acc else f.copy()
        df = f - self._bias
        p = self._source_now(ctx)
        _, e, _ = self._error(ctx)                       # signed z error (target - now), negative while above
        push = max(0.0, float(df[2]))                    # upward contact force on the gripper
        # free space (no contact, clear of the rim band) is crossed faster; the entry itself stays slow
        v = V_FREE if push < 1.0 and abs(p[2] - self._target_pos[2]) > RIM_BAND else V_DOWN
        vz = float(np.clip(5.0 * e, -v, v)) if push < F_MAX else 0.005
        self._z_hist.append((ctx.t_stage, p[2]))
        while self._z_hist and ctx.t_stage - self._z_hist[0][0] > STUCK_SECONDS:
            self._z_hist.popleft()
        no_sink = (len(self._z_hist) > 2 and abs(self._z_hist[0][1] - p[2]) < STUCK_MOVE
                   and ctx.t_stage > BIAS_SECONDS + STUCK_SECONDS)
        stuck = no_sink and push > F_MAX / 2
        below_rim = p[2] < self._target_pos[2] - SEATED_BELOW
        # below the rim, not sinking although commanded down = something holds it up there, even when the wrist feels
        # no force (the object can rest on the bottom while the gripper's own compliance takes the load)
        if (stuck or no_sink) and below_rim and np.linalg.norm(p[:2] - self._center) < DRIFT_MAX:
            # already down the post / in the hole: friction or the bottom. Jiggle in a tiny circle to free it; if it
            # still does not sink after JIGGLE_SECONDS it is resting on the bottom: seated.
            if self._jiggle_t0 is None:
                self._jiggle_t0 = ctx.t_stage
            if ctx.t_stage - self._jiggle_t0 > JIGGLE_SECONDS:
                self._seated = True
                return None
            self._phase += V_SEARCH * ctx.dt / JIGGLE_R
            goal = p[:2] + JIGGLE_R * np.array([np.cos(self._phase), np.sin(self._phase)]) * 0.5
            vxy = np.clip((goal - p[:2]) / max(ctx.dt, 1e-3), -V_SEARCH, V_SEARCH)
            jp, _ = ctx.robot.jacobian(p)
            return TaskTerm(J=jp, e=np.array([vxy[0], vxy[1], -V_DOWN]), gain=1.0, v_max=V_DOWN)
        if not (stuck or no_sink):
            self._jiggle_t0 = None
        if stuck:                                        # walk a widening spiral around where the stage started
            r = min(SPIRAL_MAX, SPIRAL_PITCH * self._phase / (2 * np.pi) + 0.001)
            self._phase += V_SEARCH * ctx.dt / r
            goal = self._center + r * np.array([np.cos(self._phase), np.sin(self._phase)])
            vxy = np.clip((goal - p[:2]) / max(ctx.dt, 1e-3), -V_SEARCH * 3, V_SEARCH * 3)
        else:
            vxy = np.array([d if abs(d) > 0.5 else 0.0 for d in df[:2]]) * ADMIT_GAIN
        back = self._center - p[:2]
        if np.linalg.norm(back) > DRIFT_MAX:             # lost the post: come back instead of sliding away
            vxy = np.clip(2.0 * back, -V_SEARCH, V_SEARCH)
            vz = max(vz, 0.01)
        jp, _ = ctx.robot.jacobian(p)
        return TaskTerm(J=jp, e=np.array([vxy[0], vxy[1], vz]), gain=1.0, v_max=max(V_FREE, 3 * V_SEARCH))

    def finished(self, ctx: Context) -> bool:
        near = np.linalg.norm(self._source_now(ctx)[:2] - self._center) < DRIFT_MAX if self._center is not None else True
        return bool(near) and (self._seated or abs(self._error(ctx)[1]) < ctx.cfg["execution"]["pos_tol"])

    def describe(self) -> str:
        return f"Insert({self.source}, {self.target}, plan offset {self.requested:+.3f} m, at most {-self.offset:.2f} m down, max {F_MAX:.0f} N, spiral search)"
