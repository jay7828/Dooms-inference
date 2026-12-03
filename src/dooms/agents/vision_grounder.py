"""Vision Grounder: VLM points at requested keypoints (coarse -> zoomed refinement), depth lifts them to 3D."""
from __future__ import annotations

import re
from dataclasses import replace

import numpy as np

from ..controllers.base import Keypoint
from ..llm.base import Image
from ..llm.schemas import KeypointRequest, PixelPoints
from ..perception.camera import RGBDObservation
from ..perception.backproject import pixel_ray, points_world
from ..perception import geometry
from ..perception.keypoints import face_width, lift_pixel, snap_to_face_centre
from ..perception.viz import draw_grid, encode_png
from .base import Agent, AgentError

CROP, ZOOM = 96, 5
# Sub-switches of geometric grounding (ablation only). Every one defaults to on: all on == the single switch on.
GEO_FACTORS = {
    "snap": True,         # pointed position moved to the measured feature (face centre, opening, post top, bar)
    "grasp": True,        # grasp search / finger direction across a measured face or bar, safe grasp depth
    "insert_yaw": True,   # a measured square opening is turned square to the post
    "insert_swap": True,  # the inserted point (not the handle) is what hovers over the post
    "hold_down": True,    # a held object is moved with the gripper kept pointing down
    "carry": True,        # carry up first, then across; minimum hover over the post
    "wipe": True,         # wipe area measured from colour; firm, flat wiping
    "clearance": True,    # blocked finger side: grip a square face across its free pair of sides
    "crop": True,         # two arms: what lies outside the workspace is masked out (image and depth)
    "reject": True,       # two arms: a grasp point with no measurable bar / handle is rejected (re-asked)
    "pair": True,         # two arms: a handover's two grips are placed on the measured handle
    "relook": True,       # two arms: a bar held in the air is measured again before the other hand takes it
}


class GroundingError(RuntimeError):
    pass


class VisionGrounder(Agent):
    name = "vision_grounder"
    schema = PixelPoints

    def __init__(self, llm, bedrock_cfg, refine_iters: int = 1):
        super().__init__(llm, bedrock_cfg)
        self.refine_iters = refine_iters
        self.last_pixels: dict[str, tuple[float, float]] = {}
        self.grasp_names: set[str] = set()      # keypoints the plan closes the gripper on (set by the pipeline)
        self.measured: set[str] = set()         # keypoints whose position was measured rather than pointed at
        self.grasp_measured: set[str] = set()   # ... by the grasp search: their axis is the pad direction
        self.wipe_names: set[str] = set()       # areas to wipe (set by the pipeline): their whole extent is measured
        self.max_open, self.finger = 0.08, None
        self.bars = False              # two arms: a grasp point is centred on the narrow part (handle, bar) it was pointed at
        self.pair_names: set[str] = set()      # the two grip points of a handover: placed on the handle afterwards (pipeline)
        self.workspace = None          # two arms: ((x0, x1), (y0, y1), (z0, z1)) the hands can act in; the rest is not shown
        self.geometric = True          # centre-type keypoints: the model picks the face, depth measures its centre
        self.factors = dict(GEO_FACTORS)   # sub-switches of `geometric` (ablation only)
        self.replay_workspace = None   # replay only: map saved workspace-crop pixels back without masking the scene
        self.table_repoints = 0        # points re-asked because they landed on the bare table

    # -- pointing ---------------------------------------------------------------------------
    def _point(self, image: np.ndarray, reqs: list[KeypointRequest], grid: int, label: str,
               extra: str = "") -> dict[str, tuple[float, float, bool]]:
        h, w = image.shape[:2]
        want = "\n".join(f"- {r.name}: {r.description}" for r in reqs)
        text = (f"Image size: {w} x {h} pixels (u to the right, v downward).{extra}\n"
                f"Locate these keypoints:\n{want}")

        def check(p: PixelPoints):
            got = {q.name for q in p.points}
            missing = {r.name for r in reqs} - got
            if missing:
                raise ValueError(f"missing keypoints {sorted(missing)}")
            for q in p.points:
                if not (0 <= q.u <= w and 0 <= q.v <= h):
                    raise ValueError(f"{q.name}=({q.u},{q.v}) is outside the {w}x{h} image")

        out = self.call([text, Image(encode_png(draw_grid(image, grid)))], validate=check, label=label)
        return {q.name: (q.u, q.v, q.visible) for q in out.points}

    def _zoom_refine(self, obs: RGBDObservation, req: KeypointRequest, u: float, v: float, note: str = ""):
        h, w = obs.rgb.shape[:2]
        x0 = int(np.clip(round(u) - CROP // 2, 0, w - CROP))
        y0 = int(np.clip(round(v) - CROP // 2, 0, h - CROP))
        crop = obs.rgb[y0:y0 + CROP, x0:x0 + CROP]
        import cv2
        big = cv2.resize(crop, (CROP * ZOOM, CROP * ZOOM), interpolation=cv2.INTER_CUBIC)
        pts = self._point(big, [req], grid=ZOOM * 12, label=f"refine:{req.name}",
                          extra=" This is a zoomed crop of the scene; the feature should be near the middle." + note)
        zu, zv, vis = pts[req.name]
        return x0 + zu / ZOOM, y0 + zv / ZOOM

    def _measure(self, obs: RGBDObservation, r: KeypointRequest, kp: Keypoint, u: float, v: float) -> Keypoint:
        """The model says what it means; depth says where it is (perception/geometry.py). Falls back to the model's
        own point whenever the object does not clearly have the feature."""
        self.measured.discard(r.name)
        self.grasp_measured.discard(r.name)
        F = self.factors
        if r.name in self.wipe_names:
            if not F["wipe"]:
                return kp
            got = geometry.stain_region(obs, u, v)
            if got is None:
                raise GroundingError(f"{r.name}: nothing there looks different from the bare surface")
            self.measured.add(r.name)
            return Keypoint(r.name, np.array([*got[0].mean(axis=0), 0.0]), np.array([0.0, 0.0, 1.0]), region=got[0], colour=got[1])
        if self.bars:
            g = geometry.bar_point(obs, kp.pos, (u, v), max_width=self.max_open - 0.01) if r.name in self.grasp_names and obs.depth is not None else None
            if g is None:
                if r.name not in self.grasp_names or obs.depth is None or not F["reject"]:
                    return kp
                raise GroundingError(f"{r.name}: there is no narrow part (handle, bar) at the pointed place that fits the gripper")
            if not (F["snap"] or F["grasp"]):
                return kp
            self.measured.add(r.name)
            # snap: the measured position; grasp alone: the model's position, the measured bar direction
            return Keypoint(r.name, g[0] if F["snap"] else kp.pos, np.array([0.0, 0.0, 1.0]), g[1], 180.0)
        if obs.depth is None or (_about_table(r) and r.name not in self.grasp_names):
            return kp
        up, new = np.array([0.0, 0.0, 1.0]), None
        if r.name in self.grasp_names:
            snapped = snap_to_face_centre(obs, kp, u, v)
            if snapped is not kp and self._fits(obs, snapped):
                if not F["snap"]:
                    return kp
                new = snapped
            elif (w := geometry.solid_top_width(obs, u, v)) is not None and w < self.max_open - 0.01:
                return kp            # one solid piece that fits the gripper (a round cap): nothing to search for
            elif not F["grasp"]:
                return kp
            else:
                g = geometry.graspable_spot(obs, u, v, kp.pos[:2], self.max_open, self.finger)
                # same surface the model pointed at (or through): not the top of something stacked on it
                if g is not None and (abs(g[0][2] - kp.pos[2]) < 0.015 or kp.pos[2] < TABLE_Z):
                    new = Keypoint(r.name, g[0], up, g[1], 180.0)
                    self.grasp_measured.add(r.name)
        elif not F["snap"]:
            return kp
        else:
            # the wording may mention an opening in passing ("the post that goes through the hole"): the NAME decides,
            # and an object without an opening falls through to its top
            text = r.name.replace("_", " ").lower()
            if _about_opening(r) and not re.search(r"\b(top|peg|post|pin|block)\b", text):
                g = geometry.opening_centre(obs, u, v)
                new = None if g is None else Keypoint(r.name, g[0], up, g[1], g[2])
        if new is None and r.name not in self.grasp_names and (_about_centre(r) or r.name.endswith(("_top", "_center", "_centre"))):
            snapped = snap_to_face_centre(obs, kp, u, v)
            new = None if snapped is kp else snapped
            if new is None and re.search(r"\btop\b", _text(r)):
                g = geometry.post_top(obs, u, v)
                if g is not None and np.linalg.norm(g[0][:2] - kp.pos[:2]) < 0.05:
                    new = Keypoint(r.name, g[0], up, g[1], g[2])
        if new is None:
            return kp
        self.measured.add(r.name)
        return new

    def _fits(self, obs: RGBDObservation, kp: Keypoint) -> bool:
        """A snapped face is graspable at its centre if it is narrower than the gripper opening."""
        u, v = geometry.to_pixel(obs, kp.pos[None])[0]
        w = face_width(obs, u, v)
        return w is None or w < self.max_open - 0.01

    def _point_workspace(self, requests: list[KeypointRequest], obs: RGBDObservation):
        """Coarse pointing. With a known workspace the model sees only that part of the image, enlarged: what lies below the
        table (floor, table legs) or at the robots' bases cannot be an answer. Returns the points and the masked view."""
        ws = self.workspace if self.workspace is not None else self.replay_workspace
        if ws is None or obs.depth is None:
            return self._point(obs.rgb, requests, grid=80, label="coarse"), obs
        import cv2
        h, w = obs.depth.shape
        vs, us = np.mgrid[0:h, 0:w]
        p = points_world(obs, us.ravel(), vs.ravel())
        ok = obs.depth.ravel() > 0
        for k, (lo, hi) in enumerate(ws):
            ok &= (p[:, k] > lo) & (p[:, k] < hi)
        mask = cv2.morphologyEx(ok.reshape(h, w).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
        if mask.sum() < 400:
            return self._point(obs.rgb, requests, grid=80, label="coarse"), obs
        ys, xs = np.nonzero(mask)
        x0, x1, y0, y1 = max(0, xs.min() - 4), min(w, xs.max() + 5), max(0, ys.min() - 4), min(h, ys.max() + 5)
        shown = np.where(mask[..., None], obs.rgb, 128).astype(np.uint8)
        k = max(1, min(6, int(900 / max(x1 - x0, y1 - y0))))
        big = cv2.resize(shown[y0:y1, x0:x1], None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC)
        pts = self._point(big, requests, grid=80, label="coarse", extra=" This is the enlarged workspace; everything outside it is grey.")
        if self.workspace is None:        # replay with the crop switched off: same answers, nothing masked
            return {n: (x0 + u / k, y0 + v / k, vis) for n, (u, v, vis) in pts.items()}, obs
        return ({n: (x0 + u / k, y0 + v / k, vis) for n, (u, v, vis) in pts.items()},
                replace(obs, rgb=shown, depth=np.where(mask, obs.depth, 0).astype(obs.depth.dtype)))

    # -- public -----------------------------------------------------------------------------
    def ground(self, requests: list[KeypointRequest], obs: RGBDObservation,
               heights: dict[str, float] | None = None) -> dict[str, Keypoint]:
        """`heights`: keypoints whose height is already known (a held object's point): lift the pixel by intersecting
        its viewing ray with that horizontal plane instead of using depth (depth sees through a hole)."""
        if not requests:
            return {}
        coarse, obs = self._point_workspace(requests, obs)
        out: dict[str, Keypoint] = {}
        self.last_pixels = {}
        for r in requests:
            u, v, visible = coarse[r.name]
            if r.name in self.pair_names:                    # only "which object" is needed: depth finds its handle
                self.last_pixels[r.name] = (u, v)
                origin, ray = pixel_ray(obs.camera, u, v)
                out[r.name] = Keypoint(r.name, origin + ray * (0.03 - origin[2]) / ray[2], np.array([0.0, 0.0, 1.0]))
                continue
            for _ in range(self.refine_iters):
                u, v = self._zoom_refine(obs, r, u, v)
            if heights and r.name in heights:
                origin, ray = pixel_ray(obs.camera, u, v)
                if abs(ray[2]) < 1e-3:
                    raise GroundingError(f"{r.name}: the camera ray is horizontal")
                self.last_pixels[r.name] = (u, v)
                out[r.name] = Keypoint(r.name, origin + ray * (heights[r.name] - origin[2]) / ray[2], np.array([0.0, 0.0, 1.0]))
                continue
            try:
                kp = lift_pixel(obs, r.name, u, v)
                if obs.depth is not None and kp.pos[2] < TABLE_Z and not _about_table(r) and r.name not in self.wipe_names:
                    # a point meant to be ON an object landed on the bare table: it went through a hole or gap,
                    # or missed the object. Ask once more, saying so; keep the second answer either way.
                    u, v = self._zoom_refine(obs, r, u, v, note=(
                        " Your previous point was at the middle of this crop and it hit the BARE TABLE (through a hole "
                        "or gap, or beside the object), not the object. Point at solid material of the object itself."))
                    kp = lift_pixel(obs, r.name, u, v)
                    self.table_repoints += 1
            except ValueError as e:
                raise GroundingError(f"{r.name}: {e}") from e
            if self.geometric:
                kp = self._measure(obs, r, kp, u, v)
            self.last_pixels[r.name] = (u, v)
            out[r.name] = kp
        return out


TABLE_Z = 0.006          # a lifted point below this height (m) is on the table surface


def _about_table(r: KeypointRequest) -> bool:
    """Requests that legitimately point at the table (free spots, push starts, places to put things)."""
    text = f"{r.name} {r.description}".lower()
    return any(w in text for w in ("table", "floor", "free spot", "empty spot", "bare", "spot"))


def _text(r: KeypointRequest) -> str:
    return f"{r.name} {r.description}".lower().replace("_", " ")


def _about_opening(r: KeypointRequest) -> bool:
    return re.search(r"\b(hole|opening)\b", _text(r)) is not None and re.search(r"\b(cent(er|re)|middle)\b|\bhole$", _text(r)) is not None


def _about_centre(r: KeypointRequest) -> bool:
    """Requests for the middle of a surface (not an edge, corner, rim or side of it)."""
    if re.search(r"\b(edge|corner|rim|side|left|right|hole|opening|inside|interior)\b", _text(r)):
        return False
    return re.search(r"\b(cent(er|re)|middle|top)\b", _text(r)) is not None


class OracleGrounder:
    """Ground truth keypoints straight from the simulator (ablation / upper bound)."""

    name = "oracle_grounder"

    def __init__(self, env):
        self.env = env
        self.trace: list[dict] = []
        self.last_pixels: dict[str, tuple[float, float]] = {}

    def ground(self, requests: list[KeypointRequest], obs: RGBDObservation) -> dict[str, Keypoint]:
        out = {}
        for r in requests:
            if not self.env.has_keypoint(r.name):
                raise GroundingError(f"oracle grounding only knows simulator keypoints, not '{r.name}' - use Vision grounding")
            pos, normal = self.env.visible_keypoint(r.name)
            axis, sym = self.env.gt_axis(r.name)
            out[r.name] = Keypoint(r.name, pos, normal, axis, sym)
        return out
