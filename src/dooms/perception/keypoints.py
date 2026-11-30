"""2D pixel -> grounded 3D keypoint (position, surface normal, in-plane edge axis)."""
from __future__ import annotations

import cv2
import numpy as np

from ..controllers.base import Keypoint
from .backproject import depth_at, fit_surface, pixel_ray, pixel_to_world, points_world
from .camera import RGBDObservation


def _top_face_axis(obs: RGBDObservation, u: float, v: float, n: np.ndarray, c: np.ndarray, radius: int = 16):
    """Edge direction of the (roughly horizontal) face containing pixel (u,v): min-area rectangle of plane inliers."""
    if abs(n[2]) < 0.8:
        return None, 180.0
    h, w = obs.depth.shape
    ui, vi = int(round(u)), int(round(v))
    vs, us = np.mgrid[max(0, vi - radius): min(h, vi + radius + 1), max(0, ui - radius): min(w, ui + radius + 1)]
    us, vs = us.ravel(), vs.ravel()
    ok = obs.depth[vs, us] > 0
    us, vs = us[ok], vs[ok]
    pts = points_world(obs, us, vs)
    inl = np.abs((pts - c) @ n) < 0.003
    if inl.sum() < 30:
        return None, 180.0
    px = np.stack([us[inl], vs[inl]], axis=1).astype(np.float32)
    x0, x1, y0, y1 = px[:, 0].min(), px[:, 0].max(), px[:, 1].min(), px[:, 1].max()
    if x0 <= us.min() + 1 or x1 >= us.max() - 1 or y0 <= vs.min() + 1 or y1 >= vs.max() - 1:
        return None, 180.0          # face runs off the window: an open surface has no edge direction
    rect = cv2.minAreaRect(px)
    (rw, rh) = rect[1]
    if rw * rh < 1e-6 or len(px) / (rw * rh) < 0.85:
        return None, 180.0          # irregular face: no meaningful edge direction
    _, radius = cv2.minEnclosingCircle(px)
    if radius > 0 and len(px) / (np.pi * radius ** 2) > 0.80:
        return None, 180.0          # circular face (a disc fills its enclosing circle, a square only ~64%)
    corners = cv2.boxPoints(rect)
    world = []
    for cu, cv_ in corners:
        o, r = pixel_ray(obs.camera, float(cu), float(cv_))
        world.append(o + r * (float(n @ (c - o)) / float(n @ r)))
    e1, e2 = world[1] - world[0], world[2] - world[1]
    l1, l2 = np.linalg.norm(e1), np.linalg.norm(e2)
    if min(l1, l2) < 1e-4:
        return None, 180.0
    long_e = e1 if l1 >= l2 else e2
    axis = long_e.copy()
    axis[2] = 0.0
    if np.linalg.norm(axis) < 1e-6:
        return None, 180.0
    return axis / np.linalg.norm(axis), (90.0 if max(l1, l2) / min(l1, l2) < 1.2 else 180.0)


def _top_face_axis_rgb(obs: RGBDObservation, u: float, v: float, z: float, size: float | None = None):
    """Edge direction of a flat top face at height z, from the uniformly coloured image region around (u,v).

    The region is projected onto the face's plane first (so perspective does not distort it), and several colour
    tolerances are tried: the one whose shape is the most square (and, when known, closest to the expected size) wins.
    """
    h, w = obs.rgb.shape[:2]
    img = np.ascontiguousarray(obs.rgb)
    best = None
    for tol in (5, 8, 12, 16, 22):
        mask = np.zeros((h + 2, w + 2), np.uint8)
        flags = 8 | cv2.FLOODFILL_FIXED_RANGE | cv2.FLOODFILL_MASK_ONLY | (255 << 8)
        cv2.floodFill(img, mask, (int(round(u)), int(round(v))), (0, 0, 0), (tol,) * 3, (tol,) * 3, flags)
        m = mask[1:-1, 1:-1]
        n = int(m.sum() // 255)
        if not (20 <= n <= 0.05 * w * h):
            continue
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        pts = np.concatenate(cnts).reshape(-1, 2).astype(float)
        world = []
        for cu, cv_ in pts:
            o, r = pixel_ray(obs.camera, cu, cv_)
            if abs(r[2]) < 1e-6:
                break
            world.append((o + r * (z - o[2]) / r[2])[:2])
        if len(world) < 8:
            continue
        rect = cv2.minAreaRect(np.asarray(world, np.float32))
        a_, b_ = rect[1]
        if min(a_, b_) < 1e-4:
            continue
        hull = cv2.convexHull(np.asarray(world, np.float32))
        fill = cv2.contourArea(hull) / (a_ * b_)
        aspect = max(a_, b_) / min(a_, b_)
        if fill < 0.8 or aspect > 1.35:
            continue
        cost = (aspect - 1) + (1 - fill)
        if size:
            cost += abs(np.sqrt(a_ * b_) / size - 1) * 2
            if not (0.6 < np.sqrt(a_ * b_) / size < 1.45):
                continue
        if best is None or cost < best[0]:
            best = (cost, rect[2], aspect)
    if best is None:
        return None, 180.0
    ang = np.radians(best[1])
    return np.array([np.cos(ang), np.sin(ang), 0.0]), 90.0 if best[2] < 1.25 else 180.0


def lift_pixel_plane(obs: RGBDObservation, name: str, u: float, v: float) -> Keypoint:
    """RGB-only camera: intersect the pixel's ray with the horizontal plane the keypoint lies on."""
    h, w = obs.rgb.shape[:2]
    u, v = float(np.clip(u, 0, w - 1)), float(np.clip(v, 0, h - 1))
    z = float(obs.height_of(name)) if obs.height_of else 0.0
    origin, ray = pixel_ray(obs.camera, u, v)
    if ray[2] > -1e-3 or (z - origin[2]) / ray[2] <= 0:
        raise ValueError(f"pixel ({u:.0f},{v:.0f}) does not look down at the table")
    pos = origin + ray * (z - origin[2]) / ray[2]
    size = obs.face_size_of(name) if obs.face_size_of else None
    axis, sym = _top_face_axis_rgb(obs, u, v, z, size) if (size or obs.face_size_of is None) else (None, 180.0)
    return Keypoint(name, pos, np.array([0.0, 0.0, 1.0]), axis, sym)


def lift_pixel(obs: RGBDObservation, name: str, u: float, v: float) -> Keypoint:
    if obs.depth is None:
        return lift_pixel_plane(obs, name, u, v)
    h, w = obs.depth.shape
    u, v = float(np.clip(u, 0, w - 1)), float(np.clip(v, 0, h - 1))
    d = depth_at(obs, u, v, win=3, q=20.0)          # foreground-biased depth
    pos = pixel_to_world(obs.camera, u, v, d)
    fit = fit_surface(obs, u, v, radius=4, d0=d)
    normal, axis, sym = None, None, 180.0
    if fit is not None:
        n, c, rms = fit
        normal = n
        origin, ray = pixel_ray(obs.camera, u, v)
        cosang = float(n @ -ray)
        if rms < 0.002 and cosang > 0.25:            # snap the point onto the fitted (planar) face
            pos = origin + ray * (float(n @ (c - origin)) / float(n @ ray))
            axis, sym = _top_face_axis(obs, u, v, n, c)
            if axis is None:
                # a close / high-resolution camera: the face can be wider than the fixed window. Retry with a window
                # of fixed physical size (~4.5 cm half-width at this depth), so it does not depend on the camera.
                r_px = int(np.ceil(0.045 * obs.camera.fx / max(d, 1e-3)))
                if r_px > 16:
                    axis, sym = _top_face_axis(obs, u, v, n, c, radius=min(r_px, 96))
    if normal is None:
        normal = np.array([0.0, 0.0, 1.0])
    return Keypoint(name, pos, normal, axis, sym)


SNAP_MAX = 0.04          # m: never move a pointed keypoint further than this
SNAP_SEARCH_PX = (0, 4, 8)
FACE_HALF = 0.07         # m: half-width of the window searched for the face
FACE_TOL = 0.0025        # m: plane thickness


def metric_face(obs: RGBDObservation, u: float, v: float, n: np.ndarray, c: np.ndarray, d: float):
    """(centre, edge axis, symmetry, short side) of the horizontal rectangular face containing the pixel, or None. Fitted in metric
    coordinates on the face's own plane: in pixels a tilted square is a rhombus, so a pixel rectangle misses it."""
    if abs(n[2]) < 0.9:
        return None
    h, w = obs.depth.shape
    ui, vi = int(round(u)), int(round(v))
    r = int(np.clip(np.ceil(FACE_HALF * obs.camera.fx / max(d, 1e-3)), 12, 110))
    x0, x1, y0, y1 = max(0, ui - r), min(w, ui + r + 1), max(0, vi - r), min(h, vi + r + 1)
    vs, us = np.mgrid[y0:y1, x0:x1]
    pts = points_world(obs, us.ravel(), vs.ravel())
    ok = (obs.depth[y0:y1, x0:x1].ravel() > 0) & (np.abs((pts - c) @ n) < FACE_TOL)
    mask = ok.reshape(vs.shape).astype(np.uint8)
    _, lab = cv2.connectedComponents(mask, connectivity=4)
    mine = lab[min(max(vi - y0, 0), lab.shape[0] - 1), min(max(ui - x0, 0), lab.shape[1] - 1)]
    if mine == 0:
        return None
    face = lab == mine
    if face.sum() < 40 or face[0].any() or face[-1].any() or face[:, 0].any() or face[:, -1].any():
        return None                                          # too small, or an open surface (the table)
    cnts, _ = cv2.findContours(face.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    hull = np.zeros_like(mask)
    cv2.fillConvexPoly(hull, cv2.convexHull(np.concatenate(cnts)), 1)
    if face.sum() / hull.sum() < 0.88:
        return None                                          # a ring, an L, or a partly hidden face
    e1 = np.cross([0.0, 1.0, 0.0], n)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    q = pts.reshape(*vs.shape, 3)[face] - c
    xy = np.stack([q @ e1, q @ e2], axis=1).astype(np.float32)
    (cx, cy), (a, b), ang = cv2.minAreaRect(xy)
    if min(a, b) < 0.008 or cv2.contourArea(cv2.convexHull(xy)) / (a * b) < 0.85:
        return None                                          # not a rectangle (round top, triangle)
    th = np.radians(ang) + (np.pi / 2 if b > a else 0.0)     # direction of the long side
    axis = np.cos(th) * e1 + np.sin(th) * e2
    axis[2] = 0.0
    return c + cx * e1 + cy * e2, axis / np.linalg.norm(axis), (90.0 if max(a, b) / min(a, b) < 1.2 else 180.0), min(a, b)


def snap_to_face_centre(obs: RGBDObservation, kp: Keypoint, u: float, v: float) -> Keypoint:
    """The model says WHICH face it means; depth says where that face's centre is. If the pixel lies on (or within a few
    pixels of) a clean horizontal rectangular face, return the keypoint moved to that face's centre; otherwise the
    keypoint unchanged. Only for keypoints described as the centre of something."""
    if obs.depth is None:
        return kp
    h, w = obs.depth.shape
    for r in SNAP_SEARCH_PX:
        best = None
        for k in range(1 if r == 0 else 8):
            uu, vv = u + r * np.cos(k * np.pi / 4), v + r * np.sin(k * np.pi / 4)
            if not (0 <= uu < w and 0 <= vv < h):
                continue
            try:
                d = depth_at(obs, uu, vv, win=1, q=50.0)
            except ValueError:
                continue
            fit = fit_surface(obs, uu, vv, radius=3, d0=d)
            if fit is None or fit[2] > 0.002:
                continue
            n, c, _ = fit
            face = metric_face(obs, uu, vv, n, c, d)
            if face is None:
                continue
            centre, axis, sym, _ = face
            if centre[2] < 0.006:                            # bare table seen through an opening, not an object's face
                continue
            move = float(np.linalg.norm(centre - kp.pos))
            if move <= SNAP_MAX and (best is None or move < best[0]):
                best = (move, centre, n, axis, sym)
        if best is not None:
            return Keypoint(kp.name, best[1], best[2], best[3], best[4])
    return kp


def face_width(obs: RGBDObservation, u: float, v: float) -> float | None:
    """Short side (m) of the rectangular face at the pixel, or None."""
    try:
        d = depth_at(obs, u, v, win=1, q=50.0)
    except ValueError:
        return None
    fit = fit_surface(obs, u, v, radius=3, d0=d)
    face = None if fit is None else metric_face(obs, u, v, fit[0], fit[1], d)
    return None if face is None else float(face[3])
