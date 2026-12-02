"""Measure the thing the model pointed at. A vision-language model reliably says WHICH object and which kind of feature
it means, but its pixel is often 1-5 cm off. Depth says exactly where the feature is:

  * `opening_centre`: centre of the hole of the (flat-topped) object near the pixel,
  * `post_top`:       centre of the top face of the object near the pixel (the pixel may be on its side),
  * `graspable_spot`: a place on that object where the open fingers fit on both sides of solid material.

Each returns None when the object does not have the feature: the caller then keeps the model's own point.
Nothing here knows any particular object."""
from __future__ import annotations

from dataclasses import dataclass, replace

import cv2
import numpy as np

from .backproject import points_world
from .camera import RGBDObservation

MIN_H = 0.008            # m above the table: part of an object
MAX_H = 0.25             # m: higher than this is the arm, not an object on the table
TOP_TOL = 0.004          # m: thickness of the top layer
SEED_PX = 28             # px: the pointed pixel may miss the object by this much
MAX_OBJECT = 0.25        # m: anything wider is not a graspable object
ROOM = 0.010             # m: spare room wanted on each side of a finger
RES = 0.002              # m: raster resolution


@dataclass
class TopLayer:
    mask: np.ndarray     # (H, W) bool: pixels of the object's top layer
    body: np.ndarray     # (H, W) bool: all pixels of the object
    other: np.ndarray    # (H, W) bool: pixels of other things above the table
    z: float             # height of the top layer


def _height(obs: RGBDObservation) -> np.ndarray:
    h, w = obs.depth.shape
    obs = replace(obs, depth=cv2.medianBlur(obs.depth.astype(np.float32), 5))     # sensor noise, edges kept
    vs, us = np.mgrid[0:h, 0:w]
    z = points_world(obs, us.ravel(), vs.ravel())[:, 2].reshape(h, w)
    return np.where(obs.depth > 0, z, -1.0)


def to_plane(obs: RGBDObservation, uv: np.ndarray, z: float) -> np.ndarray:
    """(N, 2) world x, y of pixel rays on the horizontal plane at height z."""
    cam = obs.camera
    d = np.stack([(uv[:, 0] - cam.cx) / cam.fx, -(uv[:, 1] - cam.cy) / cam.fy, -np.ones(len(uv))], axis=1) @ cam.T_world_cam[:3, :3].T
    o = cam.T_world_cam[:3, 3]
    return (o + d * ((z - o[2]) / d[:, 2])[:, None])[:, :2]


def to_pixel(obs: RGBDObservation, xyz: np.ndarray) -> np.ndarray:
    cam = obs.camera
    p = (xyz - cam.T_world_cam[:3, 3]) @ cam.T_world_cam[:3, :3]
    return np.stack([cam.cx + cam.fx * p[:, 0] / -p[:, 2], cam.cy - cam.fy * p[:, 1] / -p[:, 2]], axis=1)


def top_layer(obs: RGBDObservation, u: float, v: float) -> TopLayer | None:
    """The object at (or nearest to) the pixel, and its top layer. The table is z = 0."""
    if obs.depth is None:
        return None
    z = _height(obs)
    occ = (z > MIN_H) & (z < MAX_H)
    _, lab = cv2.connectedComponents(occ.astype(np.uint8), connectivity=4)
    h, w = z.shape
    ys, xs = np.nonzero(occ)
    if len(ys) == 0:
        return None
    d2 = (xs - u) ** 2 + (ys - v) ** 2
    for k in np.argsort(d2)[:400]:
        if d2[k] > SEED_PX ** 2:
            return None
        body = lab == lab[ys[k], xs[k]]
        if body.sum() < 60 or body[0].any() or body[:, 0].any() or body[:, -1].any():
            continue                                         # a speck, or something reaching in from the image border
        top = float(np.percentile(z[body], 95))
        by, bx = np.nonzero(body)
        xy = to_plane(obs, np.stack([bx, by], 1).astype(float), top)
        if np.ptp(xy, axis=0).max() > MAX_OBJECT:
            continue
        mask = body & (np.abs(z - top) < TOP_TOL)
        return TopLayer(mask, body, occ & ~body, top)
    return None


def _rect(xy: np.ndarray):
    (cx, cy), (a, b), ang = cv2.minAreaRect(xy.astype(np.float32))
    th = np.radians(ang) + (np.pi / 2 if b > a else 0.0)
    fill = cv2.contourArea(cv2.convexHull(xy.astype(np.float32))) / max(a * b, 1e-9)
    return np.array([cx, cy]), np.array([np.cos(th), np.sin(th), 0.0]), max(a, b), min(a, b), fill


def opening_centre(obs: RGBDObservation, u: float, v: float):
    """(centre, edge axis or None, symmetry) of the largest opening enclosed by the object's top layer."""
    t = top_layer(obs, u, v)
    if t is None:
        return None
    cnts, hier = cv2.findContours(t.mask.astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    best = None
    for c, hh in zip(cnts, hier[0] if hier is not None else []):
        if hh[3] < 0 or len(c) < 12:
            continue
        xy = to_plane(obs, c.reshape(-1, 2).astype(float), t.z)
        area = cv2.contourArea(cv2.convexHull(xy.astype(np.float32)))
        if area > 1e-4 and (best is None or area > best[0]):
            best = (area, xy)
    if best is None:
        return None
    ctr, axis, a, b, fill = _rect(best[1])
    return np.array([*ctr, t.z]), (axis if fill > 0.85 else None), (90.0 if a / b < 1.2 else 180.0)


def post_top(obs: RGBDObservation, u: float, v: float):
    """(centre, edge axis or None, symmetry) of the solid top face of the object at the pixel."""
    t = top_layer(obs, u, v)
    if t is None:
        return None
    cnts, hier = cv2.findContours(t.mask.astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    outer = [c for c, hh in zip(cnts, hier[0] if hier is not None else []) if hh[3] < 0]
    if not outer:
        return None
    c = max(outer, key=cv2.contourArea)
    hull = np.zeros(t.mask.shape, np.uint8)
    cv2.fillConvexPoly(hull, cv2.convexHull(c), 1)
    if t.mask.sum() / max(hull.sum(), 1) < 0.85:
        return None                                          # not one solid convex face
    ctr, axis, a, b, fill = _rect(to_plane(obs, c.reshape(-1, 2).astype(float), t.z))
    if b < 0.008:
        return None
    return np.array([*ctr, t.z]), (axis if fill > 0.85 else None), (90.0 if a / b < 1.2 else 180.0)


def solid_top_width(obs: RGBDObservation, u: float, v: float) -> float | None:
    """Short side (m) of the object's top if it is one solid convex face, else None."""
    t = top_layer(obs, u, v)
    if t is None or post_top(obs, u, v) is None:
        return None
    ys, xs = np.nonzero(t.mask)
    return float(_rect(to_plane(obs, np.stack([xs, ys], 1).astype(float), t.z))[3])


def graspable_spot(obs: RGBDObservation, u: float, v: float, near_xy, max_open: float = 0.08, finger: dict | None = None):
    """(point, axis) where a top-down parallel gripper fits: solid material across the closing direction narrower than
    the opening, free table for both fingers. `axis` is horizontal and PERPENDICULAR to the closing direction (align
    eef_y with it at 90 deg). Prefers long contact, then spots near `near_xy`."""
    t = top_layer(obs, u, v)
    if t is None:
        return None
    ys, xs = np.nonzero(t.mask)
    xy = to_plane(obs, np.stack([xs, ys], 1).astype(float), t.z)
    lo, hi = xy.min(0) - 0.09, xy.max(0) + 0.09
    nx, ny = np.ceil((hi - lo) / RES).astype(int)
    gx, gy = np.meshgrid(lo[0] + (np.arange(nx) + .5) * RES, lo[1] + (np.arange(ny) + .5) * RES)
    cells = np.stack([gx.ravel(), gy.ravel()], 1)
    px = np.rint(to_pixel(obs, np.column_stack([cells, np.full(len(cells), t.z)]))).astype(int)
    h, w = t.mask.shape
    inside = (px[:, 0] >= 0) & (px[:, 0] < w) & (px[:, 1] >= 0) & (px[:, 1] < h)
    solid, busy = np.zeros(len(cells), bool), np.zeros(len(cells), bool)
    solid[inside] = t.mask[px[inside, 1], px[inside, 0]]
    busy[inside] = (t.mask | t.other)[px[inside, 1], px[inside, 0]]
    solid, busy = solid.reshape(ny, nx), busy.reshape(ny, nx)

    def look(grid, p):                                       # p: (..., 2) world
        i = np.clip(((p - lo) / RES).astype(int), 0, [nx - 1, ny - 1])
        return grid[i[..., 1], i[..., 0]]

    f = finger or {}
    fc, fl = f.get("center", 0.052), f.get("length", 0.030)
    inner, outer = fc - fl / 2, fc + fl / 2
    half_w = 0.011                                           # half width of the finger body
    line = np.arange(-inner, inner + 1e-9, RES)
    along = np.arange(inner, outer + 1e-9, 0.003)
    across = np.arange(-half_w, half_w + 1e-9, 0.002)
    wide = np.arange(-half_w - ROOM, half_w + ROOM + 1e-9, 0.002)
    pad = np.arange(-0.009, 0.0091, 0.002)
    pts = xy[:: max(1, len(xy) // 500)]
    best = None
    for th in np.arange(0, np.pi, np.pi / 24):
        c, p = np.array([np.cos(th), np.sin(th)]), np.array([-np.sin(th), np.cos(th)])     # closing dir, pad dir
        prof = look(solid, pts[:, None, :] + line[None, :, None] * c)                         # (N, L)
        for q, row in zip(pts, prof):
            m = len(line) // 2
            if not row[m]:
                continue
            a, b = m, m
            while a > 0 and row[a - 1]:
                a -= 1
            while b < len(row) - 1 and row[b + 1]:
                b += 1
            width = (b - a) * RES
            if width < 0.004 or width > max_open - 0.015 or a == 0 or b == len(row) - 1:
                continue
            q = q + c * (line[a] + line[b]) / 2               # centre the fingers on the material
            grid = along[:, None, None] * c + across[None, :, None] * p
            if (look(busy, q + grid).mean() > 0.04) or (look(busy, q - grid).mean() > 0.04):
                continue
            # antipodal: under the pads both material edges must run parallel to them (a corner would squeeze out)
            rows = look(solid, q + pad[:, None, None] * p + line[None, :, None] * c)
            left, right = [], []
            for rr in rows:
                if not rr[m]:
                    continue
                i = m - np.argmin(rr[m::-1]) if not rr[: m + 1].all() else 0
                j = m + np.argmin(rr[m:]) if not rr[m:].all() else len(rr) - 1
                left.append(line[i])
                right.append(line[j])
            contact = len(left) / len(rows)
            if contact < 0.7:
                continue
            spread = float(max(np.ptp(left), np.ptp(right)))
            if spread > 0.005:
                continue
            g2 = along[:, None, None] * c + wide[None, :, None] * p
            tight = float(look(busy, q + g2).mean() + look(busy, q - g2).mean())       # little room beside the fingers
            score = -2.0 * tight + contact - 10 * spread - 2.0 * float(np.linalg.norm(q - np.asarray(near_xy)[:2])) - 6.0 * width
            if best is None or score > best[0]:
                best = (score, q, p, width)
    if best is None:
        return None
    _, q, p, _ = best
    return np.array([*q, t.z]), np.array([*p, 0.0])


def held_opening_centre(obs: RGBDObservation, u: float, v: float, z: float, tol: float = 0.012, reach: float = 0.06):
    """Centre (world) of the enclosed opening of a HELD flat object whose surface is at about height z, near the pixel.
    The held object touches the gripper in the image, so it is separated by height instead of connectivity."""
    if obs.depth is None:
        return None
    mask = (np.abs(_height(obs) - z) < tol).astype(np.uint8)
    cnts, hier = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    near = to_plane(obs, np.array([[u, v]], float), z)[0]
    best = None
    for c, hh in zip(cnts, hier[0] if hier is not None else []):
        if hh[3] < 0 or len(c) < 12:
            continue
        xy = to_plane(obs, c.reshape(-1, 2).astype(float), z)
        ctr, _, a, b, _ = _rect(xy)
        d = float(np.linalg.norm(ctr - near))
        if b > 0.01 and a < 0.12 and d < reach and (best is None or d < best[0]):
            best = (d, ctr)
    return None if best is None else np.array([*best[1], z])


STAIN_Z = 0.015          # m: a stain is flat on the table
STAIN_SEED_PX = 25       # px: the pointed pixel may miss the stain by this much


def stain_region(obs: RGBDObservation, u: float, v: float, like: np.ndarray | None = None):
    """((N, 2) world x, y of the area, colour) of the flat discoloured area on the table at the pixel: a spill, a stain.
    The table's own colour is the most common one among the pixels at table height; the area is everything at table
    height that differs from it in the same way as the pointed place. `like`: the colour of an area seen before (is
    any of it left?); the pixel is then ignored. None when nothing there differs from the table."""
    if obs.depth is None:
        return None
    h, w = obs.depth.shape
    z = _height(obs)
    flat = np.abs(z) < STAIN_Z
    lab = cv2.cvtColor(np.ascontiguousarray(obs.rgb), cv2.COLOR_RGB2LAB).astype(np.float32)
    lab = cv2.GaussianBlur(lab, (5, 5), 0)
    # the table: the (biggest) connected piece of surface at height 0, most common colour
    _, cc = cv2.connectedComponents(flat.astype(np.uint8))
    ys, xs = np.mgrid[0:h, 0:w]
    if like is None:
        r2 = (xs - u) ** 2 + (ys - v) ** 2
        near = flat & (r2 < 60 ** 2)
        if not near.any():
            return None
        piece = cc == np.bincount(cc[near]).argmax()
    else:
        piece = cc == 1 + np.bincount(cc[flat])[1:].argmax()
    cols = np.rint(lab[piece] / 6).astype(int)
    keys, cnt = np.unique(cols, axis=0, return_counts=True)
    table = np.median(lab[piece][(cols == keys[cnt.argmax()]).all(1)], axis=0)
    diff = np.linalg.norm(lab - table, axis=2)
    if like is None:
        cand = piece & (r2 < STAIN_SEED_PX ** 2) & (diff > 15)
        if cand.sum() < 8:
            return None
        k = np.argmin(np.where(cand, r2, 1e9))
        disc = cand & ((xs - k % w) ** 2 + (ys - k // w) ** 2 < 8 ** 2)
        like = np.median(lab[disc], axis=0)
    span = float(np.linalg.norm(like - table))
    if span < 15:
        return None
    # pixels closer to the stain's colour than to the table's, along the line between them
    mask = piece & (((lab - table) @ (like - table)) / span ** 2 > 0.5) & (np.linalg.norm(lab - like, axis=2) < 0.75 * span)
    n, lab_cc, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    keep = np.zeros(n, bool)
    keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= 12
    mask = keep[lab_cc]
    if not mask.any():
        return None
    vy, vx = np.nonzero(mask)
    return to_plane(obs, np.stack([vx, vy], 1).astype(float), 0.0), like


BAR_END = 0.018          # m: grip a bar at least this far from its end


BAR_SEED_PX = 14         # px: the pointed pixel may miss the bar by this much


def bar_point(obs: RGBDObservation, p: np.ndarray, uv=None, radius: float = 0.055, tol: float = 0.015, max_width: float = 0.07):
    """(point, axis) on the narrow part (a handle, a bar) at the pointed 3D point `p`: centred across the bar, at its top
    surface; `axis` runs along it. None if there is no elongated narrow piece there."""
    if obs.depth is None:
        return None
    h, w = obs.depth.shape
    vs, us = np.mgrid[0:h, 0:w]
    q = points_world(obs, us.ravel(), vs.ravel())
    z = np.where(obs.depth.ravel() > 0, q[:, 2], -1.0)
    if uv is not None:                                       # pointed at in the image: nearest raised pixel of an object
        solid = (z > 2 * MIN_H) & (z < MAX_H)
        e = (us.ravel() - uv[0]) ** 2 + (vs.ravel() - uv[1]) ** 2
        k = int(np.argmin(np.where(solid, e, 1e9)))
        if not solid[k] or e[k] > BAR_SEED_PX ** 2:
            return None
        p = q[k]
    else:                                                    # tracked in space: nearest surface (3D: an arm overhead is not near)
        e = np.linalg.norm(q - p, axis=1)
        solid = (z > 2 * MIN_H) & (e < 0.10)
        k = int(np.argmin(np.where(solid, e, 9.0)))
        if not solid[k] or e[k] > 0.04:
            return None
        p = q[k]
    # a slanted view shows the bar's side too: work on its top face. The top may slope along the bar.
    d = np.linalg.norm(q[:, :2] - p[:2], axis=1)
    local = solid & (d < 0.02) & (np.abs(z - p[2]) < 0.04)
    p = np.array([p[0], p[1], float(np.percentile(z[local], 92))]) if local.sum() >= 4 else p
    d = np.linalg.norm(q[:, :2] - p[:2], axis=1)
    m = (solid & (np.abs(z - p[2]) < tol + 0.3 * d) & (d < radius)).reshape(h, w)
    _, lab = cv2.connectedComponents(m.astype(np.uint8))
    k = int(np.argmin(np.where(m.ravel(), d, 9.0)))
    m = (lab == lab.ravel()[k]).ravel() & m.ravel()
    if m.sum() < 8:
        return None
    A = np.column_stack([q[m][:, :2] - p[:2], np.ones(int(m.sum()))])
    zz, keep = q[m][:, 2], np.ones(int(m.sum()), bool)
    for _ in range(4):                                       # plane through the top face: drop what lies below it (the sides)
        if keep.sum() < 8:
            break
        c, *_ = np.linalg.lstsq(A[keep], zz[keep], rcond=None)
        if np.linalg.norm(c[:2]) > 0.7:
            c = np.array([0.0, 0.0, float(np.percentile(zz, 90))])
        r = zz - A @ c
        keep = r > -0.006
    idx = np.nonzero(m)[0][keep]
    m = np.zeros_like(m)
    m[idx] = True
    xy = q[m][:, :2]
    if len(xy) < 8:
        return None
    axis, width = None, 9.0
    for _ in range(3):                                       # the bar runs across its narrowest cut through p
        cuts = []
        for th in np.arange(0.0, np.pi, np.pi / 36):
            a = np.array([np.cos(th), np.sin(th)])
            r = xy - p[:2]
            cut = np.abs(r @ a) < 0.012
            if cut.sum() >= 4:
                s = r[cut] @ np.array([-a[1], a[0]])
                cuts.append((float(np.percentile(s, 97) - np.percentile(s, 3)), th, float(np.percentile(s, 97) + np.percentile(s, 3)) / 2))
        if len(cuts) < 18:
            return None
        w0 = min(c[0] for c in cuts)
        near = [c for c in cuts if c[0] < w0 + 0.003]        # directions are 180 deg periodic: average on the double angle
        th = 0.5 * np.angle(np.mean([np.exp(2j * c[1]) for c in near]))
        axis = np.array([np.cos(th), np.sin(th)])
        side = np.array([-axis[1], axis[0]])
        r = xy - p[:2]
        cut = np.abs(r @ axis) < 0.012
        if cut.sum() < 4:
            return None
        lo, hi = np.percentile(r[cut] @ side, [3, 97])
        width = float(hi - lo)
        p = np.array([*(p[:2] + side * (lo + hi) / 2), p[2]])
        strip = np.abs((xy - p[:2]) @ side) < width / 2 + 0.004
        along = (xy[strip] - p[:2]) @ axis                   # not closer than BAR_END to an end of the bar
        a0, a1 = float(along.min()) + BAR_END, float(along.max()) - BAR_END
        if a1 - a0 < -0.5 * BAR_END or along.max() - along.min() < 1.2 * width:
            return None                                      # as wide as it is long: not a bar
        if a0 < a1:
            p = np.array([*(p[:2] + axis * float(np.clip(0.0, a0, a1))), p[2]])
    cut = np.abs((xy - p[:2]) @ axis) < 0.012
    if cut.sum() < 4:
        return None
    if width > max_width:
        return None
    return np.array([*p[:2], float(np.median(q[m][cut][:, 2]))]), np.array([*axis, 0.0])


def handle_section(obs: RGBDObservation, uv, seed_px: float = 60.0, bin_m: float = 0.006):
    """(inner end, free end) of the long narrow part of the object nearest the pixel (a tool's handle): 3D points on its top,
    `inner` next to the bulky part (head), `free` at the other end. None if the object has no such part or no bulky end."""
    if obs.depth is None:
        return None
    h, w = obs.depth.shape
    vs, us = np.mgrid[0:h, 0:w]
    q = points_world(obs, us.ravel(), vs.ravel())
    z = np.where(obs.depth.ravel() > 0, q[:, 2], -1.0)
    solid = ((z > 1.5 * MIN_H) & (z < MAX_H)).reshape(h, w)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(solid.astype(np.uint8))
    best = None
    for k in range(1, n):
        if stats[k, cv2.CC_STAT_AREA] < 40:
            continue
        my, mx = np.nonzero(lab == k)
        e = float(np.sqrt(((mx - uv[0]) ** 2 + (my - uv[1]) ** 2).min()))
        if e < seed_px and (best is None or e < best[0]):
            best = (e, k)
    if best is None:
        return None
    m = (lab == best[1]).ravel()
    p = q[m]
    c = p[:, :2].mean(axis=0)
    _, vecs = np.linalg.eigh(np.cov((p[:, :2] - c).T))
    axis, use = vecs[:, 1], np.ones(len(p), bool)
    run = None
    for _ in range(3):
        side = np.array([-axis[1], axis[0]])
        t, s = (p[:, :2] - c) @ axis, (p[:, :2] - c) @ side
        edges = np.arange(t.min(), t.max() + bin_m, bin_m)
        wid, top = [], []
        for a in edges[:-1]:
            b = (t >= a) & (t < a + bin_m)
            wid.append(np.ptp(np.percentile(s[b], [5, 95])) if b.sum() >= 3 else np.nan)
            top.append(np.percentile(p[b, 2], 95) if b.sum() >= 3 else np.nan)
        wid, top = np.array(wid), np.array(top)
        if np.isfinite(wid).sum() < 8:
            return None
        # the narrow part: the longest run of bins that are neither much wider nor much taller than the narrower half
        # slivers (a part seen past the edge of another) say nothing about the width
        mat = np.isfinite(wid) & (wid > 0.012)
        if mat.sum() < 6:
            return None
        low = mat & (top <= np.median(top[mat]))
        w0, z0 = np.median(wid[low]), np.median(top[low])
        ok = np.isfinite(wid) & (wid < 1.5 * w0 + 0.006) & (np.abs(top - z0) < 0.03) & (wid > 0.008)
        run, i = None, 0
        while i < len(ok):
            if ok[i]:
                j = i
                while j + 1 < len(ok) and ok[j + 1: j + 4].any():
                    j += 1
                if run is None or j - i > run[1] - run[0]:
                    run = (i, j)
                i = j
            i += 1
        if run is None or (run[1] - run[0]) * bin_m < 0.035:
            return None
        use = (t >= edges[run[0]]) & (t <= edges[run[1]] + bin_m)
        c = p[use][:, :2].mean(axis=0)
        vals, vecs = np.linalg.eigh(np.cov((p[use][:, :2] - c).T))
        if vals[1] < 1.5 * vals[0]:
            return None
        axis = vecs[:, 1]
    t = (p[:, :2] - c) @ axis
    t0, t1 = float(np.percentile(t[use], 1)), float(np.percentile(t[use], 99))
    before, after = p[t < t0 - bin_m], p[t > t1 + bin_m]             # what the object has beyond each end of the narrow part
    if max(len(before), len(after)) < 15:
        return None
    free, inner = (t1, t0) if len(before) >= len(after) else (t0, t1)

    def at(x):
        near = use & (np.abs(t - x) < 0.015)
        return np.array([*(c + axis * x), float(np.percentile(p[near, 2], 85))])
    return at(inner), at(free)


MASK_DZ = 0.010          # m: a height step bigger than this between neighbouring pixels separates two regions
MASK_LAB = 20.0          # CIELAB distance from the seed's colour still counted as the same region
MASK_MIN_PX = 30         # px: a smaller region is noise
MASK_MAX = 0.30          # m: a wider region is not one object (a merge with the table edge, an arm, ...)


def mask_region(obs: RGBDObservation, u: float, v: float):
    """Generic segmentation baseline (`pipeline.geometric_grounding_mode: mask`): (position, axis, region mask) of the
    region the pixel lands on, or None. It knows nothing about any object or part; the steps are:

      1. height map from depth (table = 0); pixels between MIN_H and MAX_H are "above the table";
      2. smooth = above-table pixels with no height step larger than MASK_DZ to any 4-neighbour (depth edges, which
         also carry blended colours, are left out); seed = the smooth pixel nearest to (u, v), at most SEED_PX away
         (none: None); seed colour = median CIELAB colour of the smooth pixels in the 5x5 window around it;
      3. candidates = smooth pixels whose colour is within MASK_LAB of the seed colour;
      4. region = the 4-connected component of the candidates containing (or, failing that, nearest to) the seed;
         rejected (None) if it has fewer than MASK_MIN_PX pixels, touches the image border or spans more than MASK_MAX;
      5. top surface = region pixels within TOP_TOL of the region's 95th-percentile height z_top;
         position = mean x, y of the top-surface pixels on the plane z = z_top, at height z_top;
      6. axis = principal horizontal axis (largest-eigenvalue eigenvector of the x, y covariance) of the top surface.
    """
    if obs.depth is None:
        return None
    h, w = obs.depth.shape
    z = _height(obs)
    step = np.zeros((h, w), bool)
    dx = np.abs(np.diff(z, axis=1)) > MASK_DZ
    dy = np.abs(np.diff(z, axis=0)) > MASK_DZ
    step[:, 1:] |= dx
    step[:, :-1] |= dx
    step[1:] |= dy
    step[:-1] |= dy
    smooth = (z > MIN_H) & (z < MAX_H) & ~step
    ys, xs = np.nonzero(smooth)
    if len(ys) == 0:
        return None
    d2 = (xs - u) ** 2 + (ys - v) ** 2
    k = int(np.argmin(d2))
    if d2[k] > SEED_PX ** 2:
        return None
    sy, sx = int(ys[k]), int(xs[k])
    lab = cv2.cvtColor(np.ascontiguousarray(obs.rgb[..., :3]), cv2.COLOR_RGB2LAB).astype(np.float32)
    win = (slice(max(0, sy - 2), sy + 3), slice(max(0, sx - 2), sx + 3))
    seed_col = np.median(lab[win][smooth[win]], axis=0)
    cand = smooth & (np.linalg.norm(lab - seed_col, axis=2) < MASK_LAB)
    n, cc = cv2.connectedComponents(cand.astype(np.uint8), connectivity=4)
    if n < 2:
        return None
    cy, cx = np.nonzero(cand)
    j = int(np.argmin((cx - sx) ** 2 + (cy - sy) ** 2))
    if (cx[j] - sx) ** 2 + (cy[j] - sy) ** 2 > SEED_PX ** 2:
        return None
    region = cc == cc[cy[j], cx[j]]
    if region.sum() < MASK_MIN_PX or region[0].any() or region[-1].any() or region[:, 0].any() or region[:, -1].any():
        return None
    z_top = float(np.percentile(z[region], 95))
    ry, rx = np.nonzero(region)
    if np.ptp(to_plane(obs, np.stack([rx, ry], 1).astype(float), z_top), axis=0).max() > MASK_MAX:
        return None
    ty, tx = np.nonzero(region & (z > z_top - TOP_TOL))
    xy = to_plane(obs, np.stack([tx, ty], 1).astype(float), z_top)
    c = xy.mean(axis=0)
    axis = None
    if len(xy) >= 3:
        vals, vecs = np.linalg.eigh(np.cov((xy - c).T))
        axis = np.array([*vecs[:, int(np.argmax(vals))], 0.0])
    return np.array([*c, z_top]), axis, region
