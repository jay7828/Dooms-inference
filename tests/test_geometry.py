"""Geometric grounding on a synthetic top-down depth image: a square ring with a handle, a post and a cube."""
import numpy as np
import pytest

from dooms.controllers.base import Keypoint
from dooms.perception import geometry as g
from dooms.perception.camera import CameraParams, RGBDObservation
from dooms.perception.keypoints import snap_to_face_centre

CAM_Z = 1.2


def scene(noise=0.0):
    n, f = 512, 560.0
    T = np.eye(4)
    T[2, 3] = CAM_Z                                      # looking straight down, x right, y up
    cam = CameraParams("scene", n, n, f, f, (n - 1) / 2, (n - 1) / 2, T)
    z = np.zeros((n, n))
    vs, us = np.mgrid[0:n, 0:n]

    def box(x0, x1, y0, y1, h):
        d = CAM_Z - h
        x, y = (us - cam.cx) / f * d, -(vs - cam.cy) / f * d
        z[(x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)] = h

    box(-0.044, 0.044, -0.044, 0.044, 0.02)               # frame ...
    d = CAM_Z - 0.02
    x, y = (us - cam.cx) / f * d, -(vs - cam.cy) / f * d
    z[(abs(x) < 0.0225) & (abs(y) < 0.0225)] = 0.0        # ... with a hole
    box(0.044, 0.094, -0.016, 0.016, 0.02)                # handle along +x
    box(-0.216, -0.184, -0.016, 0.016, 0.13)              # post
    box(0.18, 0.22, 0.18, 0.22, 0.04)                     # cube
    depth = (CAM_Z - z).astype(np.float32)
    if noise:
        depth += np.random.default_rng(0).normal(0, noise, depth.shape).astype(np.float32)
    return RGBDObservation(np.zeros((n, n, 3), np.uint8), depth, cam)


def px(obs, p):
    return g.to_pixel(obs, np.array([p], float))[0]


@pytest.mark.parametrize("noise", [0.0, 0.0015])
def test_opening_post_and_grasp_from_bad_pixels(noise):
    obs = scene(noise)
    c, _, sym = g.opening_centre(obs, *px(obs, [0.035, 0.03, 0.02]))
    assert np.linalg.norm(c[:2]) < 0.003 and abs(c[2] - 0.02) < 0.004 and sym == 90.0
    c, _, _ = g.post_top(obs, *px(obs, [-0.186, 0.012, 0.13]))
    assert np.linalg.norm(c[:2] - [-0.2, 0]) < 0.004
    p, axis = g.graspable_spot(obs, *px(obs, [-0.03, 0.03, 0.02]), [-0.03, 0.03])      # pointed at the frame
    assert 0.05 < p[0] < 0.09 and abs(p[1]) < 0.004                                   # -> the handle
    assert abs(axis[0]) > 0.98


def test_snap_to_cube_centre_but_never_to_table_in_a_hole():
    obs = scene()
    up = np.array([0, 0, 1.0])
    bad = np.array([0.214, 0.187, 0.04])
    k = snap_to_face_centre(obs, Keypoint("cube_top", bad, up), *px(obs, bad))
    assert np.linalg.norm(k.pos - [0.2, 0.2, 0.04]) < 0.003
    hole = Keypoint("nut_top", np.array([0.005, 0.0, 0.0]), up)
    assert snap_to_face_centre(obs, hole, *px(obs, hole.pos)) is hole


def test_nothing_to_measure_returns_none():
    obs = scene()
    assert g.top_layer(obs, *px(obs, [-0.1, 0.25, 0.0])) is None
    assert g.opening_centre(obs, *px(obs, [0.2, 0.2, 0.04])) is None


def test_mask_region_is_generic_and_colour_cut():
    """Mask baseline: the region under the pixel, cut by colour and height steps; centroid on its top, principal axis."""
    obs = scene()
    rgb = np.full(obs.rgb.shape, 200, np.uint8)
    p = g.points_world(obs, *np.nonzero(np.ones(obs.depth.shape, bool))[::-1]).reshape(*obs.depth.shape, 3)
    handle = (p[..., 0] > 0.044) & (p[..., 0] < 0.094) & (np.abs(p[..., 1]) < 0.016) & (p[..., 2] > 0.01)
    rgb[(p[..., 2] > 0.01) & ~handle] = (150, 40, 40)          # frame, post, cube: red
    rgb[handle] = (40, 40, 150)                                  # handle: blue
    obs = RGBDObservation(rgb, obs.depth, obs.camera)
    pos, axis, region = g.mask_region(obs, *px(obs, [0.07, 0.005, 0.02]))     # on the handle -> the handle alone
    assert np.linalg.norm(pos[:2] - [0.069, 0.0]) < 0.004 and abs(pos[2] - 0.02) < 0.004
    assert abs(axis[0]) > 0.98 and region.sum() > 50
    pos, _, _ = g.mask_region(obs, *px(obs, [-0.2, 0.0, 0.13]))               # post: its top face
    assert np.linalg.norm(pos[:2] - [-0.2, 0]) < 0.004 and abs(pos[2] - 0.13) < 0.004
    pos, _, _ = g.mask_region(obs, *px(obs, [0.21, 0.19, 0.04]))              # cube, pixel off-centre: its centre
    assert np.linalg.norm(pos[:2] - [0.2, 0.2]) < 0.003
    assert g.mask_region(obs, *px(obs, [-0.3, 0.3, 0.0])) is None             # bare table: nothing
