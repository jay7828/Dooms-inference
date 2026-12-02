"""Camera self-calibration from the robot's own motion: no markers, no model calls.

A camera that was bumped or moved no longer matches its stored pose, and every 3D point grounded through it lands in
the wrong place. The robot can measure the pose again by itself: it moves its closed gripper, pointing down, to a few
known positions (its kinematics say exactly where the fingertips are), and at each one the depth image is compared
with a reference image taken with the arm out of view. The new blob is the arm; its lowest slab (lowest along the
table's normal, which the depth image also gives) is the fingertips. Pairs (fingertip seen in camera coordinates,
fingertip known in the robot frame) give the camera pose by a rigid fit (Kabsch).

Only the intrinsics are trusted (they do not change when a camera is moved).
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .backproject import points_world
from .camera import CameraParams, RGBDObservation

DIFF = 0.01          # m: a pixel belongs to the arm if it came this much closer than in the reference image
SLAB = 0.008         # m: thickness of the lowest slab of the arm blob taken as the fingertips
MIN_PIXELS = 30
OPEN_PX = 7          # px: morphological opening removes structures thinner than this (cables, rendered guide lines)


@dataclass
class CalibrationResult:
    T_world_cam: np.ndarray       # 4x4, robot frame <- camera
    rms: float                    # m, fit residual
    n_points: int
    residuals: list
    seen: np.ndarray | None = None      # fingertip centres in camera coordinates
    known: np.ndarray | None = None     # ... and where the robot put them (robot frame, tip_offset included)


def _cam_points(obs: RGBDObservation, mask: np.ndarray) -> np.ndarray:
    """Points of the masked pixels in camera coordinates (intrinsics only)."""
    vs, us = np.nonzero(mask)
    cam = CameraParams(obs.camera.name, obs.camera.width, obs.camera.height, obs.camera.fx, obs.camera.fy,
                       obs.camera.cx, obs.camera.cy, np.eye(4))
    return points_world(RGBDObservation(obs.rgb, obs.depth, cam), us, vs)


def table_up(obs: RGBDObservation, iters: int = 300, tol: float = 0.004, seed: int = 0) -> np.ndarray:
    """Unit normal of the dominant plane (the table) in camera coordinates, pointing toward the camera (RANSAC)."""
    pts = _cam_points(obs, obs.depth > 0)
    rng = np.random.default_rng(seed)
    sub = pts[rng.choice(len(pts), min(len(pts), 20000), replace=False)]
    best, best_n = 0, None
    for _ in range(iters):
        a, b, c = sub[rng.choice(len(sub), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        k = int((np.abs((sub - a) @ n) < tol).sum())
        if k > best:
            best, best_n, p0 = k, n, a
    inl = sub[np.abs((sub - p0) @ best_n) < tol]           # refine on the inliers
    c0 = inl.mean(axis=0)
    n = np.linalg.svd(inl - c0)[2][-1]
    return n if float(n @ -c0) > 0 else -n                   # camera sits at the origin: the normal faces it


def fingertip_in_camera(ref: RGBDObservation, obs: RGBDObservation, up: np.ndarray) -> np.ndarray | None:
    """Centre of the lowest slab of what appeared since the reference image (the arm), camera coordinates."""
    d0 = np.where(ref.depth > 0, ref.depth, np.inf)
    mask = (obs.depth > 0) & (d0 - obs.depth > DIFF)
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((OPEN_PX, OPEN_PX), np.uint8)) > 0
    if mask.sum() < MIN_PIXELS:
        return None
    pts = _cam_points(obs, mask)
    h = pts @ up
    low = np.percentile(h, 1.0)
    tip = pts[h < low + SLAB]
    return tip.mean(axis=0) if len(tip) >= 5 else None


def kabsch(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    """4x4 T with dst ~= R src + t (least squares)."""
    cs, cd = src.mean(axis=0), dst.mean(axis=0)
    U, _, Vt = np.linalg.svd((src - cs).T @ (dst - cd))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, cd - R @ cs
    return T


def default_targets() -> list[np.ndarray]:
    """Fingertip positions (robot frame: x forward, y left, z up from the table) spread over the workspace."""
    return [np.array([x, y, z]) for z in (0.10, 0.22) for x in (0.40, 0.55, 0.70) for y in (-0.15, 0.0, 0.15)]


def calibrate(robot, runtime, render, targets=None, tip_offset=np.zeros(3)) -> CalibrationResult:
    """Move the closed, downward-pointing gripper to each target and fit the camera pose.

    robot: RobotInterface; runtime: execution.Runtime; render(): current RGBDObservation of the camera to calibrate.
    tip_offset: robot-frame offset from the TCP to the centre of the fingertips' lowest slab (a gripper constant).
    The robot must start at its home pose with the arm out of the camera's view."""
    from ..controllers.axis_align import AxisAlign
    from ..controllers.base import Keypoint
    from ..controllers.pos_align import PosAlign
    from ..execution.compiler import SubtaskScript

    ref = render()
    up = table_up(ref)
    seen, known = [], []
    for p in targets or default_targets():
        kp = {"cal": Keypoint("cal", np.asarray(p, float), np.array([0.0, 0.0, 1.0]))}
        stage = [PosAlign("eef_tcp", "cal", ax, 0.0, 1, 0) for ax in "xyz"] + \
                [AxisAlign("eef_z", "world_z", np.pi, 2, 0)]
        robot.set_gripper(0.0)
        res = runtime.run_subtask(SubtaskScript(0, "calibration move", [stage], {}), kp)
        runtime.hold(0.3)
        if not res.success:
            continue
        tip = fingertip_in_camera(ref, render(), up)
        if tip is not None:
            seen.append(tip)
            known.append(robot.state().tcp_pos + tip_offset)
    runtime.go_home()
    if len(seen) < 4:
        raise RuntimeError(f"self-calibration: only {len(seen)} usable views of the gripper")
    seen, known = np.array(seen), np.array(known)
    T = kabsch(seen, known)
    # one robust pass: drop views more than 2.5x the median residual off (a finger hidden, a stray blob) and refit
    r = np.linalg.norm((seen @ T[:3, :3].T + T[:3, 3]) - known, axis=1)
    keep = r < max(2.5 * np.median(r), 0.01)
    if keep.sum() >= 4 and not keep.all():
        seen, known = seen[keep], known[keep]
        T = kabsch(seen, known)
    r = np.linalg.norm((seen @ T[:3, :3].T + T[:3, 3]) - known, axis=1)
    return CalibrationResult(T, float(np.sqrt(np.mean(r ** 2))), len(seen), [round(float(x), 4) for x in r], seen, known)
