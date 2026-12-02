#!/usr/bin/env python
"""Pointing-error study (docs/study/pointing-error-plan.md): success vs pixel noise, geometry on or off. No model calls.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/pointing_study.py --tasks cube_stack --episodes 40
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(Path(__file__).parent))

import plan_check as PC  # noqa: E402
from dooms.config import deep_update, load_config  # noqa: E402
from dooms.perception.geometry import to_plane  # noqa: E402
from dooms.sim.capx_robosuite import make_env, make_pipeline, make_task  # noqa: E402
from plan_check import DOWN, G, P, XYZ, YAW  # noqa: E402

F = dict(type="Force", axis="-z", param="press", priority=1, stage=0)
RETRACT = [G("open", 0, 0), P("eef_tcp", "eef_tcp", "z", "lift", 0, 1)]


def pick(k, yaw=True, along=None):
    y = [YAW("eef_y", along or f"{k}_axis", "q")] if yaw else []
    return [(f"Approach {k}", XYZ("eef_tcp", k, z="hover") + [DOWN()] + y),
            (f"Grasp {k}", XYZ("eef_tcp", k, z="depth") + [DOWN()] + y + [G("close", 0, 1)]),
            (f"Lift {k}", [P(k, k, "z", "lift"), DOWN()])]


def place(k, d, yaw=True):
    y = [YAW("eef_y", f"{d}_axis", "q")] if yaw else []
    return [(f"Move {k} over {d}", XYZ(k, d, z="over") + [DOWN()] + y),
            (f"Lower {k} onto {d}", XYZ(k, d)[:2] + [F, DOWN()] + y), ("Release and retract", RETRACT)]


CUBES = {"red_cube_top": "centre of the top face of the red cube", "green_cube_top": "centre of the top face of the green cube"}
V = {"hover": 0.12, "depth": -0.015, "lift": 0.15, "over": 0.10, "press": 3.0, "q": 90.0}
PC.PLANS.update({
    "cube_lifting": ({"red_cube_top": CUBES["red_cube_top"]}, pick("red_cube_top"), V),
    "cube_stack": (CUBES, pick("red_cube_top") + place("red_cube_top", "green_cube_top"), V),
    "cube_restack": ({**CUBES, "table_free_spot": "an empty spot on the table"},
                     pick("green_cube_top") + place("green_cube_top", "table_free_spot", yaw=False)
                     + pick("red_cube_top") + place("red_cube_top", "green_cube_top"), V),
    "nut_assembly": ({"nut_handle": "the middle of the brown nut's handle", "nut_hole_center": "the centre of the brown nut's hole",
                      "peg_top": "the centre of the top face of the brown square peg"},
                     pick("nut_handle", along="nut_hole_center__to__nut_handle")
                     + [("Carry the hole over the peg", XYZ("nut_hole_center", "peg_top", z="above") + [DOWN(), YAW("eef_y", "peg_top_axis", "zero")]),
                        ("Insert", [dict(type="Insert", source="nut_hole_center", target="peg_top", param="sink", priority=1, stage=0), DOWN(),
                                    YAW("eef_y", "peg_top_axis", "zero")]),
                        ("Release and retract", RETRACT)],
                     {**V, "depth": -0.008, "lift": 0.20, "above": 0.06, "sink": -0.2}),
})
# two arms: finger directions and grip depths are in the plan, so that geometry OFF is a fair condition
k, steps, v = PC.PLANS["two_arm_lift"]
for i in (0, 1):
    steps[i] = (steps[i][0], steps[i][1] + [YAW("eef_y", "handle0_bar__to__handle1_bar", "zero", a) for a in (0, 1)])
v.update(q=90.0, depth=-0.018)
k, steps, v = PC.PLANS["two_arm_handover"]
AX = "hammer_grip__to__hammer_free_end"
for i in (0, 1):
    steps[i] = (steps[i][0], steps[i][1] + [YAW("eef_y", AX, "q")])
steps[1] = (steps[1][0], [dict(c, param="depth0") if c.get("param") == "depth" else c for c in steps[1][1]])
v.update(q=90.0, depth=-0.017, depth0=-0.034)

BODY = {"red_cube_top": ("cube_main", "cubeA_main"), "green_cube_top": ("cubeB_main",)}
old_truth = PC.truth


def truth(env, name):
    m, d = env.m, env.d
    has = lambda kind, n: mujoco.mj_name2id(m, kind, n) >= 0
    if name in BODY:
        b = next(x for x in BODY[name] if has(mujoco.mjtObj.mjOBJ_BODY, x))
        i = m.body(b).id
        return env.to_frame(d.xpos[i]) + [0, 0, env._half_height(i)]
    if name == "table_free_spot":                     # 15 cm nearer the middle of the workspace than the red cube
        r = truth(env, "red_cube_top")
        s = np.array([0.0, -0.15 if r[1] > 0 else 0.15])
        return np.array([*(r[:2] + s), 0.0])
    if name == "nut_handle":
        return env.to_frame(d.site_xpos[m.site("SquareNut_handle_site").id]) + [0, 0, 0.01]
    if name == "nut_hole_center":
        return env.to_frame(d.site_xpos[m.site("SquareNut_center_site").id])
    if name == "peg_top":
        return env.to_frame(d.xpos[m.body("peg1").id]) + [0, 0, 0.10]
    return old_truth(env, name)


PC.truth = truth


def degrade(env, depth_mm: float, cam_deg: float, cam_mm: float, rng) -> None:
    """Sensor errors the pipeline is not told about: depth noise (independent per pixel, the same for repeated looks at an
    unchanged scene) and a camera pose error (fixed for the episode). The stand-in still points at the true pixel."""
    cls = type(env)
    env.camera_pose_override = None
    env.clean_render = lambda camera="scene", **k: cls.render(env, camera, **k)
    ax = rng.normal(size=3)
    ax /= np.linalg.norm(ax)
    t = rng.normal(size=3)
    t *= cam_mm / 1000 / np.linalg.norm(t)
    T = env._camera_pose()
    R, K = np.zeros(9), np.zeros(4)
    mujoco.mju_axisAngle2Quat(K, ax, np.deg2rad(cam_deg))
    mujoco.mju_quat2Mat(R, K)
    bad = T.copy()
    bad[:3, :3] = R.reshape(3, 3) @ T[:3, :3]
    bad[:3, 3] = T[:3, 3] + t
    seed = int(rng.integers(1 << 30))

    def render(camera="scene", **kw):
        env.camera_pose_override = None
        obs = cls.render(env, camera, **kw)
        if cam_deg or cam_mm:
            obs = replace(obs, camera=replace(obs.camera, T_world_cam=bad))
        if depth_mm:
            n = np.random.default_rng([seed, env.steps]).normal(0, depth_mm / 1000, obs.depth.shape)
            obs = replace(obs, depth=np.where(obs.depth > 0, obs.depth + n, 0).astype(np.float32))
        return obs
    env.render = render


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tasks", nargs="+", required=True)
    ap.add_argument("--episodes", type=int, default=40)
    ap.add_argument("--sigmas", nargs="+", type=float, default=[0, 2, 4, 6, 8])
    ap.add_argument("--geometry", nargs="+", type=int, default=[1, 0])
    ap.add_argument("--depth-mm", type=float, default=0.0)
    ap.add_argument("--cam-deg", type=float, default=0.0)
    ap.add_argument("--cam-mm", type=float, default=0.0)
    ap.add_argument("--out", default="runs/study/pointing")
    a = ap.parse_args()
    out = ROOT / a.out
    out.mkdir(parents=True, exist_ok=True)
    specs = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"]
    for name in a.tasks:
        spec, f = specs[name], out / f"{name}.jsonl"
        done = {(r["geometry"], r["sigma"], r["episode"]) for r in map(json.loads, f.read_text().splitlines())} if f.exists() else set()
        task, base = make_task(name, spec["instruction"]), {"sim": {"control_hz": spec["control_freq"]}, "pipeline": {
            "wrist_refine": False, "skill_library_dir": None, "record_video": False}}
        env = make_env(spec["env_class"], task, deep_update(load_config(), base), spec["max_steps"], spec["privileged"])
        for ep in range(a.episodes):                                  # cells interleaved: a stopped run is balanced
            for sigma in a.sigmas:
                for geo in a.geometry:
                    if (geo, sigma, ep) in done:
                        continue
                    t0 = time.time()
                    rec = {"task": name, "geometry": geo, "sigma": sigma, "episode": ep}
                    try:
                        env.__dict__.pop("render", None)
                        env.reset(ep)
                        rng = np.random.default_rng([ep, int(10 * sigma), geo])
                        if a.depth_mm or a.cam_deg or a.cam_mm:
                            degrade(env, a.depth_mm, a.cam_deg, a.cam_mm, np.random.default_rng([ep, 7]))
                        cfg = deep_update(load_config(), deep_update(base, {"pipeline": {"geometric_grounding": bool(geo)}}))
                        p = make_pipeline(env, PC.stand_in(env, name, sigma, rng, workspace=bool(geo)), cfg, task)
                        first: dict = {}
                        og = p.grounder.ground

                        def spy(reqs, obs, heights=None, og=og, first=first, p=p):
                            want = {r.name: truth(env, r.name) for r in reqs}
                            kps = og(reqs, obs, heights) if heights else og(reqs, obs)
                            for n, kp in kps.items():
                                u, vv = p.grounder.last_pixels.get(n, (np.nan, np.nan))
                                pt = to_plane(obs, np.array([[u, vv]], float), float(want[n][2]))[0] if np.isfinite(u) else np.full(2, np.nan)
                                first.setdefault(n, (float(np.linalg.norm(pt - want[n][:2])), float(np.linalg.norm(kp.pos[:2] - want[n][:2]))))
                            return kps
                        p.grounder.ground = spy
                        res = p.run(ep, reset=False)
                        rec |= {"error": res.error[:200], "regrounds": res.regrounds, "replans": res.replans,
                                "pointed_mm": {n: round(1000 * x[0], 1) for n, x in first.items()},
                                "used_mm": {n: round(1000 * x[1], 1) for n, x in first.items()},
                                "failed": [(s["name"], s["verdict"][:80]) for s in res.subtask_log if not s["ok"]][:3]}
                    except Exception as e:  # noqa: BLE001
                        rec["crash"] = f"{type(e).__name__}: {e}"[:200]
                    rec |= {"success": bool(env.task_completed()), "steps": env.steps, "wall_s": round(time.time() - t0, 1)}
                    with open(f, "a") as fh:
                        fh.write(json.dumps(rec) + "\n")
            print(name, "episode", ep, "done", flush=True)
        env.close()


if __name__ == "__main__":
    main()
