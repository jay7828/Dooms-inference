#!/usr/bin/env python
"""Phase 2 step A: can Dooms' controllers physically insert the nut onto the peg? (dev only, no model calls)

A hand-written plan in the agents' own vocabulary: grasp the handle, carry the HOLE CENTRE (attached at grasp, 5.4 cm
from the fingers) over the peg top, square the gripper to the peg, lower until the nut is near the table, release,
retract. Keypoints are true positions projected into the CaP-X camera (+ pixel noise) and lifted back by the real
vision code. CaP-X's task_completed() judges.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/insertion_check.py --episodes 10 --noise 0
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import imageio
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(Path(__file__).parent))

from adapter_check import project  # noqa: E402
from dooms.config import deep_update, load_config  # noqa: E402
from dooms.execution.compiler import compile_subtask  # noqa: E402
from dooms.execution.runtime import Runtime  # noqa: E402
from dooms.llm.schemas import ControllerSpec as C, SkillRecipe  # noqa: E402
from dooms.perception.keypoint_store import KeypointStore  # noqa: E402
from dooms.perception.backproject import pixel_ray  # noqa: E402
from dooms.controllers.base import Keypoint  # noqa: E402
from dooms.perception import geometry  # noqa: E402
from dooms.perception.keypoints import lift_pixel  # noqa: E402
from dooms.sim.capx_robosuite import CapxRobosuiteEnv, StepBudgetExhausted, make_task  # noqa: E402

H, HOLE, PEG = "nut_handle_top", "nut_hole_center", "peg_top"
import os
SLIDE = float(os.environ.get("SLIDE", "-0.105"))   # hole-centre target below the peg top (m)
COMPLY = os.environ.get("COMPLY", "1") == "1"       # slide down with Comply on x, y instead of a stiff x, y target
GEOM = os.environ.get("GEOM", "0") == "1"            # measure opening / post top / grasp spot from depth
REOBSERVE = os.environ.get("REOBSERVE", "1") == "1"  # look again at the held hole after the lift


def xyz(src, tgt, names, stage=0):
    return [C(type="PosAlign", source=src, target=tgt, axis=a, param=names[a], stage=stage) for a in "xyz" if a in names]


DOWN = lambda k: C(type="AxisAlign", source="eef_z", target="world_z", param="o_theta", priority=2)
PLAN = [  # (name, controllers, values)
    ("approach handle", xyz("eef_tcp", H, {"x": "ox", "y": "oy", "z": "oz"}) + [DOWN(H),
        C(type="YawAlign", source="eef_y", target=f"{H}_axis", param="yaw", priority=2), C(type="Gripper", action="open")],
     {"ox": 0, "oy": 0, "oz": 0.10, "o_theta": 180, "yaw": 90}),
    ("grasp handle", xyz("eef_tcp", H, {"x": "ox", "y": "oy", "z": "od"}) + [DOWN(H),
        C(type="YawAlign", source="eef_y", target=f"{H}_axis", param="yaw", priority=2), C(type="Gripper", action="close", stage=1)],
     {"ox": 0, "oy": 0, "od": -0.008, "o_theta": 180, "yaw": 90}),
    ("lift", xyz(H, H, {"x": "ox", "y": "oy", "z": "oz"}) + [DOWN(H)], {"ox": 0, "oy": 0, "oz": 0.20, "o_theta": 180}),
    ("hole over peg", xyz(HOLE, PEG, {"x": "ox", "y": "oy", "z": "oz"}) + [DOWN(PEG),
        C(type="YawAlign", source="eef_y", target=f"{PEG}_axis", param="yaw", priority=2)],
     {"ox": 0, "oy": 0, "oz": 0.06, "o_theta": 180, "yaw": 0}),
    ("slide down the peg", ([C(type="Insert", source=HOLE, target=PEG, param="oz")] if COMPLY
                            else xyz(HOLE, PEG, {"x": "ox", "y": "oy", "z": "oz"})) + [DOWN(PEG),
        C(type="YawAlign", source="eef_y", target=f"{PEG}_axis", param="yaw", priority=2)],
     {"ox": 0, "oy": 0, "oz": SLIDE, "o_theta": 180, "yaw": 0, "k": float(os.environ.get("COMPLY_GAIN", "0.01"))}),
    ("release and retract", [C(type="Gripper", action="open")] + xyz("eef_tcp", "eef_tcp", {"z": "oz"}, stage=1),
     {"oz": 0.15}),
]


def run_episode(env, cfg, seed: int, noise: float, out: Path) -> dict:
    rng = np.random.default_rng(seed)
    env.reset(seed)
    env.record = True
    runtime = Runtime(env, cfg, env.q_home)
    obs = env.render("scene")
    store, err = KeypointStore(), {}
    for n in (H, HOLE, PEG):
        gt, _ = env.gt_keypoint(n)
        u, v = project(obs.camera, gt)
        kp = lift_pixel(obs, n, u + rng.normal(0, noise), v + rng.normal(0, noise))
        if GEOM:
            pu, pv = project(obs.camera, gt)
            pu, pv = pu + rng.normal(0, noise), pv + rng.normal(0, noise)
            m = (geometry.opening_centre(obs, pu, pv) if n == HOLE else geometry.post_top(obs, pu, pv) if n == PEG
                 else geometry.graspable_spot(obs, pu, pv, geometry.to_plane(obs, np.array([[pu, pv]]), 0.02)[0]))
            if m is not None:
                kp = Keypoint(n, m[0], np.array([0, 0, 1.0]), m[1], m[2] if len(m) > 2 else 180.0)
        elif n != HOLE:          # the hole centre has no surface of its own: use the true point's height (dev only)
            kp.axis, kp.axis_sym = env.gt_axis(n)[0], (180.0 if n == H else 90.0)   # handle: 5 x 3.2 cm rectangle
        store.update({n: kp})
        err[n] = round(float(np.linalg.norm(kp.pos - gt)) * 1000, 1)

    def stage_done(stage):
        acts = [c.action for c in stage if c.name == "Gripper"]
        if "close" in acts and env.state().gripper_width > 0.008:
            store.on_grasp([H], env.state())
            store.on_grasp([HOLE], env.state(), radius=0.15)
        elif "open" in acts:
            store.on_release(env.state())

    reason = "ok"
    try:
        for i, (name, ctl, vals) in enumerate(PLAN, 1):
            script = compile_subtask(SkillRecipe(subtask_id=i, keypoints=[], controllers=ctl, params=[]), name, vals)
            res = runtime.run_subtask(script, lambda: store.snapshot([H, HOLE, PEG], env.state()), on_stage_done=stage_done)
            if not res.success:
                reason = f"{name}: {res.reason[:120]}"
                break
            if name == "lift" and REOBSERVE:       # look again at the held hole: ray through its pixel, at its height
                s = env.state()
                tracked = store.snapshot([HOLE], s)[HOLE].pos
                o2 = env.render("scene")
                u, v = project(o2.camera, env.gt_keypoint(HOLE)[0])
                origin, ray = pixel_ray(o2.camera, u + rng.normal(0, noise), v + rng.normal(0, noise))
                pos = origin + ray * (tracked[2] - origin[2]) / ray[2]
                if GEOM:
                    q = geometry.held_opening_centre(o2, *project(o2.camera, tracked), float(tracked[2]))
                    err["held_measured"] = q is not None
                    pos = tracked if q is None else q
                err["held_hole_mm"] = round(float(np.linalg.norm((pos - env.gt_keypoint(HOLE)[0])[:2])) * 1000, 1)
                err["reobserve_correction"] = round(store.reattach(HOLE, pos, s) * 1000, 1)
        runtime.hold(0.5)
    except StepBudgetExhausted as e:
        reason = str(e)
    ok = env.task_completed()
    if not ok and env.frames:
        imageio.mimsave(out / f"fail_nut_{seed}.mp4", env.frames, fps=10, macro_block_size=1)
    return {"seed": seed, "success": ok, "reason": reason, "steps": env.steps, "err_mm": err}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=10)
    ap.add_argument("--noise", type=float, default=0.0)
    a = ap.parse_args()
    spec = yaml.safe_load((ROOT / "configs" / "capgym" / "robosuite.yaml").read_text())["tasks"]["nut_assembly"]
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]}})
    env = CapxRobosuiteEnv(spec["env_class"], make_task("nut_assembly", spec["instruction"]), cfg, spec["max_steps"],
                           spec["privileged"], dev_ground_truth=True)
    out = ROOT / "runs" / "capgym_insertion"
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for s in range(1000, 1000 + a.episodes):
        t0 = time.time()
        r = run_episode(env, cfg, s, a.noise, out)
        r["wall_s"] = round(time.time() - t0, 1)
        rows.append(r)
        print(json.dumps(r), flush=True)
    print(f"\nnut insertion: {sum(r['success'] for r in rows)}/{len(rows)} solved")
    return 0


if __name__ == "__main__":
    sys.exit(main())
