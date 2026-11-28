#!/usr/bin/env python
"""Gate G1: test the CaP-Gym robosuite adapter without any model calls (dev only, never a benchmark result).

The planner is Dooms' scripted reference plan. "Pointing" is the true keypoint projected into the CaP-X camera image
plus pixel noise, then lifted back to 3D by the real vision code (depth + camera calibration), so this exercises the
camera, frames, Jacobian, joint control, gripper and force sensing of the adapter. CaP-X's task_completed() judges.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/adapter_check.py --task cube_stack --episodes 5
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

from dooms.agents.parameter_setter import ParameterSetter  # noqa: E402
from dooms.config import deep_update, load_config  # noqa: E402
from dooms.execution.compiler import compile_subtask  # noqa: E402
from dooms.execution.runtime import Runtime  # noqa: E402
from dooms.llm.scripted import reference_plan  # noqa: E402
from dooms.monitor import Monitor  # noqa: E402
from dooms.perception.keypoint_store import KeypointStore  # noqa: E402
from dooms.perception.keypoints import lift_pixel  # noqa: E402
from dooms.sim.capx_robosuite import CapxRobosuiteEnv, StepBudgetExhausted, make_task  # noqa: E402

# task -> (keypoints, (object, destination), subtasks to run)
SETUPS = {
    "cube_lifting": ({"cube_red_top": "top of the red cube"}, ("cube_red", "table"), [1, 2, 3]),
    "cube_stack": ({"cube_red_top": "top of the red cube", "cube_green_top": "top of the green cube"},
                   ("cube_red", "cube_green"), [1, 2, 3, 4, 5, 6]),
}


def project(cam, p: np.ndarray) -> tuple[float, float]:
    q = np.linalg.inv(cam.T_world_cam) @ np.append(p, 1.0)
    return cam.cx + cam.fx * q[0] / -q[2], cam.cy - cam.fy * q[1] / -q[2]


def run_episode(env: CapxRobosuiteEnv, cfg: dict, task, pair, subtasks, seed: int, noise_px: float, out: Path) -> dict:
    rng = np.random.default_rng(seed)
    env.reset(seed)
    env.record = True
    dec, recipes, params = reference_plan(task, pair=pair, profile=env.profile)
    runtime = Runtime(env, cfg, env.q_home)
    runtime.go_home()                       # as the benchmark runner does: ready pose first, then look
    obs = env.render("scene")
    store = KeypointStore()
    err = {}
    for name in task.keypoints:
        gt, _ = env.gt_keypoint(name)
        u, v = project(obs.camera, gt)
        u, v = u + rng.normal(0, noise_px), v + rng.normal(0, noise_px)
        kp = lift_pixel(obs, name, u, v)
        store.update({name: kp})
        err[name] = round(float(np.linalg.norm(kp.pos - gt)) * 1000, 1)
    monitor = Monitor(env.profile.grasp_min_width)

    def stage_done(stage):
        acts = [c.action for c in stage if c.name == "Gripper"]
        if "close" in acts and env.state().gripper_width >= monitor.min_grasp_width:
            store.on_grasp(list(store.kps), env.state())
        elif "open" in acts:
            store.on_release(env.state())

    reason = "ok"
    try:
        for r in recipes.recipes:
            if r.subtask_id not in subtasks:
                continue
            script = compile_subtask(r, f"subtask {r.subtask_id}", ParameterSetter.values_for(params, r.subtask_id))
            names = list(task.keypoints)
            res = runtime.run_subtask(script, lambda: store.snapshot(names, env.state()), on_stage_done=stage_done)
            if not res.success:
                reason = f"subtask {r.subtask_id}: {res.reason}"
                break
        runtime.hold(0.5)
    except StepBudgetExhausted as e:
        reason = str(e)
    ok = env.task_completed()
    if not ok and env.frames:
        imageio.mimsave(out / f"fail_{task.name}_{seed}.mp4", env.frames, fps=10, macro_block_size=1)
    return {"task": task.name, "seed": seed, "success": ok, "reason": reason, "steps": env.capx._sim_step_count,
            "grounding_err_mm": err}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", choices=sorted(SETUPS), required=True)
    ap.add_argument("--episodes", type=int, default=5)
    ap.add_argument("--noise", type=float, default=6.0, help="pointing noise in pixels")
    a = ap.parse_args()
    spec = yaml.safe_load((ROOT / "configs" / "capgym" / "robosuite.yaml").read_text())["tasks"][a.task]
    kps, pair, subtasks = SETUPS[a.task]
    task = make_task(a.task, spec["instruction"], kps)
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]},
                                      "pipeline": {"wrist_refine": False, "skill_library_dir": None}})
    env = CapxRobosuiteEnv(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"], dev_ground_truth=True)
    out = ROOT / "runs" / "capgym_g1"
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for s in range(1000, 1000 + a.episodes):           # dev seeds only
        t0 = time.time()
        row = run_episode(env, cfg, task, pair, subtasks, s, a.noise, out)
        row["wall_s"] = round(time.time() - t0, 1)
        rows.append(row)
        print(json.dumps(row), flush=True)
    k = sum(r["success"] for r in rows)
    print(f"\n{a.task}: {k}/{len(rows)} solved")
    with open(out / f"{a.task}.jsonl", "a") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
