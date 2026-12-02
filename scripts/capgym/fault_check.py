#!/usr/bin/env python
"""Does the robot notice and repair a failed placement? (dev only, no model calls)

Saved Claude plans for cube_stack; pointing = true positions + pixel noise (so a second look is possible). With --fault 1
the placed cube is knocked onto the table right after the first release. CaP-X judges."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "scripts" / "capgym")]
from adapter_check import project  # noqa: E402
from replay import ReplayPipeline  # noqa: E402
from dooms.config import deep_update, load_config  # noqa: E402
from dooms.llm.base import Usage  # noqa: E402
from dooms.llm.scripted import ScriptedLLM  # noqa: E402
from dooms.sim.capx_robosuite import CapxRobosuiteEnv, make_task  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--fault", type=int, default=1)
ap.add_argument("--verify", type=int, default=1)
ap.add_argument("--noise", type=float, default=6.0)
ap.add_argument("--episodes", type=int, default=20)
a = ap.parse_args()
spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"]["cube_stack"]
cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]}, "pipeline": {
    "wrist_refine": False, "skill_library_dir": None, "record_video": False, "verify_release": bool(a.verify), "refine_iters": 0}})
task = make_task("cube_stack", spec["instruction"])
env = CapxRobosuiteEnv(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"])
rng = np.random.default_rng(1)
ok = caught = n = 0
for ep in sorted((ROOT / "runs/capgym_robosuite/public-v4/cube_stack").glob("ep*")):
    f = ep / "plan_0.json"
    if not f.exists():
        continue
    plan = json.loads(f.read_text())
    names = {k["name"] for r in plan["recipes"]["recipes"] for k in r["keypoints"]}
    if not names <= {"red_cube_top", "green_cube_top"} or any("ush" in s["name"] for s in plan["subtasks"]["subtasks"]):
        continue
    if n >= a.episodes:
        break
    env.reset(5000 + n)
    rs = env.capx.robosuite_env
    p = ReplayPipeline(env, ScriptedLLM.__new__(ScriptedLLM), cfg, task)
    p.llm.usage = Usage()
    p.load(ep)

    def point(image, reqs, grid, label, extra="", env=env, rs=rs):
        obs, out = env.render(), {}
        for r in reqs:
            body = rs.cubeA_body_id if "red" in r.name else rs.cubeB_body_id
            t = env.to_frame(env.d.xpos[body]) + [0, 0, env._half_height(body)]
            u, v = project(obs.camera, t)
            out[r.name] = (u + rng.normal(0, a.noise), v + rng.normal(0, a.noise), True)
        return out

    p.grounder._point = point
    injected = [False]
    orig = p._verify_release

    def verify(recipes, i, p=p, rs=rs, injected=injected, orig=orig):
        if a.fault and not injected[0]:
            injected[0] = True
            j = rs.sim.model.body_jntadr[rs.cubeA_body_id]
            q = env.m.jnt_qposadr[j]
            away = env.d.xpos[rs.cubeB_body_id][:2] + np.array([-0.11, 0.0])
            env.d.qpos[q:q + 3] = [*away, env.o[2] + 0.021]
            env.d.qpos[q + 3:q + 7] = [1, 0, 0, 0]
            env.d.qvel[env.m.jnt_dofadr[j]:env.m.jnt_dofadr[j] + 6] = 0
            mujoco.mj_forward(env.m, env.d)
            p.runtime.hold(0.3)
        return orig(recipes, i)

    p._verify_release = verify
    res = p.run(5000 + n, reset=False)
    done = bool(env.task_completed())
    n += 1
    ok += done
    caught += any("after release" in s["verdict"] for s in res.subtask_log)
    print(n, done, "caught" if any("after release" in s["verdict"] for s in res.subtask_log) else "-", "steps", env.steps, res.error[:90], flush=True)
print(f"fault={a.fault} verify={a.verify}: solved {ok}/{n}, release problem reported in {caught}/{n}")
