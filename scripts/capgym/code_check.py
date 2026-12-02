#!/usr/bin/env python
"""The code-as-policy agent (src/dooms/code_agent.py) with a STAND-IN for the model (dev only, $0): hand-written
programs of the kind the model should write, and pointing at the true features with pixel noise (as in the pointing
study). Checks the API and its plumbing, not whether Claude writes such programs. CaP-X's task_completed() judges.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/code_check.py --tasks cube_stack --episodes 3 --noise 4
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(Path(__file__).parent))

import plan_check as PC  # noqa: E402
import pointing_study  # noqa: E402,F401  (cube / nut ground truth for the stand-in pointer)
from dooms.code_agent import CodeAgentPipeline  # noqa: E402
from dooms.config import deep_update, load_config  # noqa: E402
from dooms.llm.base import MockLLM  # noqa: E402
from dooms.sim.capx_robosuite import make_env, make_task  # noqa: E402

PICK = '''
{v} = locate("{k}", "{d}", grasp=True)
print({v})
open_gripper()
move_to({v}.pos + [0, 0, 0.10], yaw={v}.grasp_yaw)
move_to({v}.pos + [0, 0, -0.015], yaw={v}.grasp_yaw)
w = close_gripper()
print("opening after close", w)
if w < 0.005:
    raise RuntimeError("missed the {k}")
move_to({v}.pos + [0, 0, 0.15], yaw={v}.grasp_yaw)
'''
PLACE = '''
size = {v}.pos[2]
move_to({d}.pos + [0, 0, size + 0.05], yaw={d}.grasp_yaw)
lower_until_contact()
open_gripper()
move_to(tcp() + [0, 0, 0.12])
'''
RED, GREEN = "centre of the top face of the red cube", "centre of the top face of the green cube"
PROGRAMS = {
    "cube_lifting": PICK.format(v="red", k="red_cube_top", d=RED),
    "cube_stack": f'green = locate("green_cube_top", "{GREEN}")\n' + PICK.format(v="red", k="red_cube_top", d=RED)
                  + PLACE.format(v="red", d="green"),
    "cube_restack": PICK.format(v="green", k="green_cube_top", d=GREEN) + '''
spot = locate("table_free_spot", "an empty spot on the table")
move_to(spot.pos + [0, 0, green.pos[2] + 0.05])
lower_until_contact()
open_gripper()
move_to(tcp() + [0, 0, 0.12])
home()
look()
green = locate("green_cube_top", "''' + GREEN + '''")
''' + PICK.format(v="red", k="red_cube_top", d=RED) + PLACE.format(v="red", d="green"),
    "nut_assembly": '''
hole = locate("nut_hole_center", "the centre of the brown nut's hole")
peg = locate("peg_top", "the centre of the top face of the brown square peg")
h = locate("nut_handle", "the middle of the brown nut's handle", grasp=True)
d = hole.pos - h.pos
yaw = math.degrees(math.atan2(d[1], d[0])) + 90
open_gripper()
move_to(h.pos + [0, 0, 0.10], yaw=yaw)
move_to(h.pos + [0, 0, -0.008], yaw=yaw)
print("opening", close_gripper())
move_to(h.pos + [0, 0, 0.20], yaw=yaw)
# square the nut to the peg (the handle sticks out along one side of the square), and of the 4 ways it fits,
# take the one that leaves the handle nearest the robot
nut_dir = math.degrees(math.atan2(d[1], d[0]))
peg_dir = (peg.grasp_yaw or 0.0) - 90
best = None
for k in range(4):
    rot = math.radians(peg_dir - nut_dir + 90 * k)
    r = np.array([d[0] * math.cos(rot) - d[1] * math.sin(rot), d[0] * math.sin(rot) + d[1] * math.cos(rot), 0])
    goal = peg.pos - r
    if best is None or np.linalg.norm(goal[:2]) < np.linalg.norm(best[0][:2]):
        best = (goal, yaw + math.degrees(rot))
goal, yaw2 = best
move_to(goal + [0, 0, 0.06], yaw=yaw2)
lower_until_contact()
open_gripper()
move_to(tcp() + [0, 0, 0.10])
''',
    "spill_wipe": '''
a = locate_area("spill", "a spot inside the brown spill")
print(a)
move_to(a.pos + [0, 0, 0.08])
wipe(a)
move_to(tcp() + [0, 0, 0.08])
''',
    "two_arm_lift": '''
h0 = locate("handle0_bar", "middle of the far bar of the green handle", grasp=True)
h1 = locate("handle1_bar", "middle of the far bar of the blue handle", grasp=True)
print(h0, h1)
d = h1.pos - h0.pos
yaw = math.degrees(math.atan2(d[1], d[0]))
move_both(h0.pos + [0, 0, 0.12], h1.pos + [0, 0, 0.12], yaw, yaw)
move_both(h0.pos + [0, 0, -0.018], h1.pos + [0, 0, -0.018], yaw, yaw)
print(close_gripper(0), close_gripper(1))
move_both(h0.pos + [0, 0, 0.20], h1.pos + [0, 0, 0.20], yaw, yaw)
''',
    "two_arm_handover": '''
g = locate("hammer_grip", "the middle of the hammer's handle", grasp=True)
e = locate("hammer_free_end", "the free end of the hammer's handle")
d = e.pos - g.pos
yaw = math.degrees(math.atan2(d[1], d[0])) + 90
move_to(g.pos + [0, 0, 0.12], yaw=yaw, arm=0)
move_to(g.pos + [0, 0, -0.017], yaw=yaw, arm=0)
print("arm 0", close_gripper(0))
grip = tcp(0)
mid = np.array([BASE1_X / 2, 0.0, 0.0])
# hold the handle along x, pointing at arm 1, the grip 9 cm on arm 0's side of the middle
hold = mid + [-0.09, 0, 0.25]
move_to(grip + [0, 0, 0.20], yaw=yaw, arm=0)
move_to(hold, yaw=90, arm=0)
end = hold + [np.linalg.norm(d[:2]) - 0.02, 0, 0.017]
move_to(end + [0, 0, 0.10], yaw=90, arm=1)
move_to(end + [0, 0, -0.017], yaw=90, arm=1)
print("arm 1", close_gripper(1))
open_gripper(0)
move_to(tcp(0) + [-0.10, 0, 0.05], arm=0)
''',
}


def stand_in(env, task: str, noise: float, rng, workspace: bool = True) -> MockLLM:
    PC.PLANS.setdefault(task, ({}, [], {}))
    pointer = PC.stand_in(env, task, noise, rng, workspace=workspace).handlers["vision_grounder"]
    turns = {"n": 0}

    def code(content, schema):
        turns["n"] += 1
        if turns["n"] > 1:
            return {"reasoning": "stand-in: one program only", "code": "", "finished": True}
        return {"reasoning": "stand-in program", "finished": False,
                "code": PROGRAMS[task].replace("BASE1_X", f"{getattr(env, 'base1', [0])[0]:.3f}")}
    return MockLLM({"code_agent": code, "vision_grounder": pointer})


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tasks", nargs="+", required=True)
    ap.add_argument("--episodes", type=int, default=3)
    ap.add_argument("--noise", type=float, default=4.0)
    ap.add_argument("--geometry", type=int, default=1)
    ap.add_argument("--out", default="runs/dev_code/check")
    a = ap.parse_args()
    specs = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"]
    for name in a.tasks:
        spec = specs[name]
        task = make_task(name, spec["instruction"])
        base = {"sim": {"control_hz": spec["control_freq"]}, "pipeline": {"wrist_refine": False, "skill_library_dir": None,
                                                                          "record_video": True, "geometric_grounding": bool(a.geometry)}}
        cfg = deep_update(load_config(), base)
        env = make_env(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"])
        ok = 0
        for ep in range(a.episodes):
            t0 = time.time()
            env.reset(ep)
            run_dir = ROOT / a.out / f"g{a.geometry}" / name / f"ep{ep:03d}"
            p = CodeAgentPipeline(env, stand_in(env, name, a.noise, np.random.default_rng(ep), workspace=bool(a.geometry)), cfg, task, run_dir=run_dir)
            res = p.run(ep, reset=False)
            try:
                s = bool(env.task_completed())
            except Exception as e:  # noqa: BLE001
                s, res.error = False, f"judge: {e}"
            ok += s
            print(f"{name:<16} ep{ep} {'OK  ' if s else 'FAIL'} {time.time() - t0:5.0f}s steps={env.steps} {res.error[:150]}", flush=True)
        print(f"{name}: {ok}/{a.episodes}", flush=True)
        env.close()


if __name__ == "__main__":
    main()
