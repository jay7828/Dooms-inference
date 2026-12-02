#!/usr/bin/env python
"""The whole pipeline on spill_wipe / two_arm_lift / two_arm_handover with a STAND-IN for the model (dev only, $0):
hand-written plans of the kind the agents should write, and pointing at the true features with pixel noise. Everything
else (validation, measuring, geometry, control, monitoring) is the real code. It says nothing about whether Claude
writes such plans. CaP-X's task_completed() judges.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/plan_check.py --task spill_wipe --episodes 10 --noise 4
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from dooms.agents.vision_grounder import VisionGrounder  # noqa: E402
from dooms.config import deep_update, load_config  # noqa: E402
from dooms.llm.base import MockLLM  # noqa: E402
from dooms.perception.backproject import points_world  # noqa: E402
from dooms.perception.geometry import to_pixel  # noqa: E402
from dooms.sim.capx_robosuite import make_env, make_pipeline, make_task  # noqa: E402

P = lambda src, tgt, ax, prm, arm=0, st=0: dict(type="PosAlign", source=src, target=tgt, axis=ax, param=prm, priority=1, stage=st, arm=arm)
XYZ = lambda src, tgt, x="zero", y="zero", z="zero", arm=0, st=0: [P(src, tgt, a, p, arm, st) for a, p in zip("xyz", (x, y, z))]
DOWN = lambda arm=0, st=0: dict(type="AxisAlign", source="eef_z", target="world_z", param="down", priority=2, stage=st, arm=arm)
YAW = lambda s, t, p, arm=0: dict(type="YawAlign", source=s, target=t, param=p, priority=2, stage=0, arm=arm)
G = lambda act, arm, st: dict(type="Gripper", action=act, priority=1, stage=st, arm=arm)

PLANS = {
    "spill_wipe": ({"spill": "a spot inside the brown spill"}, [
        ("Move over the spill", XYZ("eef_tcp", "spill", z="hover") + [DOWN()]),
        ("Wipe up the spill", [dict(type="Wipe", target="spill", param="press", priority=1, stage=0), DOWN()]),
        ("Lift the tool", [P("eef_tcp", "eef_tcp", "z", "hover")])], {"hover": 0.08, "press": 20.0}),
    "two_arm_lift": ({"handle0_bar": "middle of the far bar of the green handle", "handle1_bar": "middle of the far bar of the blue handle"}, [
        ("Both arms: approach", [c for a in (0, 1) for c in XYZ("eef_tcp", f"handle{a}_bar", z="hover", arm=a) + [DOWN(a), G("open", a, 0)]]),
        ("Both arms: grasp", [c for a in (0, 1) for c in XYZ("eef_tcp", f"handle{a}_bar", z="depth", arm=a) + [DOWN(a), G("close", a, 1)]]),
        ("Both arms: lift", [c for a in (0, 1) for c in [P("eef_tcp", "eef_tcp", "z", "lift", a)]])],
        {"hover": 0.12, "depth": -0.01, "lift": 0.20}),
    "two_arm_handover": ({"hammer_grip": "the middle of the hammer's handle", "hammer_free_end": "the free end of the hammer's handle"}, [
        ("Arm 0: approach", XYZ("eef_tcp", "hammer_grip", z="hover") + [DOWN(0)]),
        ("Arm 0: grasp", XYZ("eef_tcp", "hammer_grip", z="depth") + [DOWN(0), G("close", 0, 1)]),
        ("Arm 0: lift", [P("hammer_grip", "hammer_grip", "z", "lift")]),
        ("Arm 0: carry to the middle", XYZ("hammer_grip", "arms_midpoint", x="back", z="height") + [YAW("hammer_grip__to__hammer_free_end", "world_x", "zero")]),
        ("Arm 1: approach", XYZ("eef_tcp", "hammer_free_end", z="hover", arm=1) + [DOWN(1), G("open", 1, 0)]),
        ("Arm 1: grasp", XYZ("eef_tcp", "hammer_free_end", z="depth", arm=1) + [DOWN(1), G("close", 1, 1)]),
        ("Arm 0: release", [G("open", 0, 0), P("eef_tcp", "eef_tcp", "z", "retreat", 0, 1)])],
        {"hover": 0.12, "depth": -0.01, "lift": 0.20, "back": -0.06, "height": 0.25, "retreat": 0.15}),
}


SWAPPED: set[str] = set()


def sloppy(task: str) -> None:
    """The mistakes Claude made in the handover smoke test: wrong side of the midpoint, wrong vector turned, one wait height."""
    kps, steps, vals = PLANS[task]
    if task == "two_arm_handover":
        steps[3] = (steps[3][0], XYZ("hammer_grip", "arms_midpoint", x="wrong_side", z="height") + [YAW("eef_y", "hammer_grip__to__hammer_free_end", "zero"), DOWN(0)])
        SWAPPED.add("hammer_free_end")                        # ... and the "free end" pointed at on the head
        vals.update(wrong_side=0.06, height=0.175)


def truth(env, name: str) -> np.ndarray:
    m, d = env.m, env.d
    if name == "spill":
        ms = env.capx.robosuite_env.model.mujoco_arena.markers
        return env.to_frame(d.xpos[m.body(ms[len(ms) // 3].root_body).id])
    if name.startswith("handle"):
        g = m.geom(f"pot_handle{name[6]}_c_vis").id
        return env.to_frame(d.geom_xpos[g]) + [0, 0, 0.01]
    g = m.geom("hammer_handle_vis").id
    c, ax, half, r = env.to_frame(d.geom_xpos[g]), env.R.T @ d.geom_xmat[g].reshape(3, 3)[:, 2], m.geom_size[g][2], m.geom_size[g][0]
    ax = ax * np.sign(ax @ (c - env.to_frame(d.geom_xpos[m.geom("hammer_head_vis").id])))
    if name in SWAPPED:
        return env.to_frame(d.geom_xpos[m.geom("hammer_face_vis").id])
    if name != "hammer_grip":
        return c + ax * (half - 0.02) + [0, 0, r]
    p = c - ax * max(0.0, half - 0.075) + [0, 0, r]              # a person points at a VISIBLE part: the head may hide some
    obs = getattr(env, "clean_render", env.render)("scene")
    for _ in range(6):
        u, v = np.rint(to_pixel(obs, p[None])[0]).astype(int)
        if 0 <= u < 512 and 0 <= v < 512 and np.linalg.norm(points_world(obs, np.array([u]), np.array([v]))[0] - p) < 0.02:
            break
        p = p + ax * 0.008
    return p


def stand_in(env, task: str, noise: float, rng, workspace: bool = True) -> MockLLM:
    kps, steps, vals = PLANS[task]
    vals = {**vals, "zero": 0.0, "down": 180.0}
    names = [n for n, _ in steps]
    state = {"pix": {}, "ws": ((0.20, env.base1[0] - 0.20), (-0.50, 0.50), (-0.02, 0.30)) if env.profile.arms == 2 and workspace else None}

    def decompose(content, schema):
        return {"observations": "x", "feasible": True, "subtasks": [{"id": i + 1, "name": n, "description": n} for i, n in enumerate(names)]}

    def skills(content, schema):
        out = []
        for i, (n, cs) in enumerate(steps):
            ctl = [{k: v for k, v in c.items() if k != "arm" or env.profile.arms == 2} for c in cs]
            out.append({"subtask_id": i + 1, "skill_name": f"skill_{i + 1}", "role_bindings": {}, "description": "a skill made for this check",
                        "keypoints": [{"name": k, "description": d} for k, d in kps.items()] if i == 0 else [],
                        "recipe": {"subtask_id": i + 1, "keypoints": [], "controllers": ctl,
                                   "params": [{"name": p, "description": "p", "unit": "deg" if p in ("down", "q") else "N" if p == "press" else "m"}
                                              for p in dict.fromkeys(c["param"] for c in cs if c.get("param"))]}})
        return {"choices": out}

    def params(content, schema):
        return {"values": [{"subtask_id": i + 1, "name": p, "value": vals[p]} for i, (_, cs) in enumerate(steps)
                           for p in dict.fromkeys(c["param"] for c in cs if c.get("param"))]}

    def crop(obs):                                                  # the same enlarged view the grounder builds
        seen = {}
        g = VisionGrounder.__new__(VisionGrounder)
        g.workspace = state["ws"]
        g._point = lambda image, reqs, grid, label, extra="": seen.update(shape=image.shape) or {"q": (0.0, 0.0, True), "r": (100.0, 100.0, True)}
        pts, _ = VisionGrounder._point_workspace(g, [], obs)
        (x0, y0, _), (x1, y1, _) = pts["q"], pts["r"]
        return x0, y0, 100.0 / (x1 - x0), seen["shape"]

    def point(content, schema):
        text = content[0]
        pts = []
        for line in text.split("Locate these keypoints:\n")[1].splitlines():
            if not line.startswith("- "):
                continue
            n = line[2:].split(":")[0]
            if "zoomed crop" in text:                              # refine: same pixel (the noise stays), in crop coordinates
                u, v = state["pix"][n]
                x0 = int(np.clip(round(u) - 48, 0, 512 - 96))
                y0 = int(np.clip(round(v) - 48, 0, 512 - 96))
                pts.append({"name": n, "u": float(np.clip((u - x0) * 5, 0, 480)), "v": float(np.clip((v - y0) * 5, 0, 480))})
            else:
                obs = env.render("scene")
                seen = getattr(env, "clean_render", env.render)("scene")      # where the true feature really is in the image
                u, v = to_pixel(seen, truth(env, n)[None])[0] + rng.normal(0, noise, 2)
                state["pix"][n] = (u, v)
                if state["ws"] is not None:
                    x0, y0, k, (hh, ww) = *crop(obs)[:3], crop(obs)[3][:2]
                    u, v = float(np.clip((u - x0) * k, 0, ww)), float(np.clip((v - y0) * k, 0, hh))
                pts.append({"name": n, "u": float(u), "v": float(v)})
        return {"points": pts}
    return MockLLM({"task_decomposer": decompose, "skill_generator": skills, "parameter_setter": params, "vision_grounder": point})


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", required=True, choices=sorted(PLANS))
    ap.add_argument("--episodes", type=int, default=5)
    ap.add_argument("--noise", type=float, default=0.0, help="px")
    ap.add_argument("--sloppy", action="store_true")
    a = ap.parse_args()
    if a.sloppy:
        sloppy(a.task)
    spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"][a.task]
    task = make_task(a.task, spec["instruction"])
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]},
                                      "pipeline": {"wrist_refine": False, "skill_library_dir": None, "record_video": True}})
    env = make_env(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"])
    ok = 0
    for ep in range(a.episodes):
        rng = np.random.default_rng(ep)
        env.reset(ep)
        res = make_pipeline(env, stand_in(env, a.task, a.noise, rng), cfg, task,
                            run_dir=ROOT / "runs" / "plan_check" / a.task / f"ep{ep:03d}").run(ep, reset=False)
        good = env.task_completed()
        ok += good
        print(ep, "OK" if good else "FAIL", "steps", env.steps, f"regrounds {res.regrounds} replans {res.replans}", res.error[:300],
              "" if good else " | ".join(f"{s['plan']}:{s['name']}:{'ok' if s['ok'] else s['verdict'][:160]}" for s in res.subtask_log), flush=True)
    print(f"{ok}/{a.episodes}")


if __name__ == "__main__":
    main()
