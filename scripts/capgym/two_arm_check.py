#!/usr/bin/env python
"""Can Dooms' controllers do the two-arm tasks? (dev only, no model calls) Hand-written plans in the agents' own
vocabulary, true keypoints (+ noise). CaP-X's task_completed() judges.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/two_arm_check.py --task two_arm_lift --episodes 10
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import imageio
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from dooms.config import load_config  # noqa: E402
from dooms.controllers.base import Keypoint  # noqa: E402
from dooms.execution.compiler import compile_subtask  # noqa: E402
from dooms.execution.two_arm import TwoArmRuntime, TwoArmStore  # noqa: E402
from dooms.llm.schemas import ControllerSpec as C, SkillRecipe  # noqa: E402
from dooms.robots import apply_profile  # noqa: E402
from dooms.sim.capx_robosuite import StepBudgetExhausted, make_task  # noqa: E402
from dooms.sim.capx_two_arm import CapxTwoArmEnv  # noqa: E402

UP = np.array([0, 0, 1.0])


def xyz(arm, src, tgt, ox="o0", oy="o0", oz="o0", stage=0):
    return [C(type="PosAlign", source=src, target=tgt, axis=a, param=p, arm=arm, stage=stage) for a, p in zip("xyz", (ox, oy, oz))]


def down(arm, stage=0):
    return C(type="AxisAlign", source="eef_z", target="world_z", param="down", priority=2, arm=arm, stage=stage)


def level(arm, stage=0):
    return C(type="AxisAlign", source="eef_z", target=f"reach_in_{arm}", param="o0", priority=2, arm=arm, stage=stage)


def flat(arm, stage=0):
    return C(type="AxisAlign", source="eef_y", target="world_z", param="y90", priority=2, arm=arm, stage=stage)


def yaw(arm, t, p="y90", stage=0):
    return C(type="YawAlign", source="eef_y", target=t, param=p, priority=2, arm=arm, stage=stage)


def grip(arm, action, stage):
    return C(type="Gripper", action=action, arm=arm, stage=stage)


V = {"o0": 0.0, "down": 180.0, "y90": 90.0, "y0": 0.0, "hover": 0.12, "depth": -0.018, "lift": 0.20, "depth0": -0.034, "depth1": -0.017, "ret": 0.15}


def lift_plan():
    both = lambda f: f(0) + f(1)
    return [("hover", both(lambda a: xyz(a, "eef_tcp", f"handle{a}", oz="hover") + [down(a), yaw(a, f"handle{a}_axis"), grip(a, "open", 0)])),
            ("grasp", both(lambda a: xyz(a, "eef_tcp", f"handle{a}", oz="depth") + [down(a), yaw(a, f"handle{a}_axis"), grip(a, "close", 1)])),
            ("lift", both(lambda a: xyz(a, "eef_tcp", "eef_tcp", oz="lift") + [down(a)]))]


def handover_plan():
    return [("hover", xyz(0, "eef_tcp", "near", oz="hover") + [down(0), yaw(0, "near_axis"), grip(0, "open", 0), grip(1, "open", 0)]),
            ("grasp", xyz(0, "eef_tcp", "near", oz="depth0") + [down(0), yaw(0, "near_axis"), grip(0, "close", 1)]),
            ("lift", xyz(0, "near", "near", oz="lift") + [down(0)]),
            ("to middle", xyz(0, "near", "meet") + [down(0), C(type="YawAlign", source="near__to__far", target="world_x", param="o0", priority=2, arm=0)]),
            ("arm1 hover", xyz(1, "eef_tcp", "far", ox="hover", oz="hover") + [level(1), flat(1)]),
            ("arm1 grasp", xyz(1, "eef_tcp", "far", oz="depth1") + [level(1), flat(1), grip(1, "close", 1)]),
            ("arm0 release", [grip(0, "open", 0)] + xyz(0, "eef_tcp", "eef_tcp", oz="ret", stage=1)),
            ]


def truth(env, task, rng, noise):
    m, d = env.m, env.d
    n = lambda: np.array([*rng.normal(0, noise, 2), 0.0])
    if task == "two_arm_lift":
        out = {}
        for i in (0, 1):
            g = m.geom(f"pot_handle{i}_c_vis").id
            ax = env.R.T @ d.geom_xmat[g].reshape(3, 3)[:, 0]
            out[f"handle{i}"] = Keypoint(f"handle{i}", env.to_frame(d.geom_xpos[g]) + [0, 0, .01] + n(), UP, ax, 180.0)
        return out
    g = m.geom("hammer_handle_vis").id
    c, ax, half = env.to_frame(d.geom_xpos[g]), env.R.T @ d.geom_xmat[g].reshape(3, 3)[:, 2], m.geom_size[g][2]
    head = env.to_frame(d.geom_xpos[m.geom("hammer_head_vis").id])
    ax = ax * np.sign(ax @ (c - head))                                 # head -> free end
    r = m.geom_size[g][0]
    near, far = c - ax * (half - 0.065) + [0, 0, r], c + ax * (half - 0.018) + [0, 0, r]
    if env.debug:
        print("   handle", c.round(3), "axis", ax.round(2), "half", half.round(3), "head", head.round(3))
    return {"near": Keypoint("near", near + n(), UP, ax, 180.0), "far": Keypoint("far", far + n(), UP, ax, 180.0),
            "meet": Keypoint("meet", np.array([env.base1[0] / 2 - 0.05, 0.0, 0.30]), UP)}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", default="two_arm_lift")
    ap.add_argument("--episodes", type=int, default=5)
    ap.add_argument("--noise", type=float, default=0.0)
    ap.add_argument("--debug", action="store_true")
    a = ap.parse_args()
    spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"][a.task]
    cfg = load_config()
    cfg["sim"]["control_hz"] = 20
    env = CapxTwoArmEnv(spec["env_class"], make_task(a.task, spec["instruction"]), cfg, spec["max_steps"])
    env.debug = a.debug
    cfg = apply_profile(cfg, env.profile)
    ok = 0
    for ep in range(a.episodes):
        rng = np.random.default_rng(ep)
        env.reset(ep)
        rt = TwoArmRuntime(env, cfg)
        env.record = True
        rt.go_home()
        store = TwoArmStore(env.arms)
        store.update(truth(env, a.task, rng, a.noise))
        log = []

        def done(stage):
            for x in stage:
                if x.name == "Gripper" and x.action == "close" and env.arms[x.arm].state().gripper_width > 0.008:
                    store.grasp(x.arm, [k for k in store.kps if k != "meet"], 0.25)
                elif x.name == "Gripper" and x.action == "open":
                    store.release(x.arm)
        try:
            for k, (name, ctl) in enumerate(lift_plan() if a.task == "two_arm_lift" else handover_plan()):
                script = compile_subtask(SkillRecipe(subtask_id=k + 1, keypoints=[], controllers=ctl, params=[]), name, V)
                r = rt.run_subtask(script, lambda: store.snapshot(list(store.kps), None), on_stage_done=done)
                log.append(f"{name}:{'ok' if r.success else r.reason} {np.round(1000 * np.array(r.widths)).astype(int)}")
                if not r.success:
                    if a.debug:
                        for v in env.arms:
                            st = v.state()
                            lo, hi = v.joint_limits()
                            print("   q", st.q.round(2), "margin", np.minimum(st.q - lo, hi - st.q).round(2), "tcp", st.tcp_pos.round(3),
                                  "z", st.tcp_rot[:, 2].round(2), "y", st.tcp_rot[:, 1].round(2), "w", st.wrench[:3].round(0))
                        print("   far", store._now("far").pos.round(3) if "far" in store.kps else "")
                    break
            rt.hold(0.5)
        except StepBudgetExhausted as e:
            log.append(str(e))
        good = env.task_completed()
        ok += good
        print(ep, "OK" if good else "FAIL", env.steps, "" if good and not a.debug else " | ".join(log), flush=True)
        out = ROOT / "runs" / "dev_newtasks" / a.task
        out.mkdir(parents=True, exist_ok=True)
        imageio.mimsave(out / f"ep{ep}.mp4", env.frames, fps=20, macro_block_size=1)
        imageio.imwrite(out / f"ep{ep}_end.png", env.render().rgb)
    print(f"{ok}/{a.episodes}")


if __name__ == "__main__":
    main()
