#!/usr/bin/env python
"""Can Dooms' Wipe controller clear a spill? (dev only, no model calls) The pointed pixel is a random true spill point +
pixel noise; the area itself is measured from the image by the real perception code. CaP-X's task_completed() judges.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/wipe_check.py --episodes 10 --noise 6
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(Path(__file__).parent))

from adapter_check import project  # noqa: E402
from dooms.config import load_config  # noqa: E402
from dooms.controllers.axis_align import AxisAlign  # noqa: E402
from dooms.controllers.base import Keypoint  # noqa: E402
from dooms.controllers.pos_align import PosAlign  # noqa: E402
from dooms.controllers.wipe import Wipe  # noqa: E402
from dooms.execution.compiler import SubtaskScript  # noqa: E402
from dooms.execution.runtime import Runtime  # noqa: E402
from dooms.perception import geometry  # noqa: E402
from dooms.robots import apply_profile  # noqa: E402
from dooms.sim.capx_robosuite import CapxRobosuiteEnv, EpisodeOver, StepBudgetExhausted, make_task  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=5)
    ap.add_argument("--noise", type=float, default=0.0)
    ap.add_argument("--force", type=float, default=10.0)
    a = ap.parse_args()
    spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"]["spill_wipe"]
    cfg = load_config()
    cfg["sim"]["control_hz"] = 20
    env = CapxRobosuiteEnv(spec["env_class"], make_task("spill_wipe", spec["instruction"]), cfg, spec["max_steps"])
    cfg = apply_profile(cfg, env.profile)
    ok = 0
    for ep in range(a.episodes):
        rng = np.random.default_rng(ep)
        env.reset(ep)
        rt = Runtime(env, cfg, env.q_home)
        rs = env.capx.robosuite_env
        P = np.array([env.to_frame(env.d.xpos[env.m.body(x.root_body).id]) for x in rs.model.mujoco_arena.markers])
        obs = env.render("scene")
        u, v = project(obs.camera, P[rng.integers(len(P))])
        got = geometry.stain_region(obs, u + rng.normal(0, a.noise), v + rng.normal(0, a.noise))
        if got is None:
            print(ep, "no region found")
            continue
        region, like = got
        miss = max(np.min(np.linalg.norm(region - p[:2], axis=1)) for p in P)
        why = ""
        try:
            for rnd in range(3):
                kp = {"spill": Keypoint("spill", np.array([*region.mean(0), 0.0]), np.array([0, 0, 1.0]), region=region)}
                down = AxisAlign("eef_z", "world_z", np.pi, 2, 0)
                first = [PosAlign("eef_tcp", "spill", x, o, 1, 0) for x, o in zip("xyz", (0, 0, 0.08))] + [down]
                r1 = rt.run_subtask(SubtaskScript(1, "over", [first], {}), kp)
                r2 = rt.run_subtask(SubtaskScript(2, "wipe", [[Wipe("spill", a.force), AxisAlign("eef_z", "world_z", np.pi, 2, 0)]], {}), kp)
                why += f" [{rnd}] {r1.reason}/{r2.reason} left={100 - len(rs.wiped_markers)}"
                rt.run_subtask(SubtaskScript(3, "up", [[PosAlign("eef_tcp", "eef_tcp", "z", 0.10, 1, 0)]], {}), kp)
                rt.go_home()
                got = geometry.stain_region(env.render("scene"), 0, 0, like=like)
                if got is None:
                    break
                region = got[0]
        except (EpisodeOver, StepBudgetExhausted) as e:
            why += f" {e}"
        done = env.task_completed()
        ok += done
        print(ep, "OK" if done else "FAIL", "steps", env.steps, f"area {np.ptp(region, axis=0).round(2)} worst marker miss {miss * 1000:.0f} mm",
              "left", 100 - len(rs.wiped_markers), why, flush=True)
    print(f"{ok}/{a.episodes}")


if __name__ == "__main__":
    main()
