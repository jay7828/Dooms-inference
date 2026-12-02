#!/usr/bin/env python
"""Gate G0: every CaP-Gym robosuite env loads, resets, renders RGB-D and answers task_completed() on this machine.

Run with the CaP-X robosuite venv, from anywhere:

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/check_envs.py

No model calls. Writes one scene image per task to runs/capgym_g0/.
"""
from __future__ import annotations

import importlib
import os
import sys
import time
from pathlib import Path

import imageio
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
CAPX = ROOT / "external" / "cap-x"
os.environ.setdefault("MUJOCO_GL", "cgl" if sys.platform == "darwin" else "egl")


def load_suite() -> dict:
    return yaml.safe_load((ROOT / "configs" / "capgym" / "robosuite.yaml").read_text())


def make_env(spec: dict):
    mod, cls = spec["env_class"].rsplit(".", 1)
    Env = getattr(importlib.import_module(mod), cls)
    return Env(max_steps=spec["max_steps"], privileged=spec["privileged"], enable_render=True)


def main() -> int:
    suite = load_suite()
    out = ROOT / "runs" / "capgym_g0"
    out.mkdir(parents=True, exist_ok=True)
    os.chdir(CAPX)                       # CaP-X resolves controller configs relative to its checkout
    ok = True
    for name, spec in suite["tasks"].items():
        t0 = time.time()
        try:
            env = make_env(spec)
            env.reset(seed=1)
            rs = env.robosuite_env
            cams = list(rs.camera_names)
            obs = rs._get_observations()
            rgb_keys = [k for k in obs if k.endswith("_image")]
            depth_keys = [k for k in obs if k.endswith("_depth")]
            done = env.task_completed()
            img = next((obs[k] for k in rgb_keys if "robotview" in k or "agentview" in k), obs[rgb_keys[0]] if rgb_keys else None)
            if img is not None:
                imageio.imwrite(out / f"{name}.png", np.flipud(img) if img.dtype == np.uint8 else img)
            pos0 = [rs.sim.data.qpos.copy()]
            env.reset(seed=1)
            same_scene = bool(np.allclose(pos0[0], rs.sim.data.qpos, atol=1e-6))
            print(f"OK   {name:<18} {time.time() - t0:5.1f}s cams={cams} rgb={len(rgb_keys)} depth={len(depth_keys)} "
                  f"control_freq={rs.control_freq} task_completed={done} same_scene_on_same_seed={same_scene}", flush=True)
            env.close() if hasattr(env, "close") else None
        except Exception as e:
            ok = False
            print(f"FAIL {name:<18} {type(e).__name__}: {str(e)[:300]}", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
