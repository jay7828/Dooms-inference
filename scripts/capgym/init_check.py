#!/usr/bin/env python
"""Check --init-from without any model call: each episode is restored from a saved label (fit_sizes.restore_initial),
the pipeline's own pre-scene step runs (return home if needed), and the start is compared with that episode's saved
scene.png (pixel difference) and with the object poses in its saved initial_qpos.npy. With --mask it also runs the mask
baseline (geometry.mask_region) at the true pixel of every task object and saves the drawn regions.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/init_check.py --src <label dir> \
        --task two_arm_handover --episodes 0-4 --sizes configs/capgym/init_sizes/public-v10 --mask --out <dir>
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(Path(__file__).parent))

from fit_sizes import restore_initial  # noqa: E402


def main() -> int:
    import imageio.v2 as imageio
    from dooms.config import deep_update, load_config
    from dooms.llm.scripted import ScriptedLLM
    from dooms.perception import geometry
    from dooms.perception.viz import draw_regions
    from dooms.sim.capx_robosuite import make_env, make_pipeline, make_task
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True)
    ap.add_argument("--task", required=True)
    ap.add_argument("--episodes", default="0-4")
    ap.add_argument("--sizes", default=None)
    ap.add_argument("--mask", action="store_true")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    x, _, y = a.episodes.partition("-")
    eps = range(int(x), int(y or x) + 1)
    spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"][a.task]
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]},
                                      "pipeline": {"wrist_refine": False, "skill_library_dir": None, "record_video": False}})
    task = make_task(a.task, spec["instruction"])
    env = make_env(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"])
    sz = {}
    if a.sizes and (Path(a.sizes) / f"{a.task}.json").exists():
        sz = {int(k): v["sizes"] for k, v in json.loads((Path(a.sizes) / f"{a.task}.json").read_text()).items()}
    m = env.m
    free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    out = Path(a.out) if a.out else None
    if out:
        out.mkdir(parents=True, exist_ok=True)
    for e in eps:
        ep = Path(a.src) / a.task / f"ep{e:03d}"
        restore_initial(env, a.task, e, ep, sz.get(e))
        q0 = np.load(ep / "initial_qpos.npy")
        restored = float(np.abs(env.d.qpos - q0).max())
        m = env.m
        free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        obj = {m.body(m.jnt_bodyid[j]).name: float(np.linalg.norm(env.d.xpos[m.jnt_bodyid[j]] - q0[m.jnt_qposadr[j]:m.jnt_qposadr[j] + 3]))
               for j in free}
        p = make_pipeline(env, ScriptedLLM.__new__(ScriptedLLM), cfg, env.task)
        st = env.state()
        if np.linalg.norm(st.q - env.q_home) > 0.05 or st.gripper_width < 0.87 * env.max_width:
            p.runtime.go_home()
        obs = env.render("scene")
        ref = imageio.imread(ep / "scene.png")[..., :3].astype(int)
        d = np.abs(obs.rgb.astype(int) - ref).max(axis=2)
        seg = mujoco.Renderer(env.m, height=env.height, width=env.width)
        seg.enable_segmentation_rendering()
        seg.update_scene(env.d, camera=env.camera_name)
        ids = seg.render()[..., 0]
        seg.close()
        robot = np.zeros(ids.shape, bool)
        for g in np.unique(ids[ids >= 0]):
            if env.m.body(env.m.geom_bodyid[g]).name.startswith(("robot", "gripper", "mount")):
                robot |= ids == g
        row = {"task": a.task, "episode": e, "qpos_maxdiff": restored, "body_vs_saved_qpos_m": round(max(obj.values()), 6) if obj else None,
               "scene_mean_absdiff": round(float(d.mean()), 3), "px_gt30": int((d > 30).sum()),
               "nonrobot_mean_absdiff": round(float(d[~robot].mean()), 4), "nonrobot_px_gt30": int((d[~robot] > 30).sum()), "sizes": sz.get(e)}
        if a.mask:
            regions, pts = {}, {}
            probes = {}
            for j in free:                                   # every free object: its origin, and any part named handle
                b = m.jnt_bodyid[j]
                probes[m.body(b).name] = env.to_frame(env.d.xpos[b].copy())
                for g in range(m.ngeom):
                    if m.geom_bodyid[g] == b and "handle" in (m.geom(g).name or "") and not m.geom(g).name.endswith("_vis"):
                        probes[m.geom(g).name] = env.to_frame(env.d.geom_xpos[g].copy())
            for name, pos in probes.items():
                u, v = geometry.to_pixel(obs, np.array([pos]))[0]
                got = geometry.mask_region(obs, u, v)
                if got is None:
                    pts[name] = None
                    continue
                c, ax, reg = got
                pc = geometry.to_pixel(obs, np.array([c, c + 0.03 * (ax if ax is not None else 0)]))
                regions[name] = (reg, tuple(pc[0]), tuple(pc[1]))
                pts[name] = {"xy_err_to_body_m": round(float(np.linalg.norm(c[:2] - pos[:2])), 4), "px": int(reg.sum())}
            row["mask"] = pts
            if out:
                imageio.imwrite(out / f"{a.task}_ep{e:03d}_mask.png", draw_regions(obs.rgb, regions))
        if out:
            imageio.imwrite(out / f"{a.task}_ep{e:03d}_diff.png", np.clip(d * 4, 0, 255).astype(np.uint8))
        print(json.dumps(row), flush=True)
    env.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
