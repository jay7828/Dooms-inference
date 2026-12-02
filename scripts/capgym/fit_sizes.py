#!/usr/bin/env python
"""(Copied unchanged from the paired-replay worktree, runs/replay-v10, branch exp/paired-replay; the fitted sizes
for public-v10 are in configs/capgym/init_sizes/public-v10/.)

Recover the object sizes robosuite drew at random for a saved episode (initial_qpos.npy stores poses, not sizes).

cube_lifting: the cube's three half-sizes (robosuite Lift: uniform 20-22 mm). two_arm_handover: the hammer's handle radius,
handle length and head half-size (robosuite HammerObject). Fitted by matching a render of the saved initial state to the
saved scene.png, inside a window around the object, robot pixels left out. Unobservable parameters are fixed to their
range midpoints so every replay condition of an episode gets the same physics: hammer handle density 175 (100-250) and
friction 4.0 (3-5); the cube keeps robosuite's fixed density. Mass and inertia are recomputed from the fitted geometry.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/fit_sizes.py --task two_arm_handover --episodes 0-99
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

HAMMER_DENSITY, HAMMER_FRICTION = 175.0, 4.0
CUBE_GEOMS = ("cube_g0", "cube_g0_vis")


def _ids(m, names):
    return [m.geom(n).id for n in names]


def _set_geom(m, gid, size, pos=None):
    size = np.asarray(size, float)
    m.geom_size[gid][: len(size)] = size
    if pos is not None:
        m.geom_pos[gid] = pos
    t = m.geom_type[gid]
    if t == mujoco.mjtGeom.mjGEOM_BOX:
        m.geom_rbound[gid] = float(np.linalg.norm(size[:3]))
        m.geom_aabb[gid] = [0, 0, 0, *size[:3]]
    elif t == mujoco.mjtGeom.mjGEOM_CYLINDER:
        m.geom_rbound[gid] = float(np.hypot(size[0], size[1]))
        m.geom_aabb[gid] = [0, 0, 0, size[0], size[0], size[1]]


def _mass_props(m, body: int, gids: list[int], densities: list[float]):
    """Mass, centre of mass and inertia of the body from its (edited) collision geoms, by compiling a one-body model."""
    kind = {int(mujoco.mjtGeom.mjGEOM_BOX): "box", int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder"}
    gs = []
    for g, rho in zip(gids, densities):
        t = kind[int(m.geom_type[g])]
        size = m.geom_size[g][:3] if t == "box" else m.geom_size[g][:2]
        gs.append(f'<geom type="{t}" size="{" ".join(map(repr, map(float, size)))}" pos="{" ".join(map(repr, map(float, m.geom_pos[g])))}" '
                  f'quat="{" ".join(map(repr, map(float, m.geom_quat[g])))}" density="{rho!r}"/>')
    xml = f'<mujoco><worldbody><body name="b"><freejoint/>{"".join(gs)}</body></worldbody></mujoco>'
    mm = mujoco.MjModel.from_xml_string(xml)
    b = mm.body("b").id
    m.body_mass[body], m.body_ipos[body] = mm.body_mass[b], mm.body_ipos[b]
    m.body_iquat[body], m.body_inertia[body] = mm.body_iquat[b], mm.body_inertia[b]


def apply_sizes(env, task: str, s: dict) -> None:
    """Set the fitted sizes (and fixed density / friction) on the freshly reset model. Call before restoring qpos."""
    m = env.m
    if task == "cube_lifting":
        g = _ids(m, CUBE_GEOMS)
        rho = float(m.body_mass[m.geom_bodyid[g[0]]] / (8 * np.prod(m.geom_size[g[0]])))   # robosuite's fixed density
        for i in g:
            _set_geom(m, i, s["half"])
        _mass_props(m, m.geom_bodyid[g[0]], [g[0]], [rho])
    elif task == "two_arm_handover":
        r, L, h = s["r"], s["L"], s["h"]
        z = L / 2 + h
        parts = {"handle": ([r, r, L / 2], [0, 0, 0]), "head": ([2 * h, h, h], [0, 0, z]),
                 "neck": ([0.8 * h, 0.2 * h], [2.2 * h, 0, z]), "face": ([h, 0.4 * h], [2.8 * h, 0, z]),
                 "claw": ([0.7072 * h, 0.95 * h, 0.7072 * h], [-2 * h, 0, z])}
        col = []
        for name, (size, pos) in parts.items():
            for n in (f"hammer_{name}", f"hammer_{name}_vis"):
                _set_geom(m, m.geom(n).id, size, pos)
            col.append(m.geom(f"hammer_{name}").id)
        m.geom_friction[m.geom("hammer_handle").id][0] = HAMMER_FRICTION
        _mass_props(m, m.body("hammer_root").id, col, [HAMMER_DENSITY] + [2 * HAMMER_DENSITY] * 4)
    else:
        return
    mujoco.mj_setConst(m, env.d)


def restore_initial(env, task: str, e: int, ep_dir: Path, sizes: dict | None) -> None:
    """The saved episode's start: reset (robosuite rebuilds the model), fitted sizes, saved qpos. The adapter's reset
    also recorded the start pose of THIS reset's random arm pose as home; the saved episode's home was its own start pose."""
    env.reset(e)
    if sizes:
        apply_sizes(env, task, sizes)
    q0 = np.load(ep_dir / "initial_qpos.npy")
    env.d.qpos[:] = q0
    env.d.qvel[:] = 0
    mujoco.mj_forward(env.m, env.d)
    env.initial_qpos = q0.copy()
    if env.profile.arms == 1:                       # two arms: home is a fixed posture (capx_two_arm.LOOK_Q)
        env.q_home = q0[env._qadr].copy()
        if not env.has_gripper:
            env.q_posture = env.q_home.copy()


def current_sizes(env, task):
    m = env.m
    if task == "cube_lifting":
        return {"half": m.geom_size[m.geom(CUBE_GEOMS[0]).id].tolist()}
    return {"r": float(m.geom_size[m.geom("hammer_handle").id][0]), "L": float(2 * m.geom_size[m.geom("hammer_handle").id][2]),
            "h": float(m.geom_size[m.geom("hammer_head").id][1])}


def fit(env, task, ep_dir: Path, e: int, cfg: dict):
    """Each candidate: fresh reset, sizes, saved initial qpos, then exactly what Pipeline.run does before it saves scene.png
    (return home if the arm is not there or the gripper not open: the objects settle meanwhile). Then compare to scene.png."""
    import cv2
    import imageio.v2 as imageio
    from dooms.llm.scripted import ScriptedLLM
    from dooms.sim.capx_robosuite import make_pipeline
    q0 = np.load(ep_dir / "initial_qpos.npy")
    target = imageio.imread(ep_dir / "scene.png")[..., :3].astype(np.int16)

    def settle(s):
        restore_initial(env, task, e, ep_dir, s)
        p = make_pipeline(env, ScriptedLLM.__new__(ScriptedLLM), cfg, env.task)
        st = env.state()
        if np.linalg.norm(st.q - env.q_home) > 0.05 or st.gripper_width < 0.87 * env.max_width:
            p.runtime.go_home()
        return env.render("scene").rgb.astype(np.int16)

    obj = "cube_main" if task == "cube_lifting" else "hammer_root"
    start = ({"half": [0.021] * 3} if task == "cube_lifting" else {"r": 0.0175, "L": 0.20, "h": 0.0175 * 1.1})
    t0 = env.d.time
    settle(start)
    # fast candidates: one full settle (above) gives the robot's pose at scene.png time and how long the objects had to
    # settle; each candidate then only lets the object settle that long under passive physics, robot pinned there
    T = env.d.time - t0
    ja = env.m.body_jntadr[env.m.body(obj).id]
    qa, va = env.m.jnt_qposadr[ja], env.m.jnt_dofadr[ja]
    q_scene = env.d.qpos.copy()
    full_settle = settle

    def settle(s):                                     # noqa: F811
        apply_sizes(env, task, s)
        env.d.qpos[:] = q_scene
        env.d.qpos[qa:qa + 7] = q0[qa:qa + 7]
        env.d.qvel[:] = 0
        mujoco.mj_forward(env.m, env.d)
        for _ in range(int(round(T / env.m.opt.timestep))):
            mujoco.mj_step(env.m, env.d)
            keep_q, keep_v = env.d.qpos[qa:qa + 7].copy(), env.d.qvel[va:va + 6].copy()
            env.d.qpos[:], env.d.qvel[:] = q_scene, 0
            env.d.qpos[qa:qa + 7], env.d.qvel[va:va + 6] = keep_q, keep_v
        mujoco.mj_forward(env.m, env.d)
        return env.render("scene").rgb.astype(np.int16)
    seg = mujoco.Renderer(env.m, height=env.height, width=env.width)
    seg.enable_segmentation_rendering()
    seg.update_scene(env.d, camera=env.camera_name)
    ids = seg.render()[..., 0]
    seg.close()
    ob = env.m.body(obj).id
    is_obj, is_robot = np.zeros(ids.shape, bool), np.zeros(ids.shape, bool)
    for g in np.unique(ids[ids >= 0]):
        b = env.m.geom_bodyid[g]
        if b == ob:
            is_obj |= ids == g
        elif env.m.body(b).name.startswith(("robot", "gripper", "mount")):
            is_robot |= ids == g
    keep = (cv2.dilate(is_obj.astype(np.uint8), np.ones((61, 61), np.uint8)) > 0) & ~is_robot
    cache = {}

    def cost(s):
        k = json.dumps(s, sort_keys=True)
        if k not in cache:
            cache[k] = float(np.abs(settle(s) - target).max(axis=2)[keep].mean())
        return cache[k]

    def search(s, key, vals):
        best = (cost(s), s)
        for v in vals:
            t = json.loads(json.dumps(s))
            if key == "hr":
                t["h"] = float(v * t["r"])
            elif key == "r":
                t["h"], t["r"] = float(s["h"] / s["r"] * v), float(v)
            elif isinstance(key, int):
                t["half"][key] = float(v)
            else:
                t[key] = float(v)
            if (c := cost(t)) < best[0]:
                best = (c, t)
        return best[1]

    r5 = lambda a: [round(float(x), 5) for x in a]      # noqa: E731
    if task == "cube_lifting":
        s = {"half": list(start["half"])}
        for i in range(3):
            s = search(s, i, r5(np.arange(0.0200, 0.02201, 0.0005)))
        for i in range(3):
            c = s["half"][i]
            s = search(s, i, r5(np.clip(c + 0.0001 * np.arange(-4, 5), 0.020, 0.022)))
    else:
        s = dict(start)
        s = search(s, "L", r5(np.arange(0.150, 0.2501, 0.005)))
        s = search(s, "r", r5(np.arange(0.0150, 0.02001, 0.0005)))
        s = search(s, "hr", r5(np.arange(1.0, 1.2001, 0.04)))
        s = search(s, "L", r5(np.clip(s["L"] + 0.001 * np.arange(-4, 5), 0.15, 0.25)))
        s = search(s, "r", r5(np.clip(s["r"] + 0.0002 * np.arange(-2, 3), 0.015, 0.02)))
        s = search(s, "hr", r5(np.clip(s["h"] / s["r"] + 0.01 * np.arange(-3, 4), 1.0, 1.2)))
    best = cost(s)
    d = np.abs(full_settle(s) - target).max(axis=2)        # the real start the replay will get, with these sizes
    best_full = float(d[keep].mean())
    return s, {"window_mean_absdiff": round(best_full, 4), "fast_objective": round(best, 4), "settle_s": round(T, 2), "window_px": int(keep.sum()), "window_px_gt30": int((d[keep] > 30).sum()),
               "whole_image_px_gt30": int((d > 30).sum()), "evaluations": len(cache)}


def main() -> int:
    from dooms.config import deep_update, load_config
    from dooms.sim.capx_robosuite import make_env, make_task
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", required=True, choices=["cube_lifting", "two_arm_handover"])
    ap.add_argument("--episodes", default="0-99")
    ap.add_argument("--src", default=str(ROOT.parent / "frozen-v10/runs/capgym_robosuite/public-v10"))
    ap.add_argument("--out", default=str(ROOT.parent / "replay-v10-out/sizes"))
    a = ap.parse_args()
    eps = []
    for part in a.episodes.split(","):
        x, _, y = part.partition("-")
        eps += list(range(int(x), int(y) + 1)) if y else [int(x)]
    spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"][a.task]
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]}, "pipeline": {"wrist_refine": False, "skill_library_dir": None}})
    env = make_env(spec["env_class"], make_task(a.task, spec["instruction"]), cfg, spec["max_steps"], spec["privileged"])
    out = Path(a.out) / f"{a.task}.part-{a.episodes}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    res = json.loads(out.read_text()) if out.exists() else {}
    for e in eps:
        if str(e) in res:
            continue
        env.reset(e)
        sampled = current_sizes(env, a.task)
        s, q = fit(env, a.task, Path(a.src) / a.task / f"ep{e:03d}", e, cfg)
        res[str(e)] = {"sizes": s, "quality": q, "replay_sample_before_fit": sampled}
        out.write_text(json.dumps(res, indent=1))
        print(e, json.dumps(res[str(e)]), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
