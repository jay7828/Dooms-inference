"""Simulator ground truth for the features Dooms grounds on the CaP-Gym robosuite tasks (adapter frame: origin under arm
0's base at table height, metres). Read straight from robosuite's MuJoCo model and data; used only for analysis.

Definitions (also in RESULTS.md):
* cube top (red = cube_main / cubeA_main, green = cubeB_main): body centre + the box half-extent along whichever body axis
  points most nearly up, i.e. the centre of the top face.
* nut (SquareNut): the five collision boxes SquareNut_g0..g4 (four walls of the ring + the handle bar), as oriented boxes.
  hole centre = SquareNut_center_site (x, y) at the nut's top-surface height; handle = SquareNut_handle_site (x, y) at the
  top-surface height.
* peg (the square post peg1): (x, y) of body peg1; z = highest point of peg1's collision geoms (its top face).
* pot handles (TwoArmLift): bar pot_handle{i}_c as an oriented box; middle = its centre at its top surface (+ half height).
* hammer (TwoArmHandover): handle box hammer_handle (axis = its local z); the free end is the end away from the head;
  free-end point = 2 cm in from the free end, on the top of the handle (as plan_check.truth); handle top line = the
  segment along the top of the handle.
"""
from __future__ import annotations

import mujoco
import numpy as np


def _box(env, gid: int) -> dict:
    m, d = env.m, env.d
    return {"c": env.to_frame(d.geom_xpos[gid]).round(5).tolist(),
            "R": (env.R.T @ d.geom_xmat[gid].reshape(3, 3)).round(5).tolist(),
            "half": m.geom_size[gid][:3].round(5).tolist()}


def _top_of_box(b: dict) -> np.ndarray:
    R, c, h = np.array(b["R"]), np.array(b["c"]), np.array(b["half"])
    k = int(np.argmax(np.abs(R[2])))
    return c + R[:, k] * np.sign(R[2, k]) * h[k]


def _has(m, kind, name) -> bool:
    return mujoco.mj_name2id(m, kind, name) >= 0


def gt_features(env, task: str) -> dict:
    m, d = env.m, env.d
    B, G, S = mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_GEOM, mujoco.mjtObj.mjOBJ_SITE
    out: dict = {}
    if task.startswith("cube"):
        for colour, names in (("red", ("cube_g0", "cubeA_g0")), ("green", ("cubeB_g0",))):
            n = next((x for x in names if _has(m, G, x)), None)
            if n:
                b = _box(env, m.geom(n).id)
                out[f"{colour}_cube"] = b
                out[f"{colour}_top"] = _top_of_box(b).round(5).tolist()
    elif task == "nut_assembly":
        boxes = [_box(env, m.geom(f"SquareNut_g{i}").id) for i in range(5)]
        top = max(float(_top_of_box(b)[2]) for b in boxes)
        hole = env.to_frame(d.site_xpos[m.site("SquareNut_center_site").id])
        handle = env.to_frame(d.site_xpos[m.site("SquareNut_handle_site").id])
        out["nut_boxes"] = boxes
        out["nut_hole"] = [*hole[:2].round(5).tolist(), round(top, 5)]
        out["nut_handle"] = [*handle[:2].round(5).tolist(), round(top, 5)]
        pb = m.body("peg1").id
        gs = [g for g in range(m.ngeom) if m.geom_bodyid[g] == pb and m.geom_contype[g]]
        ztop = max(float(env.to_frame(d.geom_xpos[g])[2] + m.geom_size[g][2]) for g in gs)
        xy = env.to_frame(d.xpos[pb])[:2]
        out["peg_top"] = [*xy.round(5).tolist(), round(ztop, 5)]
        out["peg_boxes"] = [_box(env, g) for g in gs if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
    elif task == "two_arm_lift":
        for i in (0, 1):
            b = _box(env, m.geom(f"pot_handle{i}_c").id)
            out[f"handle{i}_bar"] = b
            out[f"handle{i}_mid"] = _top_of_box(b).round(5).tolist()
    elif task == "two_arm_handover":
        g = m.geom("hammer_handle").id
        c = env.to_frame(d.geom_xpos[g])
        ax = env.R.T @ d.geom_xmat[g].reshape(3, 3)[:, 2]
        half, r = float(m.geom_size[g][2]), float(m.geom_size[g][0])
        head = env.to_frame(d.geom_xpos[m.geom("hammer_head").id])
        ax = ax * np.sign(ax @ (c - head))                        # points to the free end
        up = np.array([0.0, 0.0, r])
        out["handle_box"] = _box(env, g)
        out["free_end"] = (c + ax * (half - 0.02) + up).round(5).tolist()
        out["handle_line"] = [(c - ax * half + up).round(5).tolist(), (c + ax * half + up).round(5).tolist()]
        out["handle_mid"] = (c + up).round(5).tolist()
        out["head"] = head.round(5).tolist()
    return out
