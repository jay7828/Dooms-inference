#!/usr/bin/env python
"""Paired counterfactual replay of a saved counted run (no model calls), with geometric grounding on, off, or factorised.

Each episode starts from its saved initial state (initial_qpos.npy, plus object sizes fitted to the saved scene image
where robosuite randomises them: fit_sizes.py) and every model answer comes from its saved transcript / plan files:

* a planner call takes the next saved plan_N.json; none left -> the episode stops as NEEDS MODEL (hard);
* a grounder call takes the next saved answer with the same label ("coarse", "refine:<name>"); when the saved answers for
  that label are used up the last one is given again (a "re-ask", flagged: a real model could answer differently); a label
  the original run never asked -> NEEDS MODEL (hard).

Any attempt to reach AWS raises at once (botocore is patched) and is counted; credentials should be unset as well.

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/replay_v10.py --task nut_assembly --cond on --episodes 0-9
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import traceback
from collections import Counter, defaultdict
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(Path(__file__).parent))

# ---- hard guard: no AWS / Bedrock call can leave this process
AWS_ATTEMPTS = []
try:
    import botocore.client

    def _refuse(self, op, params):           # noqa: ANN001
        AWS_ATTEMPTS.append(op)
        raise RuntimeError(f"replay: AWS call {op} refused (zero-cost replay)")
    botocore.client.BaseClient._make_api_call = _refuse
except ImportError:
    pass

from dooms.agents.base import AgentError  # noqa: E402
from dooms.agents.vision_grounder import GEO_FACTORS  # noqa: E402
from dooms.config import deep_update, load_config  # noqa: E402
from dooms.llm.base import Usage  # noqa: E402
from dooms.llm.schemas import Decomposition, PixelPoints, SkillRecipes  # noqa: E402
from dooms.llm.scripted import ScriptedLLM  # noqa: E402
from dooms.perception.backproject import depth_at, pixel_to_world  # noqa: E402
from dooms.perception.keypoints import lift_pixel  # noqa: E402
from dooms.pipeline import Pipeline  # noqa: E402
from dooms.pipeline_two_arm import TwoArmPipeline  # noqa: E402
from dooms.sim.capx_robosuite import make_env, make_task  # noqa: E402
from gt_features import gt_features  # noqa: E402
from fit_sizes import restore_initial  # noqa: E402

SRC = ROOT.parent / "frozen-v10" / "runs" / "capgym_robosuite" / "public-v10"
OUT = ROOT.parent / "replay-v10-out"
WS = lambda env: ((0.20, env.base1[0] - 0.20), (-0.50, 0.50), (-0.02, 0.30))   # noqa: E731  (pipeline_two_arm)


class NeedsModel(BaseException):
    """A step the saved run has no answer for (BaseException: the pipeline's own error handling must not swallow it)."""


def parse_cond(cond: str) -> tuple[bool, dict]:
    """on | off | on-<factor> | off+<factor>  ->  (geometric_grounding, factors)."""
    if cond == "on":
        return True, {}
    if cond == "off":
        return False, {}
    if cond.startswith("on-"):
        f = cond[3:]
        assert f in GEO_FACTORS, f
        return True, {f: False}
    if cond.startswith("off+"):
        f = cond[4:]
        assert f in GEO_FACTORS, f
        return True, {k: (k == f) for k in GEO_FACTORS}
    raise ValueError(cond)


def episodes_arg(s: str) -> list[int]:
    out = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b) + 1)) if b else [int(a)]
    return out


def make_replay(base):
    class Replay(base):
        def load(self, ep: Path) -> None:
            self.ep, self.plan_i = ep, 0
            saved = defaultdict(list)
            for x in json.loads((ep / "transcript.json").read_text()):
                if x["agent"] == "vision_grounder" and x.get("output"):
                    saved[x["label"]].append(x["output"])
            self.saved, self.used, self.reasks = saved, Counter(), []
            taken = defaultdict(set)

            def call(content, validate=None, attempts=2, label=""):
                """The first unused saved answer with this label that answers the request (names, image bounds: the
                grounder's own check); none left -> the last one used that does (a re-ask); none at all -> NEEDS MODEL."""
                cands = saved[label]
                self.used[label] += 1

                def fits(i):
                    x = PixelPoints.model_validate(cands[i])
                    try:
                        if validate is not None:
                            validate(x)
                        return x
                    except ValueError:
                        return None
                for i in range(len(cands)):
                    if i not in taken[label] and (x := fits(i)) is not None:
                        taken[label].add(i)
                        return x
                for i in sorted(taken[label], reverse=True):
                    if (x := fits(i)) is not None:
                        self.reasks.append(label)
                        return x
                raise NeedsModel(f"grounder label {label!r}: no saved answer for this request")

            self.grounder.call = call

        def _ground_plan(self, recipes, tag, names=None):
            """Record where each grounded point ended up after the whole grounding step (a handover pair is placed on the
            measured handle only after the grounder returns)."""
            n0 = len(self.groundings)
            try:
                return super()._ground_plan(recipes, tag, names)
            finally:
                for rec in self.groundings[n0:]:
                    for n, k in rec["kps"].items():
                        kp = self.store.kps.get(n)
                        k["stored"] = None if kp is None else kp.pos.round(5).tolist()
                        k["measured"] = n in self.grounder.measured

        def _plan(self, failure_context):
            f = self.ep / f"plan_{self.plan_i}.json"
            if not f.exists():
                raise NeedsModel(f"plan {self.plan_i} (no saved plan; failure: {str(failure_context)[:120]})")
            self.plan_i += 1
            p = json.loads(f.read_text())
            params = self.paramset.schema.model_validate(p["params"])
            self._plan_params, self._infos = params, []
            return Decomposition.model_validate(p["subtasks"]), SkillRecipes.model_validate(p["recipes"]), params
    return Replay


def kp_compare(orig_log: list, new_log: list) -> dict:
    """Fidelity: subtask sequence and the keypoint positions each subtask started from, original vs replay."""
    o = [(s["name"], s["ok"]) for s in orig_log]
    n = [(s["name"], s["ok"]) for s in new_log]
    same_prefix = 0
    for a, b in zip(o, n):
        if a != b:
            break
        same_prefix += 1
    dev = []
    for a, b in zip(orig_log, new_log):
        if a["name"] != b["name"]:
            break
        for k, v in a.get("keypoints", {}).items():
            if k in b.get("keypoints", {}):
                dev.append(float(np.linalg.norm(np.subtract(v, b["keypoints"][k])) * 1000))
    return {"log_same": o == n, "log_prefix": same_prefix, "log_len": (len(o), len(n)),
            "first_kp_dev_mm": round(max(dev[:6]), 2) if dev else None, "max_kp_dev_mm": round(max(dev), 2) if dev else None}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", required=True)
    ap.add_argument("--cond", default="on")
    ap.add_argument("--episodes", default="0-99")
    ap.add_argument("--src", default=str(SRC))
    ap.add_argument("--out", default=str(OUT / "e1"))
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    geo, factors = parse_cond(a.cond)
    src = Path(a.src)
    spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"][a.task]
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]}, "pipeline": {
        "wrist_refine": False, "skill_library_dir": None, "record_video": False, "geometric_grounding": geo,
        "geometry_factors": factors}})
    task = make_task(a.task, spec["instruction"])
    env = make_env(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"])
    sizes_f = OUT / "sizes" / f"{a.task}.json"
    sizes = json.loads(sizes_f.read_text()) if sizes_f.exists() else {}
    saved = {json.loads(l)["episode"]: json.loads(l) for l in (src / f"{a.task}.jsonl").read_text().splitlines() if l.strip()}
    out = Path(a.out) / a.cond / f"{a.task}{a.tag}.jsonl"
    out.parent.mkdir(parents=True, exist_ok=True)
    done = {json.loads(l)["episode"] for l in out.read_text().splitlines() if l.strip()} if out.exists() else set()
    import imageio.v2 as imageio
    for e in episodes_arg(a.episodes):
        ep = src / a.task / f"ep{e:03d}"
        if e in done or e not in saved or not (ep / "plan_0.json").exists():
            continue
        t0 = time.time()
        restore_initial(env, a.task, e, ep, sizes.get(str(e), {}).get("sizes"))
        Replay = make_replay(TwoArmPipeline if env.profile.arms == 2 else Pipeline)
        p = Replay(env, ScriptedLLM.__new__(ScriptedLLM), cfg, task)
        p.llm.usage = Usage()
        if env.profile.arms == 2:
            p.grounder.replay_workspace = WS(env)       # saved coarse pixels are in the workspace crop's coordinates
        p.load(ep)
        scene = {}
        save0 = p._save
        p._save = lambda name, data, _s=scene: _s.setdefault(name, data) if name == "scene.png" else None
        groundings = p.groundings = []
        og = p.grounder.ground

        def spy(reqs, obs, heights=None, _o=og, _p=p, _g=groundings):
            k = _o(reqs, obs, heights)
            rec = {"i": len(_g), "t": round(env.state().t - _p._t_start, 3), "steps": env.steps, "heights": bool(heights),
                   "plan": _p.plan_i - 1, "gt": gt_features(env, a.task), "kps": {}}
            for n, x in k.items():
                uv = _p.grounder.last_pixels.get(n)
                raw = plane = None
                if uv is not None and obs.depth is not None and not heights:
                    try:
                        raw = pixel_to_world(obs.camera, uv[0], uv[1], depth_at(obs, uv[0], uv[1], win=3, q=20.0)).round(5).tolist()
                        plane = lift_pixel(obs, n, uv[0], uv[1]).pos.round(5).tolist()
                    except ValueError:
                        pass
                rec["kps"][n] = {"uv": None if uv is None else [round(float(uv[0]), 2), round(float(uv[1]), 2)],
                                 "final": x.pos.round(5).tolist(), "raw": raw, "plane": plane,
                                 "axis": None if x.axis is None else x.axis.round(4).tolist(),
                                 "measured": n in _p.grounder.measured, "grasp_measured": n in _p.grounder.grasp_measured,
                                 "pair": n in _p.grounder.pair_names, "grasp": n in _p.grounder.grasp_names, "desc": next((r.description for r in reqs if r.name == n), "")}
            _g.append(rec)
            return k
        p.grounder.ground = spy
        needs = ""
        try:
            res = p.run(e, reset=False)
            err, log = res.error, res.subtask_log
        except NeedsModel as x:
            needs, err, log = str(x), f"NEEDS MODEL: {x}", p.res.subtask_log if p.res else []
        try:
            ok = bool(env.task_completed())
        except Exception as x:  # noqa: BLE001
            ok, err = False, f"{err} | judge: {x}"
        orig = json.loads((ep / "result.json").read_text()) if (ep / "result.json").exists() else {}
        diff = None
        if "scene.png" in scene and (ep / "scene.png").exists():
            b = imageio.imread(ep / "scene.png")[..., :3].astype(int)
            d = np.abs(scene["scene.png"].astype(int) - b).max(axis=2)
            diff = {"mean": round(float(d.mean()), 3), "px_gt30": int((d > 30).sum())}
        row = {"task": a.task, "episode": e, "cond": a.cond, "was": bool(saved[e]["success"]),
               "now": None if needs else ok, "now_raw": ok, "needs_model": needs,
               "reasks": sorted(set(p.reasks)), "n_reasks": len(p.reasks),
               "plans_used": p.plan_i, "plans_saved": len(list(ep.glob("plan_*.json"))),
               "grounder_calls": sum(p.used.values()), "grounder_saved": sum(len(v) for v in p.saved.values()),
               "error": str(err)[:200], "orig_error": str(saved[e].get("dooms_error") or saved[e].get("error") or "")[:200],
               "steps": env.steps, "orig_steps": saved[e].get("steps"), "scene_diff": diff,
               "llm_calls": p.llm.usage.n_calls, "aws_attempts": len(AWS_ATTEMPTS),
               "fidelity": kp_compare(orig.get("subtask_log", []), log), "wall_s": round(time.time() - t0, 1),
               "log": [(s["name"], s["ok"], s["reason"][:80]) for s in log], "groundings": groundings,
               "sizes": sizes.get(str(e), {}).get("sizes")}
        with open(out, "a") as f:
            f.write(json.dumps(row, default=float) + "\n")
        print(json.dumps({k: row[k] for k in ("task", "episode", "cond", "was", "now", "needs_model", "n_reasks", "steps",
                                              "orig_steps", "scene_diff", "wall_s")} | {"fid": row["fidelity"]}), flush=True)
        p._save = save0
    env.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
