#!/usr/bin/env python
"""Counterfactual replay (no model calls): run the plans and pixels Claude really gave in a saved counted run, from the
same start scenes, through today's code. `--geometry 0` should reproduce the saved outcomes (that validates the replay);
`--geometry 1` shows what geometric grounding changes. Development evidence only, never a benchmark number: the episodes
were seen, and Claude cannot react to anything that goes differently (a re-ask gets the last saved answer again).

    MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/replay.py --label public-v4 --task cube_stack --geometry 1
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from dooms.agents.base import AgentError  # noqa: E402
from dooms.config import deep_update, load_config  # noqa: E402
from dooms.llm.schemas import Decomposition, PixelPoints  # noqa: E402
from dooms.agents.parameter_setter import ParameterSetter  # noqa: E402
from dooms.llm.schemas import SkillRecipes  # noqa: E402
from dooms.llm.scripted import ScriptedLLM  # noqa: E402
from dooms.pipeline import Pipeline  # noqa: E402
from dooms.sim.capx_robosuite import CapxRobosuiteEnv, make_task  # noqa: E402


class ReplayPipeline(Pipeline):
    def load(self, ep: Path) -> None:
        self.ep, self.plan_i = ep, 0
        q = defaultdict(list)
        for x in json.loads((ep / "transcript.json").read_text()):
            if x["agent"] == "vision_grounder" and x.get("output"):
                q[x["label"]].append(x["output"])
        self.reasked = 0

        def call(content, validate=None, attempts=2, label=""):
            if not q[label]:
                raise AgentError(f"replay: no saved answer for {label}")
            if len(q[label]) == 1:
                self.reasked += 1
                out = q[label][0]
            else:
                out = q[label].pop(0)
            return PixelPoints.model_validate(out)

        self.grounder.call = call

    def _plan(self, failure_context):
        f = self.ep / f"plan_{self.plan_i}.json"
        if not f.exists():
            raise AgentError("replay: no further saved plan")
        self.plan_i += 1
        p = json.loads(f.read_text())
        params = self.paramset.schema.model_validate(p["params"])
        self._plan_params, self._infos = params, []
        return Decomposition.model_validate(p["subtasks"]), SkillRecipes.model_validate(p["recipes"]), params


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", default="public-v4")
    ap.add_argument("--task", required=True)
    ap.add_argument("--geometry", type=int, default=1)
    ap.add_argument("--only", nargs="*", type=int)
    a = ap.parse_args()
    spec = yaml.safe_load((ROOT / "configs/capgym/robosuite.yaml").read_text())["tasks"][a.task]
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]}, "pipeline": {
        "wrist_refine": False, "skill_library_dir": None, "record_video": False, "geometric_grounding": bool(a.geometry)}})
    task = make_task(a.task, spec["instruction"])
    env = CapxRobosuiteEnv(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"])
    out = ROOT / "runs" / "replay" / f"{a.label}_{a.task}_g{a.geometry}.jsonl"
    out.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    for line in (ROOT / "runs/capgym_robosuite" / a.label / f"{a.task}.jsonl").read_text().splitlines():
        r = json.loads(line)
        ep = ROOT / "runs/capgym_robosuite" / a.label / a.task / f"ep{r['episode']:03d}"
        if (a.only and r["episode"] not in a.only) or not (ep / "plan_0.json").exists():
            continue
        env.reset(r["episode"])
        env.d.qpos[:] = np.load(ep / "initial_qpos.npy")
        env.d.qvel[:] = 0
        mujoco.mj_forward(env.m, env.d)
        p = ReplayPipeline(env, ScriptedLLM.__new__(ScriptedLLM), cfg, task)
        p.llm.usage = __import__("dooms.llm.base", fromlist=["Usage"]).Usage()
        p.load(ep)
        first = {}
        og = p.grounder.ground
        def spy(reqs, obs, heights=None, _o=og, _f=first, _p=p):
            k = _o(reqs, obs, heights)
            for n, x in k.items():
                _f.setdefault(n, (x.pos.round(3).tolist(), "grasp" if n in _p.grounder.grasp_measured else "meas" if n in _p.grounder.measured else "point"))
            return k
        p.grounder.ground = spy
        res = p.run(r["episode"], reset=False)
        ok = bool(env.task_completed())
        rows.append({"episode": r["episode"], "was": r["success"], "now": ok, "error": res.error[:160], "steps": env.steps,
                     "measured": sorted(p.grounder.measured), "grasp_measured": sorted(p.grounder.grasp_measured),
                     "reasked": p.reasked, "first_kps": first, "log": [(s["name"], s["ok"], s["reason"][:90], s["gripper_mm"]) for s in res.subtask_log]})
        print(json.dumps({k: v for k, v in rows[-1].items() if k != "log"}), flush=True)
    out.write_text("\n".join(json.dumps(x) for x in rows))
    n = len(rows)
    print(f"\n{a.label} {a.task} geometry={a.geometry}: saved {sum(x['was'] for x in rows)}/{n} -> replay {sum(x['now'] for x in rows)}/{n}; "
          f"fixed {sum(x['now'] and not x['was'] for x in rows)}, broken {sum(x['was'] and not x['now'] for x in rows)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
