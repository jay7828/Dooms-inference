#!/usr/bin/env python
"""Run Dooms (Claude on Bedrock) on the CaP-Gym robosuite suite. CaP-X's task_completed() is the only judge.

    AWS_PROFILE=bedrock MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/run_robosuite.py \
        --tasks cube_lifting cube_stack --episodes 3 --label g2-smoke --dev

Every episode is a fresh random CaP-X scene (robosuite ignores the seed); its initial state is saved for audit.
Results append to runs/capgym_robosuite/<label>/<task>.jsonl (resumable: finished episode indices are skipped).

--dev marks development runs. Without it (a counted run) the git tree must be clean, and the commit is recorded.
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import subprocess
import sys
import time
import traceback
from dataclasses import asdict
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
META_KEYS = ("dev", "dooms_commit", "capx_commit", "model", "perturb", "self_calibrate", "geometry", "agent")
META_DEFAULTS = {"agent": "dooms", "geometry": True}   # keys older rows were written without
ALL_TASKS = ["cube_lifting", "cube_stack", "cube_restack", "nut_assembly", "spill_wipe", "two_arm_lift", "two_arm_handover"]


def git(*args) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True).stdout.strip()


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    if n == 0:
        return 0.0, 1.0
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def spent_usd(out: Path) -> float:
    """Model cost of a label so far: recorded episodes plus episodes stopped by an infrastructure outage."""
    files = [*out.glob("*.jsonl"), out / "infrastructure.log"]
    return sum(float(json.loads(l).get("cost_usd") or 0) for f in files if f.exists()
               for l in f.read_text().splitlines() if l.strip())


def meta_mismatch(rows: list[dict], meta: dict) -> list[str]:
    """Settings in which earlier rows of a label differ from this run's (a resumed label must be one experiment)."""
    bad = set()
    for r in rows:
        for k in META_KEYS:
            if r.get(k, META_DEFAULTS.get(k)) != meta[k]:
                bad.add(f"{k}: {r.get(k, META_DEFAULTS.get(k))!r} recorded, {meta[k]!r} now")
    return sorted(bad)


def run_task(args) -> None:
    name, episodes, a, meta = args
    from dooms.config import deep_update, load_config
    from dooms.llm.bedrock_client import InfrastructureDown
    from dooms.llm.factory import make_llm
    from dooms.sim.capx_robosuite import make_env, make_pipeline, make_task

    spec = yaml.safe_load((ROOT / "configs" / "capgym" / "robosuite.yaml").read_text())["tasks"][name]
    out = ROOT / "runs" / "capgym_robosuite" / a.label
    task = make_task(name, spec["instruction"])                      # official instruction, no keypoint hints
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]},
                                      "pipeline": {"wrist_refine": False, "skill_library_dir": None,
                                                   "record_video": not a.no_video,
                                                   "geometric_grounding": not a.no_geometry}})
    env = make_env(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"], perturb=a.perturb)
    if a.self_calibrate:
        cal = env.self_calibrate()
        print(f"{name:<14} self-calibration: {cal.n_points} views, fit rms {1000 * cal.rms:.1f} mm", flush=True)
    for ep in episodes:
        if a.budget is not None:
            spent = spent_usd(out)
            if spent >= a.budget:
                print(f"{name:<14} budget reached (${spent:.2f} >= ${a.budget:.2f}); stopping before ep{ep:03d}", flush=True)
                break
        t0 = time.time()
        run_dir = out / name / f"ep{ep:03d}"
        rec: dict = {"task": name, "episode": ep}
        reset_ok, llm = False, None
        try:
            env.reset(ep)
            reset_ok = True
            np.save(_mk(run_dir) / "initial_qpos.npy", env.initial_qpos)      # audit: the scene this episode got
            cfg["bedrock"].setdefault("retry", {"max_attempts": 3, "base_delay_s": 1.5})["network_patience_s"] = 3600
            llm = make_llm("bedrock", cfg, task, env, a.model)
            if a.agent == "code":
                from dooms.code_agent import CodeAgentPipeline
                pipe = CodeAgentPipeline(env, llm, cfg, task, run_dir=run_dir)
            else:
                pipe = make_pipeline(env, llm, cfg, task, run_dir=run_dir)
            res = pipe.run(ep, reset=False)
            rec |= {k: v for k, v in asdict(res).items() if k not in ("subtask_log", "advisor_log", "predicates")}
            rec["dooms_error"] = res.error
        except InfrastructureDown as e:       # not the system's doing: the episode is not recorded and can be run later
            print(f"{name:<14} ep{ep:03d} stopped, not recorded: {e}", flush=True)
            cost = llm.usage.cost(cfg["bedrock"]["pricing"]) if llm is not None and getattr(llm, "usage", None) else 0.0
            with open(out / "infrastructure.log", "a") as f:       # its model cost still counts against --budget
                f.write(json.dumps({"task": name, "episode": ep, "error": str(e)[:300], "t": time.time(),
                                    "cost_usd": cost}, default=float) + "\n")
            break
        except Exception as e:  # noqa: BLE001  a crash is a failure, with the reason kept
            rec["dooms_error"] = f"{type(e).__name__}: {e}"[:300]
            (_mk(run_dir) / "runner_traceback.txt").write_text(traceback.format_exc())
        try:
            if not reset_ok:                  # no new scene: judging would score whatever the previous episode left
                raise RuntimeError("the scene did not reset")
            rec["success"] = env.task_completed()                    # CaP-X's judgement, nothing else
        except Exception as e:  # noqa: BLE001
            rec["success"], rec["judge_error"] = False, f"{type(e).__name__}: {e}"[:200]
        rec |= {"steps": env.steps, "max_steps": spec["max_steps"], "wall_s": round(time.time() - t0, 1),
                **meta}
        with open(out / f"{name}.jsonl", "a") as f:
            f.write(json.dumps(rec, default=float) + "\n")
        print(f"{name:<14} ep{ep:03d} {'OK  ' if rec['success'] else 'FAIL'} {rec['wall_s']:>6}s "
              f"calls={rec.get('llm_calls', '?')} ${rec.get('cost_usd', 0):.3f} {str(rec.get('dooms_error', ''))[:90]}",
              flush=True)
    env.close()


def _mk(p: Path) -> Path:
    p.mkdir(parents=True, exist_ok=True)
    return p


def summarise(label: str) -> str:
    out = ROOT / "runs" / "capgym_robosuite" / label
    spec = yaml.safe_load((ROOT / "configs" / "capgym" / "robosuite.yaml").read_text())["tasks"]
    lines = ["| task | n | solved | rate | 95% CI | calls | $/ep | wall s | steps |", "|---|---|---|---|---|---|---|---|---|"]
    rates, total_cost = [], 0.0
    for name in spec:
        f = out / f"{name}.jsonl"
        rows = [json.loads(l) for l in f.read_text().splitlines() if l.strip()] if f.exists() else []
        if not rows:
            lines.append(f"| {name} | 0 | - | not attempted | | | | | |")
            rates.append(0.0)
            continue
        n, k = len(rows), sum(bool(r["success"]) for r in rows)
        lo, hi = wilson(k, n)
        mean = lambda key: sum(float(r.get(key) or 0) for r in rows) / n
        total_cost += sum(float(r.get("cost_usd") or 0) for r in rows)
        rates.append(k / n)
        lines.append(f"| {name} | {n} | {k} | {k / n:.1%} | {lo:.0%}-{hi:.0%} | {mean('llm_calls'):.1f} | "
                     f"{mean('cost_usd'):.3f} | {mean('wall_s'):.0f} | {mean('steps'):.0f} |")
    seen = {tuple(r.get(k, META_DEFAULTS.get(k)) for k in META_KEYS) for name in spec if (out / f"{name}.jsonl").exists()
            for r in (json.loads(l) for l in (out / f"{name}.jsonl").read_text().splitlines() if l.strip())}
    if len(seen) > 1:
        lines.append(f"\nWARNING: this label mixes {len(seen)} different run settings ({', '.join(META_KEYS)}).")
    lines.append(f"\nMean over all {len(rates)} tasks (not attempted = 0): {sum(rates) / len(rates):.1%}. "
                 f"Total model cost: ${total_cost:.2f}")
    text = "\n".join(lines) + "\n"
    (out / "summary.md").write_text(text)
    return text


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tasks", nargs="+", default=ALL_TASKS)
    ap.add_argument("--episodes", type=int, default=3, help="episode indices 0..N-1 per task")
    ap.add_argument("--start", type=int, default=0, help="first episode index")
    ap.add_argument("--label", required=True)
    ap.add_argument("--model", default=None, help="Bedrock model id (default: configs/bedrock.yaml)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--dev", action="store_true", help="development run (never counted)")
    ap.add_argument("--self-calibrate", action="store_true",
                    help="re-measure the camera pose with the robot's own motion before the episodes (no model calls)")
    ap.add_argument("--perturb", default="none", choices=["none", "camera", "lighting", "table", "all", "camera_stale", "all_stale"],
                    help="environment change for robustness runs (visual only; never part of the public benchmark)")
    ap.add_argument("--no-geometry", action="store_true", help="ablation: use the model's points as they are")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--agent", default="dooms", choices=["dooms", "code"],
                    help="dooms: the four-agent pipeline; code: the code-as-policy agent (CaP-X style, src/dooms/code_agent.py)")
    ap.add_argument("--budget", type=float, default=None,
                    help="stop starting episodes once this label's model cost reaches this many USD")
    a = ap.parse_args()

    # tracked changes anywhere, and new files where code and settings live (an untracked module changes the run too)
    dirty = "\n".join(x for x in (git("status", "--porcelain", "--untracked-files=no"),
                                   git("status", "--porcelain", "--untracked-files=all", "--", "src", "configs", "scripts")) if x)
    dirty = "\n".join(dict.fromkeys(dirty.splitlines()))
    if not a.dev and dirty:
        print("refusing a counted run with uncommitted changes:\n" + dirty)
        return 2
    capx = ROOT / "external" / "cap-x"
    meta = {"dev": a.dev, "dooms_commit": git("rev-parse", "HEAD") + ("-dirty" if dirty else ""),
            "capx_commit": subprocess.run(["git", "rev-parse", "HEAD"], cwd=capx, capture_output=True, text=True).stdout.strip(),
            "model": a.model or yaml.safe_load((ROOT / "configs" / "bedrock.yaml").read_text())["default_model"],
            "label": a.label, "perturb": a.perturb, "self_calibrate": a.self_calibrate, "geometry": not a.no_geometry, "agent": a.agent}
    out = _mk(ROOT / "runs" / "capgym_robosuite" / a.label)
    work = []
    for name in a.tasks:
        f = out / f"{name}.jsonl"
        rows = [json.loads(l) for l in f.read_text().splitlines() if l.strip()] if f.exists() else []
        if bad := meta_mismatch(rows, meta):
            print(f"refusing to add to label {a.label!r} ({name}): it was run with other settings:\n  " + "\n  ".join(bad)
                  + "\nUse a new --label.")
            return 2
        done = {r["episode"] for r in rows}
        todo = [e for e in range(a.start, a.start + a.episodes) if e not in done]
        if todo:
            work.append((name, todo, a, meta))
    if work:
        with mp.get_context("spawn").Pool(min(a.workers, len(work))) as pool:
            pool.map(run_task, work)
    print("\n" + summarise(a.label))
    return 0


if __name__ == "__main__":
    sys.exit(main())
