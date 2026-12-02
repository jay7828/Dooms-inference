#!/usr/bin/env python
"""Run Dooms (Claude on Bedrock) on the CaP-Gym robosuite suite. CaP-X's task_completed() is the only judge.

    AWS_PROFILE=bedrock MUJOCO_GL=cgl external/venv-robosuite/bin/python scripts/capgym/run_robosuite.py \
        --tasks cube_lifting cube_stack --episodes 3 --label g2-smoke --dev

Every episode is a fresh random CaP-X scene (robosuite ignores the seed); its initial state is saved for audit.
Results append to runs/capgym_robosuite/<label>/<task>.jsonl (resumable: finished episode indices are skipped).

--dev marks development runs. Without it (a counted run) the git tree must be clean, and the commit is recorded.

--init-from <label dir> starts each episode from that label's saved start (<dir>/<task>/epNNN/initial_qpos.npy, plus the
object sizes fitted to its scene.png where robosuite draws them at random: --init-sizes, scripts/capgym/fit_sizes.py),
so a live run is paired episode by episode with the saved one. --geometry-mode mask is the generic-segmentation baseline
(VisionGrounder.mask, geometry.mask_region). Neither changes anything when not given.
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
SIZED_TASKS = ("cube_lifting", "two_arm_handover")     # robosuite draws these objects' sizes at random (fit_sizes.py)
ALL_TASKS = ["cube_lifting", "cube_stack", "cube_restack", "nut_assembly", "spill_wipe", "two_arm_lift", "two_arm_handover"]


def git(*args) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True).stdout.strip()


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    if n == 0:
        return 0.0, 1.0
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def run_task(args) -> None:
    name, episodes, a, meta = args
    from dooms.config import deep_update, load_config
    from dooms.llm.bedrock_client import InfrastructureDown
    from dooms.llm.factory import make_llm
    from dooms.sim.capx_robosuite import make_env, make_pipeline, make_task
    sizes = {}
    if a.init_from:
        sys.path.insert(0, str(Path(__file__).parent))
        from fit_sizes import restore_initial
        if name in SIZED_TASKS:
            f = Path(a.init_sizes or "") / f"{name}.json"
            if not a.init_sizes or not f.exists():
                raise SystemExit(f"{name}: robosuite draws its object sizes at random; --init-from needs --init-sizes ({f})")
            sizes = {int(k): v["sizes"] for k, v in json.loads(f.read_text()).items()}

    spec = yaml.safe_load((ROOT / "configs" / "capgym" / "robosuite.yaml").read_text())["tasks"][name]
    out = ROOT / "runs" / "capgym_robosuite" / a.label
    task = make_task(name, spec["instruction"])                      # official instruction, no keypoint hints
    cfg = deep_update(load_config(), {"sim": {"control_hz": spec["control_freq"]},
                                      "pipeline": {"wrist_refine": False, "skill_library_dir": None,
                                                   "record_video": not a.no_video,
                                                   "geometric_grounding": not a.no_geometry and not a.geometry_mode}})
    if a.geometry_mode:                       # a baseline in place of the measurement (which is off)
        cfg["pipeline"]["geometric_grounding_mode"] = a.geometry_mode
    env = make_env(spec["env_class"], task, cfg, spec["max_steps"], spec["privileged"], perturb=a.perturb)
    if a.self_calibrate:
        cal = env.self_calibrate()
        print(f"{name:<14} self-calibration: {cal.n_points} views, fit rms {1000 * cal.rms:.1f} mm", flush=True)
    for ep in episodes:
        if a.budget is not None:
            spent = sum(float(json.loads(l).get("cost_usd") or 0) for f in out.glob("*.jsonl")
                        for l in f.read_text().splitlines() if l.strip())
            if spent >= a.budget:
                print(f"{name:<14} budget reached (${spent:.2f} >= ${a.budget:.2f}); stopping before ep{ep:03d}", flush=True)
                break
        t0 = time.time()
        run_dir = out / name / f"ep{ep:03d}"
        rec: dict = {"task": name, "episode": ep}
        try:
            if a.init_from:                   # the saved episode's start, not a fresh random scene
                src = Path(a.init_from) / name / f"ep{ep:03d}"
                if name in SIZED_TASKS and ep not in sizes:
                    raise RuntimeError(f"no fitted sizes for {name} ep{ep:03d}")
                restore_initial(env, name, ep, src, sizes.get(ep))
                rec["init_episode_dir"] = str(src)
            else:
                env.reset(ep)
            np.save(_mk(run_dir) / "initial_qpos.npy", env.initial_qpos)      # audit: the scene this episode got
            cfg["bedrock"].setdefault("retry", {"max_attempts": 3, "base_delay_s": 1.5})["network_patience_s"] = 3600
            llm = make_llm("bedrock", cfg, task, env, a.model)
            res = make_pipeline(env, llm, cfg, task, run_dir=run_dir).run(ep, reset=False)
            rec |= {k: v for k, v in asdict(res).items() if k not in ("subtask_log", "advisor_log", "predicates")}
            rec["dooms_error"] = res.error
        except InfrastructureDown as e:       # not the system's doing: the episode is not recorded and can be run later
            print(f"{name:<14} ep{ep:03d} stopped, not recorded: {e}", flush=True)
            with open(out / "infrastructure.log", "a") as f:
                f.write(json.dumps({"task": name, "episode": ep, "error": str(e)[:300], "t": time.time()}) + "\n")
            break
        except Exception as e:  # noqa: BLE001  a crash is a failure, with the reason kept
            rec["dooms_error"] = f"{type(e).__name__}: {e}"[:300]
            (_mk(run_dir) / "runner_traceback.txt").write_text(traceback.format_exc())
        try:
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
    ap.add_argument("--agent", default="dooms", choices=["dooms"], help="the only agent this runner runs (accepted for clarity)")
    ap.add_argument("--geometry-mode", default=None, choices=["mask"],
                    help="baseline: measurement off, the pointed object's generic depth/colour region gives position and axis")
    ap.add_argument("--init-from", default=None,
                    help="label dir whose saved episode starts (<task>/epNNN/initial_qpos.npy) the episodes start from")
    ap.add_argument("--init-sizes", default=None,
                    help="dir of <task>.json fitted object sizes for --init-from (needed for cube_lifting, two_arm_handover)")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--budget", type=float, default=None,
                    help="stop starting episodes once this label's model cost reaches this many USD")
    a = ap.parse_args()

    dirty = git("status", "--porcelain", "--untracked-files=no")
    if not a.dev and dirty:
        print("refusing a counted run with uncommitted changes:\n" + dirty)
        return 2
    capx = ROOT / "external" / "cap-x"
    meta = {"dev": a.dev, "dooms_commit": git("rev-parse", "HEAD") + ("-dirty" if dirty else ""),
            "capx_commit": subprocess.run(["git", "rev-parse", "HEAD"], cwd=capx, capture_output=True, text=True).stdout.strip(),
            "model": a.model or yaml.safe_load((ROOT / "configs" / "bedrock.yaml").read_text())["default_model"],
            "label": a.label, "perturb": a.perturb, "self_calibrate": a.self_calibrate, "geometry": not a.no_geometry}
    if a.no_geometry and a.geometry_mode:
        ap.error("--geometry-mode replaces the measurement; do not combine it with --no-geometry")
    if a.geometry_mode:
        meta |= {"geometry": False, "geometry_mode": a.geometry_mode}
    if a.init_from:
        a.init_from = str(Path(a.init_from).resolve())
        a.init_sizes = a.init_sizes and str(Path(a.init_sizes).resolve())
        meta |= {"init_from": a.init_from, "init_sizes": a.init_sizes}
    out = _mk(ROOT / "runs" / "capgym_robosuite" / a.label)
    work = []
    for name in a.tasks:
        f = out / f"{name}.jsonl"
        done = {json.loads(l)["episode"] for l in f.read_text().splitlines() if l.strip()} if f.exists() else set()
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
