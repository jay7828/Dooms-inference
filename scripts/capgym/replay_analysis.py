#!/usr/bin/env python
"""Tables for the paired replay (E1) and the pointing-error study (E2) from replay_v10.py output. No simulation.

    python scripts/capgym/replay_analysis.py [OUT_DIR]
"""
from __future__ import annotations

import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT.parent / "replay-v10-out"
TASKS = ["cube_lifting", "cube_stack", "cube_restack", "nut_assembly", "two_arm_lift", "two_arm_handover"]
# validation fidelity below 90% (74%): the hammer's random geometry / mass / friction are not saved; E1 stops for it
E1_TASKS = [t for t in TASKS if t != "two_arm_handover"]


SRC = ROOT.parent / "frozen-v10" / "runs" / "capgym_robosuite" / "public-v10"
_ON = {}


def _planner_failed(r: dict) -> bool:
    """The saved run ended because the planner gave no valid answer at exactly the plan the replay now needs."""
    m = r.get("needs_model", "")
    return m.startswith("plan ") and int(m.split()[1]) == r["plans_saved"] and "AgentError" in r.get("orig_error", "")


def load(cond: str) -> dict:
    """Replay rows, with `now` resolved: NEEDS MODEL at the plan where the saved run's planner itself failed is that
    failure, reproduced (in ON; in another condition only if ON reached the very same request). Saved episodes that never
    produced a first plan (planner failure before any grounding: geometry cannot matter) are added as failures."""
    out = {}
    for t in TASKS:
        f = OUT / "e1" / cond / f"{t}.jsonl"
        if not f.exists():
            continue
        for l in f.read_text().splitlines():
            if l.strip():
                r = json.loads(l)
                if r["needs_model"] and _planner_failed(r):
                    ref = r if cond == "on" else _ON.get((t, r["episode"]))
                    if ref is not None and ref["needs_model"] == r["needs_model"]:
                        r = {**r, "now": False, "needs_model": "", "planner_failure_reproduced": True}
                out[(t, r["episode"])] = r
        for l in (SRC / f"{t}.jsonl").read_text().splitlines():
            x = json.loads(l)
            if not (SRC / t / f"ep{x['episode']:03d}" / "plan_0.json").exists():
                out[(t, x["episode"])] = {"task": t, "episode": x["episode"], "was": bool(x["success"]), "now": False,
                                          "needs_model": "", "n_reasks": 0, "no_plan0": True, "steps": 0, "orig_steps": 0,
                                          "fidelity": {"log_same": True, "max_kp_dev_mm": 0.0}, "wall_s": 0.0, "groundings": []}
    if cond == "on":
        _ON.update(out)
    return out


# ------------------------------------------------------------------ statistics
def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 1.0
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def mcnemar_exact(b, c):
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    p = sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1.0, 2 * p)


def newcombe_paired(a, b, c, d, z=1.96):
    """Risk difference p(ON) - p(OFF) for paired binary outcomes, Newcombe (1998) method 10 (score-based) CI."""
    n = a + b + c + d
    if n == 0:
        return float("nan"), float("nan"), float("nan")
    p1, p2 = (a + b) / n, (a + c) / n
    l1, u1 = wilson(a + b, n, z)
    l2, u2 = wilson(a + c, n, z)
    den = (a + b) * (c + d) * (a + c) * (b + d)
    phi = (a * d - b * c) / math.sqrt(den) if den > 0 else 0.0
    delta = p1 - p2
    lo = delta - math.sqrt(max(0.0, (p1 - l1) ** 2 - 2 * phi * (p1 - l1) * (u2 - p2) + (u2 - p2) ** 2))
    hi = delta + math.sqrt(max(0.0, (u1 - p1) ** 2 - 2 * phi * (u1 - p1) * (p2 - l2) + (p2 - l2) ** 2))
    return delta, lo, hi


def paired_row(label, on, off):
    a = sum(1 for x, y in zip(on, off) if x and y)
    b = sum(1 for x, y in zip(on, off) if x and not y)
    c = sum(1 for x, y in zip(on, off) if not x and y)
    d = sum(1 for x, y in zip(on, off) if not x and not y)
    rd, lo, hi = newcombe_paired(a, b, c, d)
    n = a + b + c + d
    return (f"| {label} | {n} | {a} | {b} | {c} | {d} | {a + b}/{n} | {a + c}/{n} | {mcnemar_exact(b, c):.2g} | "
            f"{100 * rd:+.1f} [{100 * lo:+.1f}, {100 * hi:+.1f}] |")


PAIRED_HEAD = ("| task | n | both | ON only | OFF only | both fail | ON | OFF | McNemar exact p | RD (pp) [95% CI] |\n"
               "|---|---|---|---|---|---|---|---|---|---|")


# ------------------------------------------------------------------ E1
def validation_table(on: dict) -> list[str]:
    L = ["| task | replayed | saved successes reproduced | saved failures reproduced | agreement | same subtask log | "
         "same step count | NEEDS MODEL | re-asked | max keypoint dev (mm) | mean wall s/ep |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    tot = defaultdict(int)
    for t in TASKS:
        rows = [r for (tt, _), r in sorted(on.items()) if tt == t]
        if not rows:
            continue
        s = [r for r in rows if r["was"]]
        f = [r for r in rows if not r["was"]]
        ok_s = sum(r["now"] is True for r in s)
        ok_f = sum(r["now"] is False for r in f)
        same = sum(r["fidelity"]["log_same"] for r in rows)
        steps = sum(r["steps"] == r["orig_steps"] for r in rows)
        need = sum(bool(r["needs_model"]) for r in rows)
        reask = sum(r["n_reasks"] > 0 for r in rows)
        dev = max((r["fidelity"]["max_kp_dev_mm"] or 0) for r in rows)
        L.append(f"| {t} | {len(rows)} | {ok_s}/{len(s)} | {ok_f}/{len(f)} | {(ok_s + ok_f) / len(rows):.1%} | {same}/{len(rows)} | "
                 f"{steps}/{len(rows)} | {need} | {reask} | {dev:.1f} | {np.mean([r['wall_s'] for r in rows]):.1f} |")
        for k, v in (("n", len(rows)), ("s", len(s)), ("f", len(f)), ("ok_s", ok_s), ("ok_f", ok_f), ("same", same),
                     ("steps", steps), ("need", need), ("reask", reask)):
            tot[k] += v
    if tot["n"]:
        L.append(f"| **all** | {tot['n']} | {tot['ok_s']}/{tot['s']} | {tot['ok_f']}/{tot['f']} | {(tot['ok_s'] + tot['ok_f']) / tot['n']:.1%} | "
                 f"{tot['same']}/{tot['n']} | {tot['steps']}/{tot['n']} | {tot['need']} | {tot['reask']} | | |")
    return L


def paired_tables(on: dict, other: dict, name: str) -> list[str]:
    """ON = the replayed ON outcome (validated) and the condition, same episodes. Three views of NEEDS MODEL episodes."""
    L = []
    views = [("all episodes; a NEEDS MODEL step counts as a failure of that condition", lambda r: r["now"] is True, None),
             ("all episodes; a NEEDS MODEL step counts as a success of that condition (the other bound)",
              lambda r: r["now"] is True or bool(r["needs_model"]), None),
             ("excluding episodes where either condition hit NEEDS MODEL or a re-ask", lambda r: r["now"] is True,
              lambda x, y: not (x["needs_model"] or y["needs_model"] or x["n_reasks"] or y["n_reasks"]))]
    for title, val, keep in views:
        L += [f"\n**{name}: {title}**\n", PAIRED_HEAD]
        allon, alloff = [], []
        for t in E1_TASKS:
            keys = sorted(k for k in other if k[0] == t and k in on)
            if keep:
                keys = [k for k in keys if keep(on[k], other[k])]
            if not keys:
                continue
            x = [val(on[k]) for k in keys]
            y = [val(other[k]) for k in keys]
            allon += x
            alloff += y
            L.append(paired_row(t, x, y))
        if allon:
            L.append(paired_row("**pooled**", allon, alloff))
    return L


def needs_table(conds: dict) -> list[str]:
    L = ["| condition | task | replayed | NEEDS MODEL (hard stop) | with re-asks | what was missing (top) |", "|---|---|---|---|---|---|"]
    for c, rows in conds.items():
        for t in TASKS:
            rs = [r for (tt, _), r in sorted(rows.items()) if tt == t]
            if not rs:
                continue
            miss = defaultdict(int)
            for r in rs:
                if r["needs_model"]:
                    m = r["needs_model"]
                    if m.startswith("plan"):
                        ctx = m.split("failure: ", 1)[-1]
                        kind = ("replan after OBSTACLE check" if ctx.startswith("OBSTACLE") else
                                "replan after PLAN check" if "rejected before it was executed" in ctx else
                                "replan after execution failure" if ctx.startswith("The previous plan failed") else "replan")
                    else:
                        kind = "grounder " + (m.split("'")[1] if "'" in m else m[:40])
                    miss[kind] += 1
            top = ", ".join(f"{k} x{v}" for k, v in sorted(miss.items(), key=lambda kv: -kv[1])[:3])
            L.append(f"| {c} | {t} | {len(rs)} | {sum(bool(r['needs_model']) for r in rs)} | {sum(r['n_reasks'] > 0 for r in rs)} | {top} |")
    return L


# ------------------------------------------------------------------ E2
def _seg_dist(p, a, b):
    p, a, b = map(np.asarray, (p, a, b))
    t = np.clip((p - a) @ (b - a) / max((b - a) @ (b - a), 1e-12), 0, 1)
    return float(np.linalg.norm(p - (a + t * (b - a))))


def _box_dist(p, box):
    R, c, h = np.array(box["R"]), np.array(box["c"]), np.array(box["half"])
    q = R.T @ (np.asarray(p) - c)
    return float(np.linalg.norm(np.maximum(np.abs(q) - h, 0)))


def feature_of(task: str, name: str, k: dict) -> str | None:
    n = name.lower()
    if task.startswith("cube"):
        if "table" in n or "spot" in n or "edge" in n:
            return None
        col = "red" if "red" in n else "green" if "green" in n else None
        return f"{col}_cube_top" if col else None
    if task == "nut_assembly":
        if any(w in n for w in ("peg", "post", "block")) and "nut" not in n:
            return "peg_top"
        if "nut" in n:
            if k.get("grasp"):
                return "nut_grasp"
            if any(w in n for w in ("hole", "center", "centre", "opening")):
                return "nut_hole"
            return "nut_other"
        return None
    if task == "two_arm_lift":
        if "handle" in n and n[-1] in "01":
            return f"pot_handle{n[-1]}"
        return None
    if task == "two_arm_handover":
        if "free" in n:
            return "hammer_free_end"
        if "hammer" in n and ("grip" in n or "handle" in n):
            return "hammer_grip"
    return None


def errors(task: str, feat: str, p, gt: dict) -> dict:
    """Error of point p against the feature's ground truth: 3-D and horizontal distance to its reference point, and
    for features that are a region rather than a point, the distance to that region."""
    p = np.asarray(p, float)
    out = {}
    ref = {"red_cube_top": gt.get("red_top"), "green_cube_top": gt.get("green_top"), "nut_hole": gt.get("nut_hole"),
           "nut_grasp": gt.get("nut_handle"), "nut_other": gt.get("nut_hole"), "peg_top": gt.get("peg_top"),
           "pot_handle0": gt.get("handle0_mid"), "pot_handle1": gt.get("handle1_mid"),
           "hammer_free_end": gt.get("free_end"), "hammer_grip": gt.get("handle_mid")}[feat]
    if ref is not None:
        ref = np.asarray(ref)
        out["e3"] = 1000 * float(np.linalg.norm(p - ref))
        out["exy"] = 1000 * float(np.linalg.norm((p - ref)[:2]))
        out["ez"] = 1000 * float(p[2] - ref[2])
    if feat == "nut_grasp":
        out["region"] = 1000 * min(_box_dist(p, b) for b in gt["nut_boxes"])          # off the nut's material
    if feat.startswith("pot_handle"):
        # robosuite's handle numbering need not match the model's names (the task only needs the pot lifted): score
        # against the nearer of the two handles, and count the points that are nearer the other-numbered one
        i = feat[-1]
        j = str(1 - int(i))
        if np.linalg.norm(p - np.asarray(gt[f"handle{j}_mid"])) < np.linalg.norm(p - ref):
            i, ref = j, np.asarray(gt[f"handle{j}_mid"])
            out.update(e3=1000 * float(np.linalg.norm(p - ref)), exy=1000 * float(np.linalg.norm((p - ref)[:2])),
                       ez=1000 * float(p[2] - ref[2]))
        b = gt[f"handle{i}_bar"]
        R, c, h = np.array(b["R"]), np.array(b["c"]), np.array(b["half"])
        k = int(np.argmax(h))
        top = c + R[:, int(np.argmax(np.abs(R[2])))] * h[int(np.argmax(np.abs(R[2])))] * np.sign(R[2, int(np.argmax(np.abs(R[2])))])
        a_, b_ = top - R[:, k] * h[k], top + R[:, k] * h[k]
        out["region"] = 1000 * _seg_dist(p, a_, b_)                                       # off the bar's top line
        out["nearer_other"] = i != feat[-1]
    if feat == "hammer_grip":
        out["region"] = 1000 * _seg_dist(p, *gt["handle_line"])                          # off the handle's top line
    return out


def e2(on: dict, off: dict) -> tuple[list[str], list[dict]]:
    recs = []
    for (t, e), r in sorted(on.items()):
        if not r.get("groundings"):
            continue
        g0 = r["groundings"][0]
        for name, k in g0["kps"].items():
            feat = feature_of(t, name, k)
            if feat is None or k.get("raw") is None:
                continue
            final = k.get("stored") or k["final"]
            if k.get("pair"):
                feat += " (coarse pixel only)"
            row = {"task": t, "episode": e, "name": name, "feature": feat, "measured": k["measured"], "pair": k.get("pair", False),
                   "was": r["was"], "off_now": (off.get((t, e)) or {}).get("now")}
            for kind, p in (("raw", k["raw"]), ("plane", k["plane"]), ("on", final)):
                if p is not None:
                    for m, v in errors(t, feat.split(" (")[0], p, g0["gt"]).items():
                        row[f"{kind}_{m}"] = v
            recs.append(row)
    L = ["| task | feature | n | measured by ON | raw lift: median / p90 3-D (xy) | OFF plane-fit lift: median / p90 3-D (xy) | "
         "ON measured: median / p90 3-D (xy) | plane differs from raw (>1 mm) | region miss raw / ON (median mm) |",
         "|---|---|---|---|---|---|---|---|---|"]
    q = lambda xs, pc: float(np.percentile(xs, pc)) if xs else float("nan")      # noqa: E731
    by = defaultdict(list)
    for x in recs:
        by[(x["task"], x["feature"])].append(x)
    for (t, f), xs in sorted(by.items(), key=lambda kv: (TASKS.index(kv[0][0]), kv[0][1])):
        cell = lambda kind: (f"{q([x[f'{kind}_e3'] for x in xs if f'{kind}_e3' in x], 50):.1f} / "    # noqa: E731
                             f"{q([x[f'{kind}_e3'] for x in xs if f'{kind}_e3' in x], 90):.1f} "
                             f"({q([x[f'{kind}_exy'] for x in xs if f'{kind}_exy' in x], 50):.1f} / "
                             f"{q([x[f'{kind}_exy'] for x in xs if f'{kind}_exy' in x], 90):.1f})")
        differs = sum(abs(x.get("plane_e3", 0) - x.get("raw_e3", 0)) > 1.0 for x in xs)
        reg = ""
        if any("raw_region" in x for x in xs):
            rr = [x['raw_region'] for x in xs if 'raw_region' in x]
            orr = [x['on_region'] for x in xs if 'on_region' in x]
            reg = f"{q(rr, 50):.1f} / {q(orr, 50):.1f} (p90 {q(rr, 90):.1f} / {q(orr, 90):.1f})"
        L.append(f"| {t} | {f} | {len(xs)} | {sum(x['measured'] for x in xs)} | {cell('raw')} | {cell('plane')} | {cell('on')} | "
                 f"{differs}/{len(xs)} | {reg} |")
    return L, recs


def success_vs_error(recs: list[dict]) -> list[str]:
    """Outcome by the first-grounding error of the episode's worst (largest raw-error) grounded feature."""
    bins = [(0, 5), (5, 10), (10, 20), (20, 40), (40, 1e9)]
    L = ["| task | worst raw-lift error (3-D) of the episode's first grounding | episodes | ON success (saved run) | "
         "OFF success / OFF replayable without a model step (paired replay) | ON measured error median (mm) |", "|---|---|---|---|---|---|"]
    ep = defaultdict(list)
    for x in recs:
        if "raw_e3" in x:
            ep[(x["task"], x["episode"])].append(x)
    for t in TASKS:
        es = [(k, v) for k, v in ep.items() if k[0] == t]
        if not es:
            continue
        for lo, hi in bins:
            sel = [(k, v) for k, v in es if lo <= max(x["raw_e3"] for x in v) < hi]
            if not sel:
                continue
            on_s = sum(v[0]["was"] for _, v in sel)
            off = [v[0]["off_now"] for _, v in sel if v[0]["off_now"] is not None]
            onm = np.median([max(x.get("on_e3", np.nan) for x in v) for _, v in sel])
            L.append(f"| {t} | {lo}-{'' if hi > 1e8 else hi} mm | {len(sel)} | {on_s}/{len(sel)} | "
                     f"{sum(bool(o) for o in off)}/{len(off)} | {onm:.1f} |")
    return L


def factor_tables() -> list[str]:
    L = []
    base_on, base_off = load("on"), load("off")
    conds = sorted(p.name for p in (OUT / "e1").iterdir() if p.is_dir() and (p.name.startswith("on-") or p.name.startswith("off+")))
    if not conds:
        return L
    L += ["| task | condition | n | success | vs reference: both / ref only / cond only / neither | McNemar exact p | "
          "RD vs reference (pp) [95% CI] | NEEDS MODEL | with re-asks |", "|---|---|---|---|---|---|---|---|---|"]
    for t in E1_TASKS:
        for c in conds:
            rows = load(c)
            ref = base_on if c.startswith("on-") else base_off
            keys = sorted(k for k in rows if k[0] == t and k in ref)
            if not keys:
                continue
            x = [rows[k]["now"] is True for k in keys]
            y = [ref[k]["now"] is True for k in keys]
            a = sum(1 for p, q in zip(x, y) if p and q)
            b = sum(1 for p, q in zip(x, y) if not p and q)       # reference only
            cc = sum(1 for p, q in zip(x, y) if p and not q)      # condition only
            d = len(keys) - a - b - cc
            rd, lo, hi = newcombe_paired(a, cc, b, d)            # condition minus reference
            L.append(f"| {t} | {c} | {len(keys)} | {sum(x)}/{len(keys)} | {a} / {b} / {cc} / {d} | {mcnemar_exact(b, cc):.2g} | "
                     f"{100 * rd:+.1f} [{100 * lo:+.1f}, {100 * hi:+.1f}] | {sum(bool(rows[k]['needs_model']) for k in keys)} | "
                     f"{sum(rows[k]['n_reasks'] > 0 for k in keys)} |")
    return L


def main() -> int:
    on, off = load("on"), load("off")
    parts = ["## Validation (replay ON vs the saved public-v10 outcomes)\n"] + validation_table(on)
    if off:
        parts += ["\n## E1 paired ON vs OFF (same scenes, same saved model answers)\n"] + paired_tables(on, off, "ON vs OFF")
        parts += ["\n### Steps a model would have had to answer\n"] + needs_table({"on": on, "off": off})
    ft = factor_tables()
    if ft:
        parts += ["\n## E1 factorised (reference: ON for `on-X`, OFF for `off+X`)\n"] + ft
    t2, recs = e2(on, off)
    parts += ["\n## E2 pointing error vs simulator ground truth (first grounding, initial state)\n"] + t2
    parts += ["\n### Outcome vs first-grounding error\n"] + success_vs_error(recs)
    text = "\n".join(parts) + "\n"
    (OUT / "tables.md").write_text(text)
    with open(OUT / "e2_points.jsonl", "w") as f:
        for x in recs:
            f.write(json.dumps(x) + "\n")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
