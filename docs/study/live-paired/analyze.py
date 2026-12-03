#!/usr/bin/env python3
"""Paired analysis for docs/study/live-paired-plan.md (tag bench-robosuite-v10b). Writes tables to stdout (markdown).

McNemar exact two-sided p (binomial on discordant pairs); risk difference new - reference with a 95% Newcombe paired
CI (Newcombe 1998, method 10, Wilson score limits, no continuity correction)."""
from __future__ import annotations

import json
import math
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUNS = HERE.parent
ON = RUNS / "frozen-v10/runs/capgym_robosuite/public-v10"
SAVED_OFF = RUNS / "frozen-v10/runs/capgym_robosuite/public-v10-off"
LIVE = RUNS / "live-v10b/runs/capgym_robosuite"
REPLAY_OFF = RUNS / "replay-v10-out/e1/off"


def load(d: Path, task: str) -> dict[int, dict]:
    f = d / f"{task}.jsonl"
    if not f.exists():
        return {}
    out = {}
    for line in f.read_text().splitlines():
        if line.strip():
            r = json.loads(line)
            out[r["episode"]] = r
    return out


def wilson(k, n, z=1.959964):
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
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n)


def newcombe(x11, x10, x01, x00):
    """RD = p(new) - p(ref); x10 = new success & ref failure."""
    n = x11 + x10 + x01 + x00
    p1, p2 = (x11 + x10) / n, (x11 + x01) / n
    l1, u1 = wilson(x11 + x10, n)
    l2, u2 = wilson(x11 + x01, n)
    den = (x11 + x10) * (x01 + x00) * (x11 + x01) * (x10 + x00)
    phi = (x11 * x00 - x10 * x01) / math.sqrt(den) if den > 0 else 0.0
    d = p1 - p2
    lo = d - math.sqrt(max(0.0, (p1 - l1) ** 2 - 2 * phi * (p1 - l1) * (u2 - p2) + (u2 - p2) ** 2))
    hi = d + math.sqrt(max(0.0, (u1 - p1) ** 2 - 2 * phi * (u1 - p1) * (p2 - l2) + (p2 - l2) ** 2))
    return d, max(-1.0, lo), min(1.0, hi)


def pair_table(title, new: dict[int, bool], ref: dict[int, bool], new_name, ref_name, eps):
    common = [e for e in eps if e in new and e in ref]
    x11 = sum(new[e] and ref[e] for e in common)
    x10 = sum(new[e] and not ref[e] for e in common)
    x01 = sum(ref[e] and not new[e] for e in common)
    x00 = len(common) - x11 - x10 - x01
    if not common:
        return f"| {title} | 0 | - | - | - | - | - | - | - | - |", None
    d, lo, hi = newcombe(x11, x10, x01, x00)
    p = mcnemar_exact(x10, x01)
    n = len(common)
    row = (f"| {title} | {n} | {x11 + x01}/{n} | {x11 + x10}/{n} | {x11} | {x01} | {x10} | {x00} | "
           f"{p:.2g} | {100 * d:+.1f} pp [{100 * lo:+.1f}, {100 * hi:+.1f}] |")
    return row, (x11, x10, x01, x00)


HEAD = ("| comparison (new vs ref) | pairs | ref solved | new solved | both | ref only | new only | neither | "
        "McNemar exact p | RD new - ref, 95% Newcombe CI |\n|---|---|---|---|---|---|---|---|---|---|")


def ok(rows):
    return {e: bool(r["success"]) for e, r in rows.items()}


def main() -> int:
    lines = []
    off_label, mask_label = LIVE / "live-off-paired", LIVE / "live-mask"
    lines.append("## Experiment 1: live OFF vs saved ON (episodes 0-49)\n\n" + HEAD)
    pooled = [0, 0, 0, 0]
    for t in ("two_arm_lift", "two_arm_handover"):
        row, tab = pair_table(f"{t}: OFF vs ON", ok(load(off_label, t)), ok(load(ON, t)), "OFF", "ON", range(50))
        lines.append(row)
        if tab:
            pooled = [a + b for a, b in zip(pooled, tab)]
    if sum(pooled):
        d, lo, hi = newcombe(*pooled)
        lines.append(f"| pooled (descriptive) | {sum(pooled)} | {pooled[0] + pooled[2]} | {pooled[0] + pooled[1]} | {pooled[0]} | "
                     f"{pooled[2]} | {pooled[1]} | {pooled[3]} | {mcnemar_exact(pooled[1], pooled[2]):.2g} | "
                     f"{100 * d:+.1f} pp [{100 * lo:+.1f}, {100 * hi:+.1f}] |")
    lines.append("\n## Experiment 2: mask baseline (episodes 0-39)\n\n" + HEAD)
    for t in ("nut_assembly", "two_arm_lift", "two_arm_handover"):
        lines.append(pair_table(f"{t}: mask vs ON", ok(load(mask_label, t)), ok(load(ON, t)), "mask", "ON", range(40))[0])
    for t in ("two_arm_lift", "two_arm_handover"):
        lines.append(pair_table(f"{t}: mask vs live OFF (Exp 1)", ok(load(mask_label, t)), ok(load(off_label, t)), "mask", "OFF",
                                range(40))[0])
    rep = {}
    f = REPLAY_OFF / "nut_assembly.jsonl"
    if f.exists():
        for line in f.read_text().splitlines():
            if line.strip():
                r = json.loads(line)
                if r["now"] is not None:
                    rep[r["episode"]] = bool(r["now"])
    lines.append(pair_table("nut_assembly: mask vs replay OFF (determined eps)", ok(load(mask_label, "nut_assembly")), rep,
                            "mask", "OFF", range(40))[0])
    so = load(SAVED_OFF, "nut_assembly")
    lines.append(f"\nnut_assembly saved live OFF (public-v10-off, unpaired, different scenes): "
                 f"{sum(r['success'] for r in so.values())}/{len(so)} solved. Mask live (0-39): "
                 f"{sum(ok(load(mask_label, 'nut_assembly')).values())}/{len(load(mask_label, 'nut_assembly'))}.")
    # costs and errors
    lines.append("\n## Costs and failure causes\n\n| label | task | n | solved | $ total | $/ep | max $/ep | mean wall s |\n|---|---|---|---|---|---|---|---|")
    total, errs = 0.0, {}
    for lab in sorted(p.name for p in LIVE.iterdir() if p.is_dir()):
        for f in sorted((LIVE / lab).glob("*.jsonl")):
            rows = list(load(LIVE / lab, f.stem).values())
            c = [float(r.get("cost_usd") or 0) for r in rows]
            total += sum(c)
            lines.append(f"| {lab} | {f.stem} | {len(rows)} | {sum(r['success'] for r in rows)} | {sum(c):.2f} | "
                         f"{sum(c) / max(1, len(rows)):.3f} | {max(c, default=0):.3f} | "
                         f"{sum(r['wall_s'] for r in rows) / max(1, len(rows)):.0f} |")
            if lab in ("live-off-paired", "live-mask"):
                errs[(lab, f.stem)] = Counter(_cause(r) for r in rows if not r["success"])
    lines.append(f"\nTotal model cost of all labels in this worktree (smoke + counted): ${total:.2f}")
    for (lab, t), cnt in errs.items():
        lines.append(f"\n**{lab} / {t}** failures ({sum(cnt.values())}):\n" +
                     "\n".join(f"- {n} x {k}" for k, n in cnt.most_common()))
    print("\n".join(lines))
    return 0


def _cause(r) -> str:
    """Coarse failure class from the error fields (keyword rules, in this order)."""
    e = str(r.get("dooms_error") or "") + " " + str(r.get("judge_error") or "")
    rules = [("StepBudget", "CaP-X step budget used up"), ("stalled", "motion stalled (target probably out of reach)"),
             ("timeout", "motion timed out (not converged)"), ("dropped", "dropped the held object"),
             ("grasp missed", "grasp missed (closed on nothing)"), ("grounding", "grounding failed"),
             ("time budget", "episode time budget exhausted"), ("Error", "agent / runtime error")]
    for k, label in rules:
        if k in e:
            import re
            m = re.search(r"subtask '([^']*)'", e)
            phase = ""
            if m:
                t = m.group(1).lower()
                phase = next((w for w in ("approach", "lower", "grasp", "lift", "hand", "move", "insert", "place", "release")
                              if w in t), "other")
            return label + (f" [{phase}]" if phase else "")
    return e.strip()[:80] or "no error reported (CaP-X judge: not completed)"


if __name__ == "__main__":
    sys.exit(main())
