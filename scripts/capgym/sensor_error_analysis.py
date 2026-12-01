#!/usr/bin/env python
"""Sensor-error study (amendment 2 of docs/study/pointing-error-plan.md): 4 px cells against the main study (needs scipy)."""
import json
from pathlib import Path

from scipy.stats import fisher_exact

ROOT = Path(__file__).resolve().parents[2] / "runs/study"
T = ["cube_lifting", "cube_stack", "cube_restack", "nut_assembly", "two_arm_lift", "two_arm_handover"]
C = ["pointing", "depth2", "depth5", "cam05", "cam1"]
D = {c: [r for t in T for l in (ROOT / c / f"{t}.jsonl").read_text().splitlines() if (r := json.loads(l))["sigma"] == 4] for c in C}


def k(c, t, g):
    x = [r for r in D[c] if r["task"] == t and r["geometry"] == g]
    return sum(r["success"] for r in x), len(x)


def holm(pairs):
    """pairs: [(task, (k, n), (k, n))] -> {task: Holm-corrected Fisher p}"""
    ps, out, run = sorted((fisher_exact([[a, n - a], [b, m - b]])[1], t) for t, (a, n), (b, m) in pairs), {}, 0.0
    for i, (p, t) in enumerate(ps):
        run = max(run, min(1.0, p * (len(ps) - i)))
        out[t] = run
    return out


for c in C:
    print(f"{c}: {len(D[c])} episodes, simulator crashes {sum('crash' in r for r in D[c])}, errors {sum(bool(r.get('error')) for r in D[c])}")
print("\n| task (4 px) | geometry | " + " | ".join(C) + " |\n|---|---|" + "---|" * len(C))
for t in T:
    for g in (1, 0):
        print(f"| {t} | {'ON' if g else 'OFF'} | " + " | ".join("{}/{}".format(*k(c, t, g)) for c in C) + " |")
for g in (1, 0):
    print(f"| mean of 6 | {'ON' if g else 'OFF'} | " + " | ".join(f"{100 * sum(k(c, t, g)[0] / k(c, t, g)[1] for t in T) / 6:.1f}%" for c in C) + " |")
for c in C:
    h = holm([(t, k(c, t, 1), k(c, t, 0)) for t in T])
    print(f"\n{c}: ON vs OFF, Holm over 6: " + ", ".join(f"{t} {p:.2g}{'*' if p < .05 else ''}" for t, p in h.items()))
    if c != "pointing":
        for g in (1, 0):
            h = holm([(t, k(c, t, g), k("pointing", t, g)) for t in T])
            print(f"  {'ON' if g else 'OFF'} vs its main-study 4 px cell: " + ", ".join(f"{t} {p:.2g}{'*' if p < .05 else ''}" for t, p in h.items()))
    med = []
    for t in T:
        u = sorted(x for r in D[c] if r["task"] == t and r["geometry"] == 1 for x in (r.get("used_mm") or {}).values())
        med.append(f"{t} {u[len(u) // 2]:.0f}" if u else f"{t} -")
    print("  median used error ON, mm: " + ", ".join(med))
