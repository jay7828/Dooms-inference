#!/usr/bin/env python
"""Analysis of the pointing-error study, as fixed in docs/study/pointing-error-plan.md (needs scipy)."""
import json
import math
import sys
from pathlib import Path

from scipy.stats import fisher_exact

ROOT = Path(__file__).resolve().parents[2]
D = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "runs/study/pointing"
POOLED = ["cube_lifting", "cube_stack", "cube_restack", "nut_assembly", "two_arm_lift", "two_arm_handover"]
rows = [json.loads(l) for f in D.glob("*.jsonl") for l in f.read_text().splitlines()]
S = sorted({r["sigma"] for r in rows})
print("episodes", len(rows), "simulator crashes", sum("crash" in r for r in rows), [r["crash"] for r in rows if "crash" in r][:3])
cell = lambda t, g, s: [r for r in rows if r["task"] == t and r["geometry"] == g and r["sigma"] == s]
k = lambda c: sum(r["success"] for r in c)


def wilson(x, n, z=1.96):
    p, d = x / n, 1 + z * z / n
    c, h = (p + z * z / 2 / n) / d, z * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n) / d
    return f"{100 * (c - h):.0f}-{100 * (c + h):.0f}%"


print("\n| task | geometry | " + " | ".join(f"{s:g} px" for s in S) + " |\n|---|---|" + "---|" * len(S))
for t in POOLED + ["spill_wipe"]:
    for g in (1, 0):
        print(f"| {t} | {'ON' if g else 'OFF'} | " + " | ".join(f"{k(c)}/{len(c)}" if (c := cell(t, g, s)) else "-" for s in S) + " |")
for g in (1, 0):
    print(f"| mean of 6 | {'ON' if g else 'OFF'} | " + " | ".join(
        f"{100 * sum(k(cell(t, g, s)) / len(cell(t, g, s)) for t in POOLED) / 6:.0f}%" if all(cell(t, g, s) for t in POOLED) else "-" for s in S) + " |")


def test(s):
    out = []
    for t in POOLED:
        a, b = cell(t, 1, s), cell(t, 0, s)
        if a and b:
            p = fisher_exact([[k(a), len(a) - k(a)], [k(b), len(b) - k(b)]])[1]
            out.append([p, t, k(a), len(a), k(b), len(b)])
    out.sort()
    m, run = len(out), 0.0
    for i, o in enumerate(out):
        run = max(run, min(1.0, o[0] * (m - i)))
        o.append(run)
    return out


for s in S:
    print(f"\nsigma {s:g} px: Fisher two-sided, Holm-corrected over 6 tasks" + (" (PRIMARY)" if s == 4 else ""))
    for p, t, a, n, b, m, h in test(s):
        print(f"  {t:<17} ON {a}/{n} ({wilson(a, n)})  OFF {b}/{m} ({wilson(b, m)})  p={p:.2g} Holm={h:.2g} {'*' if h < .05 else ''}{' ON worse' if a / n < b / m else ''}")
print("\npointed -> used error of all first groundings, median mm (ON):")
for t in POOLED:
    for s in (4.0, 8.0):
        c = [r for r in cell(t, 1, s) if r.get("pointed_mm")]
        P = sorted(x for r in c for x in r["pointed_mm"].values())
        U = sorted(x for r in c for x in r["used_mm"].values())
        if P:
            print(f"  {t:<17} {s:g} px: {P[len(P) // 2]:.0f} -> {U[len(U) // 2]:.0f}")
if 4.0 in S and 0.0 in S:
    sig = [t for p, t, a, n, b, m, h in test(4.0) if h < 0.05 and a / n > b / m]
    worse = [t for p, t, a, n, b, m, h in test(0.0) if h < 0.05 and a / n < b / m]
    print(f"\nGATE 1: better at 4 px on {len(sig)}/6 {sig}; worse at 0 px: {worse} -> {'PASS' if len(sig) >= 3 and not worse else 'FAIL'}")
