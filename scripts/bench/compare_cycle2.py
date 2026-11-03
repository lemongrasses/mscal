"""Intrinsics validator 1.1 -> 1.2 (benchmark plan addendum 2): pairs the cycle-1 and cycle-2 re-validations of
the same sealed runs; transitions per dataset family with the checks behind them, the runs that still pass, and
the gross / accuracy lens of the plan. Markdown on stdout.

usage: python3 -I scripts/bench/compare_cycle2.py <cycle1_revalidation.jsonl> <cycle2_revalidation.jsonl>
"""
import collections
import json
import sys

before = {json.loads(l)["case"]: json.loads(l) for l in open(sys.argv[1])}
after = {json.loads(l)["case"]: json.loads(l) for l in open(sys.argv[2])}


def family(case):
    if case.startswith("tumvi/calib-cam1_1024"):
        return "TUM-VI 1024"
    if case.startswith("tumvi"):
        return "TUM-VI 512"
    return case.split("/")[0]


for kind in ("camera_intrinsics", "camera_imu"):
    cases = [c for c in after if after[c]["kind"] == kind and c in before]
    print(f"\n## {kind}: validator before (cycle 1) -> after (cycle 2), {len(cases)} sealed runs\n")
    trans = collections.Counter((family(c), before[c]["new"]["outcome"], after[c]["new"]["outcome"]) for c in cases)
    print("| Family | 1.1 → 1.2 | runs |\n|---|---|---|")
    for (f, a, b), n in sorted(trans.items()):
        print(f"| {f} | {a} → {b} | {n} |")
    if kind != "camera_intrinsics":
        continue
    why = collections.Counter()
    for c in cases:
        if before[c]["new"]["outcome"] == "passed" and after[c]["new"]["outcome"] != "passed":
            ids = tuple(sorted(x["id"] for x in after[c]["new"]["not_passed"] if x["class"] != "advisory" and x["status"] == "failed"))
            why[(family(c), ids)] += 1
    print("\nNewly rejected, by the checks that fail (non-advisory):\n\n| Family | failing checks | runs |\n|---|---|---|")
    for (f, ids), n in sorted(why.items()):
        print(f"| {f} | {', '.join(ids)} | {n} |")
    ref = [c for c in cases if after[c]["status"] == "succeeded" and after[c]["accurate"] is not None]
    for label, src in (("1.1", before), ("1.2", after)):
        passed = [c for c in ref if src[c]["new"]["outcome"] == "passed"]
        gross = [c for c in passed if (src[c]["error"] or {}).get("rms_px", 0) > 10]
        fa = [c for c in passed if not src[c]["accurate"]]
        fr = [c for c in ref if src[c]["new"]["outcome"] != "passed" and src[c]["accurate"]]
        print(f"\n{label}: passed {len(passed)} of {len(ref)} with a reference; gross (> 10 px) passed {len(gross)}; "
              f"false acceptance (1 px criterion) {len(fa)}; false rejection {len(fr)}")
    print("\nStill passing with 1.2:\n")
    for c in sorted(c for c in cases if after[c]["new"]["outcome"] == "passed"):
        print(f"- {c}: {after[c].get('summary', '')}")
    newly = [c for c in ref if before[c]["new"]["outcome"] == "passed" and after[c]["new"]["outcome"] != "passed"
             and (after[c]["error"] or {}).get("rms_px", 99) <= 3]
    print(f"\nPossible false rejections against 1.1 (≤ 3 px central-90 % RMS, passed with 1.1, rejected now): {len(newly)}")
    print(collections.Counter(family(c) for c in newly))
