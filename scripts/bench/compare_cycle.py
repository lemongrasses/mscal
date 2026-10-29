"""Compares baseline and new validation outcomes of the same sealed runs (revalidate.py output), per kind:
outcome transitions, false acceptance / rejection against the plan's criteria, the intrinsics gross-error
lens (> 10 px model RMS) and possible false rejections (<= 3 px newly rejected), the checks behind every
change. Markdown on stdout.

usage: python3 -I scripts/bench/compare_cycle.py <revalidation.jsonl>
"""
import collections
import json
import sys

rows = [json.loads(l) for l in open(sys.argv[1])]
for kind in ["camera_intrinsics", "camera_imu", "lidar_camera", "lidar_imu"]:
    rs = [r for r in rows if r["kind"] == kind]
    if not rs:
        continue
    print(f"\n## {kind} ({len(rs)} sealed runs re-validated)\n")
    trans = collections.Counter((r["baseline_outcome"], r["new"]["outcome"]) for r in rs)
    print("| Baseline → new | runs |\n|---|---|")
    for (a, b), n in sorted(trans.items()):
        print(f"| {a} → {b} | {n} |")
    # false acceptance / rejection against the plan's criteria (succeeded runs with a reference)
    ref = [r for r in rs if r["status"] == "succeeded" and r["accurate"] is not None]
    for label, key in (("baseline", "baseline_outcome"), ("new", None)):
        out = (lambda r: r["baseline_outcome"]) if key else (lambda r: r["new"]["outcome"])
        fa = sum(out(r) == "passed" and not r["accurate"] for r in ref)
        fr = sum(out(r) != "passed" and r["accurate"] for r in ref)
        print(f"\n{label}: false acceptance {fa}, false rejection {fr} (of {len(ref)} with a reference)", end="")
    print()
    if kind == "camera_intrinsics":
        gross = [r for r in ref if (r["error"] or {}).get("rms_px", 0) > 10]
        print(f"\nGross errors (model difference > 10 px RMS): {len(gross)}; passed at baseline "
              f"{sum(r['baseline_outcome'] == 'passed' for r in gross)}, passed now {sum(r['new']['outcome'] == 'passed' for r in gross)}")
        fine = [r for r in ref if (r["error"] or {}).get("rms_px", 99) <= 3 and r["baseline_outcome"] == "passed" and r["new"]["outcome"] != "passed"]
        print(f"Possible false rejections (≤ 3 px RMS, passed before, rejected now): {len(fine)}")
        for r in fine:
            print(f"  - {r['case']}: {r['summary']}; now fails "
                  f"{', '.join(c['id'] for c in r['new']['not_passed'] if c['class'] != 'advisory')}")
        still = [r for r in gross if r["new"]["outcome"] == "passed"]
        print(f"Gross errors still passing: {len(still)}")
        for r in still:
            print(f"  - {r['case']}: {r['summary']}")
    changed = [r for r in rs if r["baseline_outcome"] != r["new"]["outcome"]]
    why = collections.Counter()
    for r in changed:
        for c in r["new"]["not_passed"]:
            if c["class"] != "advisory":
                why[c["id"]] += 1
    if changed:
        print(f"\nChecks not passed in the {len(changed)} changed runs: " + ", ".join(f"{k} {n}" for k, n in why.most_common()))
    if kind in ("lidar_camera", "lidar_imu"):
        print(f"Validation records with accuracy_acceptance not_accepted: "
              f"{sum((r['new'].get('accuracy_acceptance') or {}).get('status') == 'not_accepted' for r in rs)} of {len(rs)}")
    adv = collections.Counter(c["id"] for r in rs for c in r["new"]["not_passed"] if c["class"] == "advisory")
    if adv:
        print("Advisory checks not passed (do not decide): " + ", ".join(f"{k} {n}" for k, n in adv.most_common()))
    by_ds = collections.defaultdict(lambda: [0, 0, 0])
    for r in rs:
        k = r["dataset"].split("/")[0] + "/" + r["dataset"].split("/")[1].split("_")[0] if kind == "camera_intrinsics" else r["dataset"].split("/")[0]
        by_ds[k][0] += 1
        by_ds[k][1] += r["baseline_outcome"] == "passed"
        by_ds[k][2] += r["new"]["outcome"] == "passed"
    print("\n| Dataset group | runs | passed (baseline) | passed (new) |\n|---|---|---|---|")
    for k, (n, a, b) in sorted(by_ds.items()):
        print(f"| {k} | {n} | {a} | {b} |")
