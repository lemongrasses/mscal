"""LANDING.md's run and verdict once more, for JUDGE_ROUND_2.md (branch work/lidar-imu-open-place-2): the same conditions on seeds never used, and what the check against the gyro costs and catches.

    KI52_BIN=<folder with scans and mscal> MSCAL_DATASETS=... python3 landing3.py run|time OUT [at once]
    ... python3 landing3.py table OUT <folder that holds the Python package rosbags>
"""
import json
import pathlib
import sys
import textwrap
from concurrent.futures import ThreadPoolExecutor

import faults
import landing
import quick_turns as qt
import surroundings as s

s.SEEDS, faults.SEEDS = range(361, 371), (371, 372)
GYRO = {"gyro_turning_share", "gyro_largest_step", "gyro_drift"}


def gyro(out):
    """G2 to G4 of GYRO_CHECK.md as counts."""
    clean = landing.rows(out / "clean/rows"); wrong = lambda r: bool(r["error"]) and not landing.within(r["error"], qt.LIMIT)
    by = lambda r: {c[0] for c in r["failed"] if c[1] != "advisory"}
    for motion in ("step2", "step3"):
        for way in s.WAYS:
            q = [r["ways"][way] for r in clean if r["motion"] == motion]; bare = [r for r in q if r["outcome"] == "passed" or (by(r) and by(r) <= GYRO)]
            print(f"gyro check, {motion} {way}: of {len(q)}, {len(bare)} pass without it; of these {sum(map(wrong, bare))} wrong, {sum(wrong(r) and bool(by(r) & GYRO) for r in bare)} of the wrong refused by it, "
                  f"{sum(not wrong(r) and bool(by(r) & GYRO) for r in bare)} right ones refused by it; right results that it objects to at all, {sum(bool(r['error']) and not wrong(r) and bool(by(r) & GYRO) for r in q)}")
    for f in sorted((out / "hilti").glob("*/ws/validations/*.json")):
        c = {x["id"]: (x["status"], x["value"]) for x in json.loads(f.read_text())["checks"] if x["id"] in GYRO}; print("gyro check, Hilti", f.parents[2].name, c)


MORE = (373, 374, 375, 376)


def more(out, at_once=None):
    """A2 of JUDGE_ROUND_2.md: foreign and blocked scans on four seeds more. Without `at_once` the verdict only."""
    if at_once:
        with ThreadPoolExecutor(at_once) as ex: list(ex.map(lambda j: faults.one(out / "more", *j), [(m, l, x, k) for x in MORE for l in faults.rec.LINES for m in faults.rec.MOTIONS for k in ("foreign", "blocked")])); return
    q = [json.loads(f.read_text()) for f in sorted((out / "more/rows").glob("*.json"))]; put = sum(len(r["at"]) for r in q); hit = sum(faults.found(r)["found"] for r in q if r["error"]); none = [r for r in q if not r["error"]]
    bad = [r for r in q if r["outcome"] == "passed" and r["error"] and not landing.within(r["error"], qt.LIMIT)]; lost = max((len(set(r["failed"]) - set(r["at"])) for r in q if r["kind"] == "foreign" and r["error"]), default=0)
    print(f"A2: {len(q)} of 48 recordings; no result {len(none)} (0), false scans counted {hit} of {put} (all), wrong and passed {len(bad)} (0), true scans failed with single false ones at most {lost} (5): "
          + ("INCOMPLETE" if len(q) != 48 else "HOLDS" if not none and hit == put and not bad and lost <= 5 else "FAILS"))


if __name__ == "__main__":
    out = pathlib.Path(sys.argv[2]).resolve(); out.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "table": landing.table(out, sys.argv[3]); print(); gyro(out); print(); more(out)
    elif sys.argv[1] == "time": landing.time_alone(out)
    elif sys.argv[1] == "more": more(out, int(sys.argv[3]))
    else: exec(compile(textwrap.dedent(pathlib.Path(landing.__file__).read_text().split('if __name__ == "__main__":')[1]), "landing", "exec"), vars(landing))  # its own run, with the seeds above
