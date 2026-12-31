"""For the program of the branch work/lidar-imu-open-place, which is not on next. LANDING.md's run and verdict once more, for JUDGE_OPEN_PLACE.md: the same conditions on seeds never used, and what the check against the gyro costs and catches.

    KI52_BIN=<folder with scans and mscal> MSCAL_DATASETS=... python3 landing2.py run|time OUT [at once]
    ... python3 landing2.py table OUT <folder that holds the Python package rosbags>
"""
import json
import pathlib
import sys
import textwrap

import faults
import landing
import quick_turns as qt
import surroundings as s

s.SEEDS, faults.SEEDS = range(341, 351), (351, 352)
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


if __name__ == "__main__":
    out = pathlib.Path(sys.argv[2]).resolve(); out.mkdir(parents=True, exist_ok=True)
    if sys.argv[1] == "table": landing.table(out, sys.argv[3]); print(); gyro(out)
    elif sys.argv[1] == "time": landing.time_alone(out)
    else: exec(compile(textwrap.dedent(pathlib.Path(landing.__file__).read_text().split('if __name__ == "__main__":')[1]), "landing", "exec"), vars(landing))  # its own run, with the seeds above
