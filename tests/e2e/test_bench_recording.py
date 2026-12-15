"""mscal-bench-recording runs, reports what it measured and cleans up (function only: speeds are not checked here).

usage: test_bench_recording.py <path to mscal-bench-recording>
"""

import json
import os
import shutil
import subprocess
import sys
import tempfile

from mscal_e2e import check

BENCH = sys.argv[1]


def bench(*args, home):
    return subprocess.run([BENCH, *map(str, args)], capture_output=True, text=True, env=dict(os.environ, HOME=home))


def main():
    root = tempfile.mkdtemp(prefix="mscal_bench_")
    try:
        out, js = os.path.join(root, "new", "out"), os.path.join(root, "r.json")
        small = ("--sizes", "320x240", "--formats", "mono8,bayer_rggb12,bgr8", "--threads", "1,2", "--frames", 5, "--disk-mib", 8, "--min-free-mb", 1)
        p = bench("--out", out, "--json", js, "--minutes", 0.1, "--fps", 20, "--report-s", 2, "--note", "test", *small, home=root)
        print(p.stdout)
        check(p.returncode in (0, 3), (p.returncode, p.stderr))  # 3: too slow here (emulation, a loaded machine)
        with open(js) as f:
            r = json.load(f)
        check(len(r["peak"]) == 6 and all(x["fps"] > 0 and x["mb_per_frame"] > 0 for x in r["peak"]), r["peak"])
        check(r["disk_mb_per_s"] > 0 and r["note"] == "test" and r["host"]["machine"] == os.uname().machine, r["host"])
        s = r["sustained"]
        check(s["frames"] == 120 and s["written"] + s["dropped"] == 120 and s["on_disk"] == s["written"], s)
        check(s["kept_up"] == (p.returncode == 0), (p.returncode, s))
        check(not s["kept_up"] or s["dropped"] == 0, s)
        check(s["timeline"], s)
        check(not os.path.exists(out), "the test files were left behind")

        # A rate nothing can keep: it must say so (exit 3), not report success.
        p = bench("--out", out, "--json", js, "--minutes", 0.03, "--fps", 1000, "--sustained-size", "2448x2048", "--sustained-format", "bgr8",
                  "--sustained-threads", 1, *small, home=root)
        check(p.returncode == 3 and "DID NOT KEEP UP" in p.stdout, (p.returncode, p.stdout[-400:], p.stderr))
        with open(js) as f:
            check(json.load(f)["sustained"]["kept_up"] is False, "kept_up")

        # An existing folder is never used (it would be removed), and bad input writes nothing.
        keep = os.path.join(root, "mine")
        os.makedirs(keep)
        with open(os.path.join(keep, "file"), "w") as f:
            f.write("x")
        check(bench("--out", keep, *small, home=root).returncode == 1 and os.listdir(keep) == ["file"], "an existing folder was touched")
        for bad in (("--sizes", "0x0"), ("--formats", "bayer_xxxx8"), ("--sizes", "640x480px")):
            check(bench("--out", out, *bad, home=root).returncode == 1 and not os.path.exists(out), bad)
        check(not os.path.exists(os.path.join(root, ".config")), "a configuration was written")
        print("e2e_bench_recording: OK")
    finally:
        shutil.rmtree(root)


if __name__ == "__main__":
    main()
