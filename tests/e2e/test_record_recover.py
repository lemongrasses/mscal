#!/usr/bin/env python3
"""A recording process killed mid-run, end to end through the CLI (docs/devices.md "Reliability").

`mscal record --mock --realtime` (the simulated rig, paced like a live device) is killed with SIGKILL; the folder's
manifest still says `recording`. `record check` reports it, `dataset import` refuses it, `record recover` keeps the
complete rows and marks it `interrupted`, then it imports and checks clean; a second recover is refused.
Simulated devices only; no hardware.

usage: test_record_recover.py <path to mscal>
"""

import json
import os
import signal
import subprocess
import sys
import time

from mscal_e2e import Cli, check


def main():
    binary = sys.argv[1]
    cli = Cli(binary, "record_recover")
    try:
        rec = os.path.join(cli.root, "rec")
        p = subprocess.Popen([binary, "record", "--mock", "--realtime", "--duration", "30", "--out", rec, "--min-free-mb", "1"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(200):
            if os.path.exists(os.path.join(rec, "capture.json")):
                break
            time.sleep(0.01)
        time.sleep(2.0)
        p.send_signal(signal.SIGKILL)
        p.wait()
        check(p.returncode == -signal.SIGKILL, f"the recording was not killed: {p.returncode}")
        with open(os.path.join(rec, "capture.json")) as f:
            check(json.load(f)["state"] == "recording", "a killed recording's manifest says recording")

        out = cli("record", "check", rec, expect=3)
        check("state recording" in out and "run mscal record recover" in out, out)
        cli("init", cli.ws)
        p2 = subprocess.run([binary, "dataset", "import", rec, "--reader", "euroc_asl"], capture_output=True, text=True,
                            env=dict(os.environ, MSCAL_WORKSPACE=cli.ws))
        check(p2.returncode != 0 and "dataset.interrupted" in p2.stderr, f"import of an interrupted folder: {p2.stderr}")

        out = cli("record", "recover", rec)
        print(out)
        check("state interrupted" in out and "consistent" in out and "not consistent" not in out, out)
        with open(os.path.join(rec, "capture.json")) as f:
            m = json.load(f)
        imu = next(s for s in m["streams"] if s["name"] == "imu0")
        check(imu["written"] > 200, f"about 2 s of 200 Hz IMU survived, got {imu['written']}")
        check("recovered" in m and m["state"] == "interrupted", "the manifest records the recovery")

        out = cli("dataset", "import", rec, "--reader", "euroc_asl")
        check("was interrupted and recovered" in out, out)
        check("consistent" in cli("record", "check", rec), "a recovered folder checks clean")
        cli("record", "recover", rec, expect=1)
        print("record_recover: killed recording recovered and imported")
    finally:
        cli.cleanup()


if __name__ == "__main__":
    main()
