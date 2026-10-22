"""CLI end to end for IMU noise on the committed MATLAB fixture (no external data).

The fixture is only 82 s long, so acceptance must FAIL on the duration check and adoption must
be refused: this exercises the validator and adoption rules, not noise accuracy (that is covered
by test_imu_noise and the TUM-VI dataset test).

usage: test_cli_imu.py <path to mscal>
"""

import json
import os
import sys

from mscal_e2e import Cli, check

FIXTURE = os.path.join(os.path.dirname(__file__), "..", "fixtures", "imu_allan", "matlab_reference_input.csv")


def main():
    cli = Cli(sys.argv[1], "imu")
    try:
        cli("init", cli.ws)
        cli("sensor", "add", "imu0", "--role", "imu")
        out = cli("dataset", "import", os.path.abspath(FIXTURE), "--bind", "imu=imu0")
        check("imu_csv" in out and "8192 items" in out, out)
        cli("task", "create", "--kind", "imu_noise", "--sensor", "imu0", "--dataset", "latest")
        out = cli("run", "latest")
        check("succeeded" in out and "gyro  x" in out, out)
        run = cli.latest_run()
        check(run["result"]["kalibr"]["gyroscope_noise_density"] > 0, "noise density present")

        out = cli("validate", "latest", expect=3)
        check(": failed" in out.splitlines()[0], out)
        check(any(l.split()[:3] == ["failed", "required", "duration_s"] for l in out.splitlines()), out)
        cli("adopt", "latest", "--yes", expect=1)

        exp = os.path.join(cli.root, "export")
        out = cli("export", "--run", "latest", "--validation", "latest", "--out", exp)
        check(out.startswith("DIAGNOSTIC"), out)
        for f in ("calibration.json", "imu.yaml", "report.html"):
            check(os.path.exists(os.path.join(exp, f)), f"missing {f}")
        with open(os.path.join(exp, "calibration.json")) as f:
            check(json.load(f)["status"] == "diagnostic", "diagnostic status")
        print("e2e_cli_imu: OK")
        return 0
    finally:
        cli.cleanup()


if __name__ == "__main__":
    sys.exit(main())
