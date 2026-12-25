#!/usr/bin/env python3
"""A camera read directly, on the command line, without one (synthetic test): what is refused, and in which words.

The hardware policy is a file that does not exist, so nothing can be opened, whatever this build has in it. No test gives an
open policy to the program: with a camera adapter in the build that would look for cameras.
"""

import os
import sys

from mscal_e2e import Cli, check

BOARD = '{"type":"checkerboard","rows":8,"cols":9,"square_size_m":0.06}'


def main():
    cli = Cli(sys.argv[1], "native_camera")
    policy = os.path.join(cli.root, "no-policy", "hardware.json")
    os.environ["MSCAL_HARDWARE_POLICY"] = policy
    try:
        devices = cli("devices")
        check("camera read directly:    not allowed" in devices, devices)
        gate = "device.gate.hardware" if "pylon" in devices.splitlines()[0] else "device.gate.build"
        out = os.path.join(cli.root, "rec")

        def refused(words, *args):
            p = cli.raw(*args, expect=None)
            check(p.returncode != 0 and words in p.stderr, (args, p.returncode, p.stdout, p.stderr))

        refused(gate, "record", "--pylon", "--duration", "1", "--out", out)
        refused(gate, "record", "--pylon", "--serial", "1", "--duration", "1", "--out", out)
        refused("--duration", "record", "--pylon", "--out", out)
        refused("give one of", "record", "--pylon", "--mock", "--duration", "1", "--out", out)
        refused("--pylon", "record", "--mock", "--serial", "1", "--out", out)
        cli("init", cli.ws)
        refused(gate, "collect", "camera", "--pylon", "--target", BOARD)
        refused("Only the camera", "collect", "camera-imu", "--pylon", "--target", BOARD)
        refused("give one of", "collect", "camera", "--pylon", "--ros2", "--target", BOARD)
        check(not os.path.exists(out) and not os.path.exists(os.path.dirname(policy)), "something was written")
        print("native camera, refusals: OK")
    finally:
        cli.cleanup()


if __name__ == "__main__":
    main()
