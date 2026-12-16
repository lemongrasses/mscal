"""Helpers for CLI end-to-end tests: run the real `mscal` binary in a temp workspace."""

import json
import os
import shutil
import subprocess
import sys
import tempfile

SKIP = 77  # ctest SKIP_RETURN_CODE


class Cli:
    def __init__(self, binary, name):
        self.binary = binary
        self.root = tempfile.mkdtemp(prefix=f"mscal_e2e_{name}_")
        self.ws = os.path.join(self.root, "ws")

    def raw(self, *args, expect=0):
        """The whole result, for a test that reads the error text as well as the exit code."""
        env = dict(os.environ, MSCAL_WORKSPACE=self.ws)
        p = subprocess.run([self.binary, *args], env=env, capture_output=True, text=True)
        if expect is not None and p.returncode != expect:
            sys.stderr.write(f"$ mscal {' '.join(args)}\n{p.stdout}\n{p.stderr}\n")
            raise AssertionError(f"exit {p.returncode}, expected {expect}: mscal {' '.join(args)}")
        return p

    def __call__(self, *args, expect=0):
        return self.raw(*args, expect=expect).stdout.strip()

    def latest_run(self):
        runs = sorted(d for d in os.listdir(os.path.join(self.ws, "runs")) if not d.endswith(".partial"))
        with open(os.path.join(self.ws, "runs", runs[-1], "run.json")) as f:
            return json.load(f)

    def run_dir(self, run_id):
        return os.path.join(self.ws, "runs", run_id)

    def cleanup(self):
        shutil.rmtree(self.root, ignore_errors=True)


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)


def slot_of(cli):
    for line in cli("status").splitlines():
        if line.startswith("camera_intrinsics:"):
            return line.strip()
    raise AssertionError("no camera_intrinsics slot in status")
