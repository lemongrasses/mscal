#!/usr/bin/env python3
"""scripts/jetson_tests.sh and jetson_side.py against a stand-in on this PC: nothing is connected to. Run by hand.

usage: jetson_standin.py [case ...]

`ssh` is a script that runs the command here, with another HOME. Each case has a process space (unshare) and a copy of
the CI scripts of its own, so that neither this PC's programs nor a real Jetson matter and the cases can run side by
side. The "build" is a few shell scripts.
"""

import concurrent.futures
import glob
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CASES = {}


def case(f):
    CASES[f.__name__] = f
    return f


class Standin:
    def __init__(self):
        self.dir = tempfile.mkdtemp(prefix="mscal_standin_")
        self.home = os.path.join(self.dir, "home")
        self.log = os.path.join(self.dir, "ssh.log")
        self.others = []
        os.makedirs(self.home)
        os.makedirs(os.path.join(self.dir, "path"))
        self.script("path/ssh", f"""#!/bin/bash
# ssh stand-in: drops the options and the host, runs the rest with the other HOME
[ -e {self.dir}/offline ] && {{ echo "ssh: connect to host standin port 22: No route to host" >&2; exit 255; }}
while [ $# -gt 0 ]; do case "$1" in -o | -l) shift 2 ;; -O) exit 0 ;; -*) shift ;; *) break ;; esac; done
shift
echo "$*" | head -c 200 >> {self.log}; echo >> {self.log}
cd {self.home} && HOME={self.home} exec bash -c "$*"
""")
        # The PC's side, with a results folder of its own.
        shutil.copytree(f"{ROOT}/scripts", self.dir + "/pc/scripts", ignore=shutil.ignore_patterns("dev.local.sh", "__pycache__"))
        os.makedirs(self.dir + "/pc/tests")
        shutil.copy(f"{ROOT}/tests/expected_skips.txt", self.dir + "/pc/tests")
        self.bundle("exit 0")

    def script(self, name, text):
        path = os.path.join(self.dir, name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            f.write(text)
        os.chmod(path, 0o755)
        return path

    def bundle(self, heavy, timing="exit 0"):
        """A build with three heavy tests, one of the label timing and the one that must not run."""
        src = os.path.join(self.dir, "bundle/src")
        shutil.rmtree(src, ignore_errors=True)
        os.makedirs(src + "/build/package/bin")
        os.makedirs(src + "/scripts")
        for f in ("ci_tests.sh", "dev.sh"):
            shutil.copy(f"{ROOT}/scripts/{f}", src + "/scripts")
        shutil.copy(f"{ROOT}/CMakePresets.json", src)
        for p in ("mscal", "mscal-gui", "mscal-bench-recording"):
            shutil.copy("/bin/true", f"{src}/build/package/bin/{p}")
        shutil.copy("/bin/sleep", f"{src}/build/package/bin/test_long")
        self.script("bundle/src/tests/heavy.sh", "#!/bin/bash\n" + heavy + "\n")
        self.script("bundle/src/tests/timing.sh", "#!/bin/bash\n" + timing + "\n")
        self.script("bundle/src/tests/env.sh", """#!/bin/bash
case "$HOME$TMPDIR$XDG_CONFIG_HOME" in *mscal-ci/home*mscal-ci/tmp*mscal-ci/home*) ;; *) echo "folders: $HOME $TMPDIR"; exit 1 ;; esac
[ -n "$MSCAL_HARDWARE_POLICY" ] && [ ! -e "$MSCAL_HARDWARE_POLICY" ] || exit 2
[ -z "$DISPLAY$ROS_DOMAIN_ID$SSH_AUTH_SOCK" ] || exit 3
[ "$MSCAL_TEST_TREE" = "$1" ] || { echo "tree $MSCAL_TEST_TREE, not $1"; exit 4; }
mscal; [ $? = 99 ] || { echo "mscal by name is not caught"; exit 5; }
""")
        with open(src + "/build/package/CTestTestfile.cmake", "w") as f:
            f.write("""add_test(Heavy.One "/src/tests/heavy.sh" "/src")
add_test(Heavy.Environment "/src/tests/env.sh" "/src")
add_test(Heavy.Program "/src/build/package/bin/mscal")
add_test(Timing.One "/src/tests/timing.sh")
set_tests_properties(Timing.One PROPERTIES LABELS "timing")
add_test(Ros2.TheListenerReceivesFromARunningDriver "/bin/false")
""")

    def start(self, args, **kw):
        """Something else that runs on the stand-in."""
        p = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True, **kw)
        self.others.append(p)
        time.sleep(0.4)
        return p

    def aio_record(self, body):
        """`python3 -m aio_record`, as the rig's service runs all day."""
        os.makedirs(self.dir + "/py", exist_ok=True)
        with open(self.dir + "/py/aio_record.py", "w") as f:
            f.write(body)
        return self.start([sys.executable, "-m", "aio_record"], cwd=self.dir + "/py")

    def recorder(self, module, *args):
        """A recording as aio_record starts it: a module of its own, in its own session (its source, 2026-12-22)."""
        os.makedirs(self.dir + "/rec/aio_record", exist_ok=True)
        for name in ("__init__", module):
            with open(f"{self.dir}/rec/aio_record/{name}.py", "w") as f:
                f.write("" if name == "__init__" else "import time; time.sleep(600)")
        return self.start([sys.executable, "-m", "aio_record." + module, *args], cwd=self.dir + "/rec")

    def ci(self, env=None, wait=True):
        e = dict(os.environ, PATH=f"{self.dir}/path:{os.environ['PATH']}", MSCAL_CI_JETSON="nobody@standin.invalid", MSCAL_CI_POLL_S="1",
                 MSCAL_CI_JETSON_MAX_LOAD="1000")
        e.update(env or {})
        p = subprocess.Popen([f"{self.dir}/pc/scripts/jetson_tests.sh", "--bundle", self.dir + "/bundle"], env=e, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True)
        if not wait:
            return p
        out = p.communicate(timeout=180)[0]
        return p.returncode, out

    def folder(self):
        return self.home + "/mscal-ci"

    def close(self):
        for p in self.others:
            p.kill()
            p.wait()
        shutil.rmtree(self.dir, ignore_errors=True)


def expect(cond, what):
    if not cond:
        raise AssertionError(what)


def sleeps(seconds):
    """The processes `sleep <seconds>` that run now."""
    out = []
    for path in glob.glob("/proc/[0-9]*/cmdline"):
        try:
            with open(path, "rb") as f:
                if f.read().split(b"\0")[:2] == [b"sleep", str(seconds).encode()]:
                    out.append(path.split("/")[2])
        except OSError:
            pass
    return out


def wait_for(f, what, seconds=40):
    end = time.monotonic() + seconds
    while not f():
        expect(time.monotonic() < end, f"waited in vain: {what}")
        time.sleep(0.1)


def used_nothing(s, r, why):
    expect(r[0] == 3 and why in r[1], f"exit {r[0]}: {r[1]}")
    expect(not os.path.exists(s.folder()), "the folder is left")


@case
def passes(s):
    r = s.ci()
    expect(r[0] == 0 and "4 tests: 4 passed" in r[1], f"exit {r[0]}: {r[1]}")
    expect(not os.path.exists(s.folder()), "the folder is left")


@case
def a_failed_test_fails(s):
    s.bundle("echo wrong value; exit 1")
    r = s.ci()
    expect(r[0] == 1 and "FAILED: Heavy.One" in r[1] and "4 tests: 3 passed" in r[1], f"exit {r[0]}: {r[1]}")
    expect(not os.path.exists(s.folder()), "the folder is left")


@case
def a_failed_timing_test_fails(s):
    s.bundle("exit 0", timing="exit 1")
    r = s.ci()
    expect(r[0] == 1 and "FAILED: Timing.One" in r[1], f"exit {r[0]}: {r[1]}")


@case
def a_skipped_test_that_is_not_allowed_fails(s):
    s.bundle("exit 0")
    with open(s.dir + "/bundle/src/build/package/CTestTestfile.cmake", "a") as f:
        f.write('add_test(New.Skipped "/bin/sh" "-c" "exit 77")\nset_tests_properties(New.Skipped PROPERTIES SKIP_RETURN_CODE 77)\n')
    r = s.ci()
    expect(r[0] == 1 and "not expected here: New.Skipped" in r[1], f"exit {r[0]}: {r[1]}")


@case
def not_reachable(s):
    open(s.dir + "/offline", "w").close()
    used_nothing(s, s.ci(), "no connection")


@case
def drivers_and_idle_aio_record_are_not_busy(s):
    # Its page keeps starting short commands (ping, ip, systemctl show, chronyc), and leaves some not waited for.
    s.aio_record("""import subprocess, time
f = open('notes.txt', 'w'); g = open('old.db3', 'w'); g.close(); h = open('old.db3')
kept = subprocess.Popen(['true'])
while True: subprocess.run(['sleep', '0.7'])""")
    s.start(["bash", "-c", "exec -a pylon_ros2_camera_wrapper sleep 600"])
    r = s.ci()
    expect(r[0] == 0, f"exit {r[0]}: {r[1]}")


@case
def aio_record_writes_a_bag_itself(s):
    s.aio_record("import time; f = open('rec_0.db3', 'w'); time.sleep(600)")
    used_nothing(s, s.ci(), "is writing rec_0.db3")


@case
def aio_record_has_a_child_that_stays(s):
    s.aio_record("import subprocess; subprocess.run(['sleep', '600'])")
    time.sleep(11)
    used_nothing(s, s.ci(), "aio_record has had a child process")


@case
def aio_record_records_topics(s):
    s.recorder("bag_record", "bag_20261222_170000", "/imu")
    used_nothing(s, s.ci(), "aio_record is recording or saving")


@case
def aio_record_records_the_lidar(s):
    s.recorder("osf_live", "osf_20261222_170000.osf", "host", "eth0")
    used_nothing(s, s.ci(), "aio_record is recording or saving")


@case
def aio_record_converts_a_recording(s):
    s.recorder("osf_record", "osf_20261222_170000.osf", "/ouster")
    used_nothing(s, s.ci(), "aio_record is recording or saving")


@case
def an_osf_file_is_written(s):
    s.start([sys.executable, "-c", "import time; f = open('a.osf', 'w'); time.sleep(600)"], cwd=s.dir)
    used_nothing(s, s.ci(), "is writing a.osf")


@case
def the_name_of_a_recorder_in_a_shell_is_not_one(s):
    s.start(["bash", "-c", "sleep 600; : python3 -m aio_record.osf_live x.osf"])
    r = s.ci()
    expect(r[0] == 0, f"exit {r[0]}: {r[1]}")


@case
def a_lidar_recording_starts_during_the_run(s):
    s.bundle("sleep 661")
    p = s.ci(wait=False)
    wait_for(lambda: sleeps(661), "the test runs")
    s.recorder("osf_live", "osf_20261222_170000.osf", "host", "eth0")
    out = p.communicate(timeout=60)[0]
    used_nothing(s, (p.returncode, out), "aio_record is recording or saving")
    expect(not sleeps(661), "the test still runs")


@case
def a_ros_bag_is_recorded(s):
    ros2 = s.script("other/ros2", "import time; time.sleep(600)")
    s.start([sys.executable, ros2, "bag", "record", "-a"])
    used_nothing(s, s.ci(), "a ROS bag is being recorded")


@case
def someone_uses_mscal(s):
    shutil.copy("/bin/sleep", s.dir + "/mscal-gui")
    s.start([s.dir + "/mscal-gui", "600"])
    used_nothing(s, s.ci(), "mscal-gui is running")


@case
def too_much_load(s):
    used_nothing(s, s.ci({"MSCAL_CI_JETSON_MAX_LOAD": "-1"}), "the load is")


@case
def a_recording_starts_during_the_run(s):
    # One test leaves its process group and its session: it must be stopped too. Somebody else's sleep must not.
    s.bundle("setsid sleep 611 & sleep 612")
    other = s.start(["sleep", "613"])
    p = s.ci(wait=False)
    wait_for(lambda: sleeps(611) and sleeps(612), "the tests run")
    s.aio_record("import time; f = open('rec_1.mcap', 'w'); time.sleep(600)")
    began = time.monotonic()
    wait_for(lambda: not sleeps(611) and not sleeps(612), "the tests are stopped", 20)
    print(f"    stopped after {time.monotonic() - began:.1f} s")
    out = p.communicate(timeout=60)[0]
    used_nothing(s, (p.returncode, out), "is writing rec_1.mcap")
    expect("stopped at 20" in out, out)
    expect(other.poll() is None, "another process was stopped")


@case
def someone_starts_mscal_during_the_run(s):
    s.bundle("sleep 651")
    p = s.ci(wait=False)
    wait_for(lambda: sleeps(651), "the test runs")
    shutil.copy("/bin/sleep", s.dir + "/mscal")
    s.start([s.dir + "/mscal", "600"])
    out = p.communicate(timeout=60)[0]
    used_nothing(s, (p.returncode, out), "mscal is running")
    expect(not sleeps(651), "the test still runs")


@case
def its_own_ended_mscal_is_not_someone_elses(s):
    # Ended and not yet waited for by its parent: such a process has no environment any more. And many short ones.
    s.bundle(f"""exec {sys.executable} -c '
import subprocess, sys, time
kept = subprocess.Popen([sys.argv[1]])
end = time.monotonic() + 8
while time.monotonic() < end: subprocess.run([sys.argv[1]])
' "$1/build/package/bin/mscal\"""")
    r = s.ci()
    expect(r[0] == 0, f"exit {r[0]}: {r[1]}")


@case
def killed_tests_are_not_failed_tests(s):
    # As when the memory runs out: no results, and nothing that says a test failed.
    s.bundle("kill -9 $(pgrep -x ctest)")
    used_nothing(s, s.ci(), "ended without all results")


@case
def killed_after_a_failed_test_fails(s):
    s.bundle("sleep 5; kill -9 $(pgrep -x ctest)")
    with open(s.dir + "/bundle/src/build/package/CTestTestfile.cmake", "a") as f:
        f.write('add_test(New.Fails "/bin/false")\n')
    r = s.ci()
    expect(r[0] == 1 and "New.Fails" in r[1], f"exit {r[0]}: {r[1]}")


@case
def the_pc_goes_silent(s):
    s.bundle("sleep 621")
    p = s.ci({"MSCAL_CI_SILENT_S": "4", "MSCAL_CI_LOST_S": "3"}, wait=False)
    wait_for(lambda: sleeps(621), "the test runs")
    open(s.dir + "/offline", "w").close()
    out = p.communicate(timeout=60)[0]
    expect(p.returncode == 3 and "connection was lost" in out, f"exit {p.returncode}: {out}")
    wait_for(lambda: not sleeps(621) and not os.path.exists(s.folder()), "it stops and cleans up alone", 30)


@case
def the_other_side_dies(s):
    s.bundle("sleep 631")
    p = s.ci(wait=False)
    wait_for(lambda: sleeps(631), "the test runs")
    with open(s.folder() + "/out/status.json") as f:
        os.kill(json.load(f)["pid"], signal.SIGKILL)
    out = p.communicate(timeout=60)[0]
    used_nothing(s, (p.returncode, out), "ended without a result")
    expect(not sleeps(631), "the test still runs")


@case
def stopped_from_the_pc(s):
    s.bundle("sleep 641")
    p = s.ci(wait=False)
    wait_for(lambda: sleeps(641), "the test runs")
    p.send_signal(signal.SIGTERM)
    p.communicate(timeout=60)
    expect(p.returncode == 130 and not sleeps(641) and not os.path.exists(s.folder()), f"exit {p.returncode}: something is left")


@case
def two_runs_at_once(s):
    s.bundle("sleep 8")
    p = s.ci(wait=False)
    wait_for(lambda: sleeps(8), "the first runs")
    r = s.ci()
    expect(r[0] == 3 and "another CI run" in r[1], f"exit {r[0]}: {r[1]}")
    out = p.communicate(timeout=60)[0]
    # The second one wrote the same results folder on the PC; on the Jetson the first was not disturbed.
    expect(p.returncode in (0, 1) and "Jetson not used" not in out, f"exit {p.returncode}: {out}")


@case
def what_a_dead_run_left_is_removed(s):
    os.makedirs(s.folder() + "/src")
    for f in (".mscal-ci", "heartbeat"):
        open(f"{s.folder()}/{f}", "w").close()
    os.utime(s.folder() + "/heartbeat", (1, 1))
    r = s.ci()
    expect(r[0] == 0, f"exit {r[0]}: {r[1]}")


@case
def a_folder_of_someone_else_is_left_alone(s):
    os.makedirs(s.folder())
    open(s.folder() + "/precious", "w").close()
    r = s.ci()
    expect(r[0] == 3 and "not the CI's folder" in r[1] and os.path.exists(s.folder() + "/precious"), f"exit {r[0]}: {r[1]}")


@case
def wrong_architecture(s):
    with open(s.dir + "/bundle/src/build/package/bin/mscal", "r+b") as f:
        f.seek(18)
        f.write(b"\x28\0")  # 32-bit ARM
    used_nothing(s, s.ci(), "not built for this computer")


@case
def a_test_with_a_fixed_path_is_found_first(s):
    s.script("bundle/src/tests/unit/test_ok.cpp", "// MSCAL_CLI\ntree_path(MSCAL_FIXTURES_DIR);\n")
    expect(s.ci()[0] == 0, "the right use is refused")
    s.script("bundle/src/tests/unit/test_new.cpp", "\nimread(std::string(MSCAL_FIXTURES_DIR));\n")
    used_nothing(s, s.ci(), "tests/unit/test_new.cpp:2")


@case
def a_library_is_missing(s):
    with open(s.dir + "/l.c", "w") as f:
        f.write("int f(void); int main(void) { return f(); }\n")
    with open(s.dir + "/f.c", "w") as f:
        f.write("int f(void) { return 0; }\n")
    subprocess.run(["gcc", "-shared", "-fPIC", "-o", "libgone.so", "f.c"], cwd=s.dir, check=True)
    subprocess.run(["gcc", "-o", "bundle/src/build/package/bin/test_gone", "l.c", "-L.", "-lgone"], cwd=s.dir, check=True)
    used_nothing(s, s.ci(), "missing libgone.so")


@case
def ctest_cannot_read_the_files(s):
    with open(s.dir + "/bundle/src/CMakePresets.json", "w") as f:
        f.write("{")
    used_nothing(s, s.ci(), "ctest cannot read")


@case
def a_test_program_is_missing(s):
    with open(s.dir + "/bundle/src/build/package/CTestTestfile.cmake", "a") as f:
        f.write("add_test(test_x_NOT_BUILT test_x_NOT_BUILT)\n")
    used_nothing(s, s.ci(), "does not find every test program")


@case
def a_test_that_uses_another_mscal_fails(s):
    shutil.copy("/bin/sleep", s.dir + "/mscal")
    s.bundle(f"{s.dir}/mscal 8")
    r = s.ci()
    expect(r[0] == 1 and "other than the tested build ran" in r[1], f"exit {r[0]}: {r[1]}")


def ci_local(s, *options):
    """The whole scripts/ci_local.sh with a Jetson named in dev.local.sh and in the environment; what builds and tests is replaced."""
    s.script("pc/scripts/dev.local.sh", "export MSCAL_CI_JETSON=nobody@standin.invalid\n")
    s.script("pc/scripts/dev.sh", "#!/bin/bash\n")
    s.script("pc/scripts/ci_tests.sh", """#!/bin/bash
mkdir -p "$2"; for f in tests timing; do echo "<testsuite><testcase name=\\"X86.$f\\" status=\\"run\\"/></testsuite>" > "$2/$f.xml"; done
""")
    s.script("pc/scripts/cross_check.sh", f"""#!/bin/bash
echo "$*" >> {s.dir}/cross.log; mkdir -p {s.dir}/pc/build/cross/package
echo "tests: emulated here" > {s.dir}/pc/build/cross/package/summary.txt; echo "build: ok"
""")
    os.rename(s.dir + "/pc/scripts/jetson_tests.sh", s.dir + "/pc/scripts/jetson_real.sh")
    s.script("pc/scripts/jetson_tests.sh", f"#!/bin/bash\nexec {s.dir}/pc/scripts/jetson_real.sh --bundle {s.dir}/bundle\n")
    s.script("path/docker", "#!/bin/bash\n")
    git = ["git", "-C", s.dir + "/pc", "-c", "user.name=test", "-c", "user.email=test@invalid", "-c", "commit.gpgsign=false"]
    for a in (["init", "-q"], ["add", "."], ["commit", "-q", "-m", "x"]):
        subprocess.run([*git, *a], check=True, capture_output=True)
    e = dict(os.environ, PATH=f"{s.dir}/path:{os.environ['PATH']}", MSCAL_CI_JETSON="nobody@standin.invalid", MSCAL_CI_POLL_S="1",
             MSCAL_CI_JETSON_MAX_LOAD="1000")
    r = subprocess.run([s.dir + "/pc/scripts/ci_local.sh", "--no-package", "--no-ros2", "--no-datasets", *options], env=e, capture_output=True,
                       text=True, timeout=180)
    return r.returncode, r.stdout + r.stderr


@case
def ci_local_connects_to_nothing_without_the_option(s):
    code, out = ci_local(s)
    expect(code == 0 and "tests: emulated here" in out, f"exit {code}: {out}")
    expect(not os.path.exists(s.log) and "Jetson not used" not in out, "it connected, or tried to")
    with open(s.dir + "/cross.log") as f:
        expect(f.read() == "headless --build-only --worktree\npackage --worktree\n", "not the emulated run")


@case
def ci_local_uses_the_jetson_with_the_option(s):
    code, out = ci_local(s, "--jetson")
    expect(code == 0 and "on the Jetson (real device" in out and "tests: emulated here" not in out, f"exit {code}: {out}")
    expect(os.path.exists(s.log) and not os.path.exists(s.folder()), "no connection, or its folder is still there")


@case
def ci_local_refuses_the_option_where_it_means_nothing(s):
    code, out = ci_local(s, "--jetson", "--quick")
    expect(code == 2 and "not together with" in out and not os.path.exists(s.log), f"exit {code}: {out}")


def one(name):
    # Only ever in a process space of its own.
    if len([d for d in os.listdir("/proc") if d.isdigit()]) > 3:
        sys.exit("not in a process space of its own")
    # unshare hands down INT and TERM as ignored, and a shell cannot trap what was ignored at its start.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.SIG_DFL)
    s = Standin()
    began = time.monotonic()
    try:
        CASES[name](s)
        print(f"passed  {name} ({time.monotonic() - began:.0f} s)")
        return 0
    except Exception as e:  # noqa: BLE001 - every case is reported
        print(f"FAILED  {name}: {type(e).__name__}: {e}")
        return 1
    finally:
        s.close()


def main():
    if sys.argv[1:2] == ["--one"]:
        return one(sys.argv[2])
    names = sys.argv[1:] or list(CASES)
    failed = []

    def separate(name):
        r = subprocess.run(["unshare", "-Urpf", "--mount-proc", "--kill-child", sys.executable, "-B", os.path.abspath(__file__), "--one", name],
                           capture_output=True, text=True)
        print((r.stdout + r.stderr).rstrip(), flush=True)
        if r.returncode:
            failed.append(name)

    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        list(pool.map(separate, names))
    print(f"{len(names)} cases, {len(failed)} failed" + (f": {' '.join(failed)}" if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
