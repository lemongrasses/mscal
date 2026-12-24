#!/usr/bin/env python3
"""The part of scripts/jetson_tests.sh that runs on the Jetson (python3 -I, standard library only).

  jetson_side.py guard <folder>   may the CI use this computer now? Looks only: processes in /proc, load, memory, disk
  jetson_side.py prepare <folder> makes the folder; removes what a dead run left. Not while another run is alive
  jetson_side.py run <folder>     the tests of the copied build, watched; writes <folder>/out/status.json
  jetson_side.py clean <folder>   stops what an earlier run left there, and removes the folder

<folder> is the CI's own (~/mscal-ci), known by the file .mscal-ci in it. Every process of a run carries MSCAL_CI_RUN in
its environment; only those are ever stopped. No device, no ROS topic and no hardware policy file is touched.

Exit status of guard and prepare: 0 free, 10 not free or not known (one line says why).
"""

import glob
import json
import os
import shutil
import signal
import stat
import subprocess
import sys
import time

GIB = 1 << 30
LIMITS = {  # before the start; while running
    "load": (float(os.environ.get("MSCAL_CI_JETSON_MAX_LOAD", 4)), None),  # while running the load is ours
    "memory": (4 * GIB, 1 * GIB),
    "disk": (25 * GIB, 20 * GIB),
}
FOLDER_LIMIT = 5 * GIB
SILENT_S = float(os.environ.get("MSCAL_CI_SILENT_S", 90))  # no sign of the PC for so long: stop
CHECK_S = 3
CHILD_S = 10
RUN_LIMIT_S = 3 * 3600
OURS = b"MSCAL_CI_RUN="
RECORDINGS = (".db3", ".db3-wal", ".mcap", ".bag", ".bag.active", ".osf")
PROGRAMS = ("mscal", "mscal-gui", "mscal-bench-recording")
EXCLUDE = r"^Ros2\.TheListenerReceivesFromARunningDriver$"  # it opens ROS topics; it runs on x86


class Unknown(Exception):
    pass


def read(path):
    with open(path, "rb") as f:
        return f.read()


def pids():
    return [int(d) for d in os.listdir("/proc") if d.isdigit()]


def ours(pid):
    """A process of a CI run (its environment is readable: same user)."""
    try:
        return any(v.startswith(OURS) for v in read(f"/proc/{pid}/environ").split(b"\0"))
    except OSError:
        return False


def processes():
    """[(pid, parent, name, arguments)] of the processes that are not the CI's."""
    out = []
    for pid in pids():
        try:
            args = [a.decode(errors="replace") for a in read(f"/proc/{pid}/cmdline").split(b"\0") if a]
            line = read(f"/proc/{pid}/stat").decode(errors="replace")
        except (FileNotFoundError, ProcessLookupError):
            continue  # ended meanwhile
        except OSError as e:
            raise Unknown(f"process {pid} cannot be read ({e.strerror})")
        name = line[line.index("(") + 1:line.rindex(")")]
        if line[line.rindex(")") + 2] in "ZX":
            continue  # ended, not yet waited for: it does nothing, and its environment can no longer be asked
        if not ours(pid):
            out.append((pid, int(line[line.rindex(")") + 2:].split()[1]), name, args))
    if not any(p[0] == 1 for p in out):
        raise Unknown("the process list is not complete")
    return out


def open_for_writing(pid, must_know):
    """Recording files the process writes. Other people's processes cannot be looked into: only an error if must_know."""
    try:
        fds = os.listdir(f"/proc/{pid}/fd")
    except (FileNotFoundError, ProcessLookupError):
        return []
    except OSError as e:
        if must_know:
            raise Unknown(f"the open files of process {pid} cannot be read ({e.strerror})")
        return []
    out = []
    for fd in fds:
        try:
            target = os.readlink(f"/proc/{pid}/fd/{fd}")
            if not target.endswith(RECORDINGS):
                continue
            flags = next(line for line in read(f"/proc/{pid}/fdinfo/{fd}").decode().splitlines() if line.startswith("flags:"))
            if int(flags.split()[1], 8) & os.O_ACCMODE != os.O_RDONLY:
                out.append(target)
        except (FileNotFoundError, ProcessLookupError):
            continue
    return out


def is_aio_record(args):
    return any(os.path.basename(a) in ("aio_record", "aio_record.py") for a in args[:4])


def is_recorder(args):
    """aio_record records in processes of their own: python3 -m aio_record.bag_record, .osf_live or .osf_record. They
    stay while a recording is saved, and also without their parent. Any other module of it counts as well."""
    return len(args) > 2 and os.path.basename(args[0]).startswith("python") and args[1] == "-m" and args[2].startswith("aio_record.")


def age(pid):
    """Seconds since the process started; 0 when it is gone."""
    try:
        line = read(f"/proc/{pid}/stat").decode(errors="replace")
    except OSError:
        return 0
    ticks = int(line[line.rindex(")") + 2:].split()[19])
    return float(read("/proc/uptime").split()[0]) - ticks / os.sysconf("SC_CLK_TCK")


def still_foreign(pid):
    """A second look a moment later: one of ours that was just starting or ending looks like somebody else's."""
    time.sleep(0.3)
    return not zombie(pid) and not ours(pid)


def busy():
    """Why a person or a recording needs this computer, or None."""
    procs = processes()
    aio = {pid for pid, _, _, args in procs if is_aio_record(args)}
    for pid, parent, name, args in procs:
        words = [os.path.basename(a) for a in args[:6]]
        if any(p == name or p[:15] == name or (words and words[0] == p) for p in PROGRAMS) and still_foreign(pid):
            return f"{name} is running (process {pid})"
        if "bag" in words and "record" in words[words.index("bag"):] and any(w.startswith("ros") for w in words[:words.index("bag")]):
            return f"a ROS bag is being recorded (process {pid})"
        if is_recorder(args):
            return f"aio_record is recording or saving ({args[2]}, process {pid})"
        # Its page keeps starting short commands (ping, ip, systemctl show, chronyc): only one that stays counts.
        if parent in aio and age(pid) > CHILD_S:
            return f"aio_record has had a child process for over {CHILD_S} s ({pid} {name}): it may be recording"
        files = open_for_writing(pid, must_know=pid in aio)
        if files:
            return f"{name} (process {pid}) is writing {os.path.basename(files[0])}"
    return None


def resources(folder, running):
    k = 1 if running else 0
    if not running and os.getloadavg()[0] > LIMITS["load"][0]:
        return f"the load is {os.getloadavg()[0]:.1f} (limit {LIMITS['load'][0]:g})"
    free = next(int(line.split()[1]) * 1024 for line in read("/proc/meminfo").decode().splitlines() if line.startswith("MemAvailable:"))
    if free < LIMITS["memory"][k]:
        return f"only {free / GIB:.1f} GiB of memory is available (limit {LIMITS['memory'][k] / GIB:g})"
    disk = shutil.disk_usage(folder if os.path.isdir(folder) else os.path.dirname(folder)).free
    if disk < LIMITS["disk"][k]:
        return f"only {disk / GIB:.1f} GiB of disk is free (limit {LIMITS['disk'][k] / GIB:g})"
    return None


def guard(folder, running=False):
    """None: free. Whatever cannot be found out counts as not free."""
    try:
        return busy() or resources(folder, running)
    except Exception as e:  # noqa: BLE001 - not known is not free
        return f"cannot tell whether it is free: {e}"


def size_of(folder):
    total = 0
    for base, _, files in os.walk(folder):
        for f in files:
            try:
                total += os.lstat(os.path.join(base, f)).st_blocks * 512
            except OSError:
                pass
    return total


def stop_ours():
    """Stops every process of a CI run, also those that left its process group. True when none is left."""
    for sig, wait in ((signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        end = time.monotonic() + wait
        while True:
            left = [p for p in pids() if p != os.getpid() and ours(p)]
            left = [p for p in left if not zombie(p)]
            if not left:
                return True
            for p in left:
                try:
                    os.kill(p, sig)
                except ProcessLookupError:
                    pass
            if time.monotonic() > end:
                break
            time.sleep(0.2)
    return False


def zombie(pid):
    try:
        line = read(f"/proc/{pid}/stat").decode(errors="replace")
        return line[line.rindex(")") + 2] == "Z"
    except OSError:
        return True


def check_folder(folder):
    home = os.path.realpath(os.path.expanduser("~"))
    if os.path.islink(folder) or os.path.dirname(os.path.realpath(folder)) != home or not os.path.isfile(os.path.join(folder, ".mscal-ci")):
        sys.exit(f"{folder} is not the CI's folder: nothing is done there")


def remove(folder):
    check_folder(folder)
    # The mark goes last: a removal that was cut off can be finished by the next run.
    for name in os.listdir(folder):
        path = os.path.join(folder, name)
        if name != ".mscal-ci":
            shutil.rmtree(path) if os.path.isdir(path) and not os.path.islink(path) else os.unlink(path)
    os.unlink(os.path.join(folder, ".mscal-ci"))
    os.rmdir(folder)


def supervisor(folder):
    """The process of a `run` in this folder that is still alive, or None."""
    try:
        pid = json.loads(read(os.path.join(folder, "out", "status.json")))["pid"]
        args = read(f"/proc/{pid}/cmdline").split(b"\0")
    except (OSError, ValueError, KeyError):
        return None
    return pid if any(a.endswith(b"jetson_side.py") for a in args) and b"run" in args else None


def prepare(folder):
    if os.path.lexists(folder):
        check_folder(folder)
        beat = os.path.join(folder, "heartbeat")
        age = time.time() - os.stat(beat if os.path.exists(beat) else folder).st_mtime
        if supervisor(folder) or age < SILENT_S:
            return "another CI run is using it"
        if not stop_ours():
            return "processes of an earlier CI run could not be stopped"
        remove(folder)
    try:
        os.mkdir(folder, 0o700)  # fails when another run was faster
    except FileExistsError:
        return "another CI run is using it"
    for name in (".mscal-ci", "heartbeat"):
        with open(os.path.join(folder, name), "w"):
            pass
    return None


def clean(folder):
    if not os.path.lexists(folder):
        return
    check_folder(folder)
    with open(os.path.join(folder, "stop"), "w"):
        pass
    end = time.monotonic() + 30
    while supervisor(folder) and time.monotonic() < end:
        time.sleep(0.2)
    if supervisor(folder) or not stop_ours():
        sys.exit("some of the CI's processes could not be stopped; its folder is left there")
    remove(folder)


def write_status(folder, **values):
    path = os.path.join(folder, "out", "status.json")
    with open(path + ".new", "w") as f:
        json.dump(values, f)
    os.replace(path + ".new", path)


def relocate(tree):
    """The ctest files name the paths of the build container (/src/...): the copy's paths instead."""
    for base, _, files in os.walk(os.path.join(tree, "build")):
        for name in files:
            if name.endswith(".cmake"):
                path = os.path.join(base, name)
                with open(path) as f:
                    text = f.read()
                for quote in ('"', "[==["):
                    text = text.replace(quote + "/src/", f"{quote}{tree}/").replace(quote + '/src"', f'{quote}{tree}"')
                with open(path, "w") as f:
                    f.write(text)


def environment(folder, tree):
    env = {"PATH": f"{folder}/no-mscal:/usr/bin:/bin", "LANG": "C.UTF-8", "USER": os.environ.get("USER", "ci"), "PYTHONNOUSERSITE": "1",
           "PYTHONDONTWRITEBYTECODE": "1", "QT_QPA_PLATFORM": "offscreen", "MSCAL_CI_RUN": str(os.getpid()), "MSCAL_TEST_TREE": tree,
           "MSCAL_HARDWARE_POLICY": f"{folder}/no-hardware-policy/hardware.json"}
    for var, name in (("HOME", "home"), ("TMPDIR", "tmp"), ("XDG_CONFIG_HOME", "home/.config"), ("XDG_DATA_HOME", "home/.local/share"),
                      ("XDG_CACHE_HOME", "home/.cache"), ("XDG_STATE_HOME", "home/.local/state"), ("XDG_RUNTIME_DIR", "runtime")):
        os.makedirs(os.path.join(folder, name), mode=0o700, exist_ok=True)
        env[var] = os.path.join(folder, name)
    # A test that calls `mscal` by name would get the installed one: here it gets an error.
    os.makedirs(env["PATH"].split(":")[0], exist_ok=True)
    for p in PROGRAMS:
        path = os.path.join(folder, "no-mscal", p)
        with open(path, "w") as f:
            f.write(f"#!/bin/sh\necho 'CI: {p} called by name, not the tested build' >&2\nexit 99\n")
        os.chmod(path, stat.S_IRWXU)
    env["MSCAL_CI_JOBS"] = os.environ.get("MSCAL_CI_JOBS", "6")
    env["MSCAL_CI_TIMING_JOBS"] = os.environ.get("MSCAL_CI_TIMING_JOBS", "2")
    return env


def cannot_run(tree, env):
    """Why the copied build cannot be tested here at all, or None. Nothing of this is a failed test."""
    binaries = os.path.join(tree, "build/package/bin")
    machine = read(os.path.join(binaries, "mscal"))[18:20]
    if {"aarch64": b"\xb7\0", "x86_64": b"\x3e\0"}.get(os.uname().machine) != machine:
        return f"the programs are not built for this computer ({os.uname().machine})"
    for p in sorted(os.listdir(binaries)):
        r = subprocess.run(["ldd", os.path.join(binaries, p)], env=env, capture_output=True, text=True)
        missing = [line.split()[0] for line in r.stdout.splitlines() if "not found" in line]
        if r.returncode or missing:
            return f"{p} cannot start here: " + (f"missing {', '.join(missing)}" if missing else r.stderr.strip()[:200])
    r = subprocess.run(["ctest", "--preset", "package", "--show-only=json-v1", "-E", EXCLUDE], cwd=tree, env=env, capture_output=True, text=True)
    try:
        names = [t["name"] for t in json.loads(r.stdout)["tests"]]
    except (ValueError, KeyError):
        return "ctest cannot read the copied files: " + (r.stderr or r.stdout).strip()[:300]
    if r.returncode or not names or any(n.endswith("_NOT_BUILT") for n in names):
        return "ctest does not find every test program"
    with open(os.path.join(os.path.dirname(tree), "out", "expected.txt"), "w") as f:
        f.write("\n".join(names) + "\n")
    return None


def temperature():
    """The hottest sensor of the computer in deg C, or None. Only read."""
    found = []
    for base in glob.glob("/sys/class/thermal/thermal_zone*/temp"):
        try:
            found.append(int(read(base)) / 1000)
        except (OSError, ValueError):
            continue  # a zone of a part that is switched off cannot be read
    return max(found, default=None)


def programs_seen(seen):
    """The mscal programs that our processes run right now, by path."""
    for pid in pids():
        if ours(pid):
            try:
                exe = os.readlink(f"/proc/{pid}/exe")
            except OSError:
                continue
            if os.path.basename(exe) in PROGRAMS:
                seen.add(exe)


def run(folder):
    check_folder(folder)
    tree, out = os.path.join(folder, "src"), os.path.join(folder, "out")
    os.makedirs(out, exist_ok=True)
    beat = os.path.join(folder, "heartbeat")
    began, me = time.monotonic(), os.getpid()

    def end(state, reason, **more):
        clean = stop_ours()
        write_status(folder, state=state, reason=reason + ("" if clean else "; some of the CI's processes could not be stopped"),
                     when=time.strftime("%Y-%m-%dT%H:%M:%S%z"), seconds=round(time.monotonic() - began), pid=me, **more)

    write_status(folder, state="running", reason="", pid=me)
    try:
        why = guard(folder)
        if why:
            return end("not used", why)
        cpus = sorted(os.sched_getaffinity(0))
        os.sched_setaffinity(0, cpus[:max(1, len(cpus) - 2)])  # two cores stay free for the rig
        os.nice(19)
        subprocess.run(["ionice", "-c", "3", "-p", str(os.getpid())], check=False)
        relocate(tree)
        env = environment(folder, tree)
        why = cannot_run(tree, env)
        if why:
            return end("not used", why)
        seen, next_size, hot = set(), 0, [temperature()]
        with open(os.path.join(out, "test.log"), "w") as log:
            log.write(f"on {os.uname().nodename}, {os.uname().machine}, {len(cpus)} cores, programs in {tree}/build/package/bin\n")
            log.flush()
            tests = subprocess.Popen(["bash", "scripts/ci_tests.sh", "package", out, "--timeout", "1800", "-E", EXCLUDE], cwd=tree, env=env,
                                     stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            while tests.poll() is None:
                why = guard(folder, running=True)
                if not why and time.time() - os.stat(beat).st_mtime > SILENT_S:
                    why = f"no sign of the PC for {SILENT_S:g} s"
                if not why and os.path.exists(os.path.join(folder, "stop")):
                    why = "stopped from the PC"
                if not why and time.monotonic() - began > RUN_LIMIT_S:
                    why = f"not finished after {RUN_LIMIT_S // 3600} h"
                if not why and time.monotonic() > next_size:
                    next_size = time.monotonic() + 30
                    if size_of(folder) > FOLDER_LIMIT:
                        why = f"the CI's folder is larger than {FOLDER_LIMIT // GIB} GiB"
                if why:
                    end("stopped", why)
                    if why.startswith("no sign"):  # nobody comes to clean up
                        remove(folder)
                    return None
                programs_seen(seen)
                hot.append(temperature())
                time.sleep(CHECK_S)
        foreign = sorted(p for p in seen if not p.startswith(tree + "/"))
        with open(os.path.join(out, "test.log"), "a") as log:
            known = [h for h in hot if h is not None]
            if known:
                log.write(f"hottest sensor: {known[0]:.0f} deg C before the tests, {max(known):.0f} at most, {known[-1]:.0f} at the end\n")
            log.write("mscal programs seen running: " + (", ".join(sorted(seen)) or "none") + "\n")
        return end("done", "", exit=tests.returncode, foreign=foreign)
    except Exception as e:  # noqa: BLE001 - never leave the PC waiting
        return end("stopped", f"jetson_side.py: {type(e).__name__}: {e}")


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in ("guard", "prepare", "run", "clean"):
        sys.exit(__doc__)
    folder = os.path.abspath(os.path.expanduser(sys.argv[2]))
    if sys.argv[1] in ("guard", "prepare"):
        why = guard(folder) if sys.argv[1] == "guard" else prepare(folder)
        print(why or "free")
        return 10 if why else 0
    if sys.argv[1] == "clean":
        clean(folder)
        return 0
    run(folder)
    return 0


if __name__ == "__main__":
    sys.exit(main())
