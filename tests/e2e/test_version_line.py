"""--version of every installed program names the version and the commit it was built from, the same for all of them,
without a display; and cmake/BuildCommit.cmake names the right commit, for the programs and for the package.

usage: test_version_line.py <cmake> <BuildCommit.cmake> <program>...
"""

import os
import re
import shutil
import subprocess
import sys
import tempfile

from mscal_e2e import check

CMAKE, SCRIPT, PROGRAMS = sys.argv[1], sys.argv[2], sys.argv[3:]
LINE = re.compile(r"(\S+) (\d+\.\d+\.\d+(?:~rc\d+)? \(([0-9a-f]{7,40}(, modified)?|unknown commit)\))\n")
GIT = shutil.which("git")


def programs():
    env = {k: v for k, v in os.environ.items() if k not in ("DISPLAY", "WAYLAND_DISPLAY", "QT_QPA_PLATFORM")}
    said = set()
    for p in PROGRAMS:
        r = subprocess.run([p, "--version"], capture_output=True, text=True, env=env)
        print(r.stdout, end="")
        m = LINE.fullmatch(r.stdout)
        check(r.returncode == 0 and m and m[1] == os.path.basename(p), (p, r.returncode, r.stdout, r.stderr))
        said.add(m[2])
    check(len(said) == 1, said)


def commit(source, out, given="", given_time="", git=GIT or ""):
    subprocess.run([CMAKE, f"-DSOURCE={source}", f"-DGIVEN={given}", f"-DGIVEN_TIME={given_time}", f"-DGIT={git}", f"-DOUT={out}",
                    f"-DOUT_PACKAGE={out}.package", "-P", SCRIPT], check=True)
    with open(out) as f:
        return re.search(r'return "(.*)";', f.read())[1]


def package(out):
    with open(out + ".package") as f:
        return f.read()


def script(root):
    out = os.path.join(root, "out.cpp")
    repo = os.path.join(root, "repo")
    inside = os.path.join(repo, "unpacked")
    os.makedirs(inside)
    check(commit(repo, out, given="4922a9b, modified", given_time="20261222.1450") == "4922a9b, modified", "a given commit")
    check(package(out) == "+20261222.1450.4922a9b.modified", package(out))
    check(commit(repo, out, git="") == "unknown commit", "without git")
    check(package(out) == "", package(out))
    if not GIT:
        print("no git here: its cases are not checked")
        return
    check(commit(repo, out) == "unknown commit", "a source archive")

    def run(*args):
        return subprocess.run([GIT, "-C", repo, "-c", "user.name=test", "-c", "user.email=test@invalid", "-c", "commit.gpgsign=false", *args],
                              check=True, capture_output=True, text=True, env=dict(os.environ, GIT_COMMITTER_DATE="2026-12-23T01:30:00+08:00")).stdout.strip()

    with open(os.path.join(repo, "a"), "w") as f:
        f.write("1\n")
    run("init", "-q")
    run("add", "a")
    run("commit", "-q", "-m", "a")
    head = run("rev-parse", "--short", "HEAD")
    check(commit(repo, out) == head, "a clean tree")
    check(package(out) == "+20261222.1730." + head, "the commit's time in UTC: " + package(out))
    os.utime(out, (1, 1))
    check(commit(repo, out) == head and os.stat(out).st_mtime == 1, "written again without a change: everything would be linked again")
    with open(os.path.join(repo, "new"), "w") as f:
        f.write("not tracked\n")
    check(commit(repo, out) == head, "a file git does not know is not in the build")
    check(commit(inside, out) == "unknown commit", "an archive unpacked inside another repository")
    with open(os.path.join(repo, "a"), "a") as f:
        f.write("2\n")
    check(commit(repo, out) == head + ", modified", "a changed file")
    check(package(out) == f"+20261222.1730.{head}.modified", package(out))


def main():
    programs()
    root = tempfile.mkdtemp(prefix="mscal_version_")
    try:
        script(root)
    finally:
        shutil.rmtree(root)
    print("OK")


if __name__ == "__main__":
    main()
