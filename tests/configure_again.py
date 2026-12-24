"""scripts/cmake_configure.sh configures again when a download broke, and for no other reason.

`cmake` is a stand-in that fails as told; no network. The words it prints are those of CMake 3.22.1 and 4.4.4 when the
connection to a local server died (2026-12-25).

usage: configure_again.py <source dir>
"""

import os
import subprocess
import sys
import tempfile

DOWNLOAD = "CMake Error at x.cmake:170 (message):\n  Each download failed!\n\n    error: downloading 'https://a.invalid/x.tar.gz' failed\n          status_code: 28\n"
WRONG_FILE = DOWNLOAD + "  does not match expected value\n"
OTHER = "CMake Error at CMakeLists.txt:9 (find_package):\n  Could not find Qt5\n"
CASES = [  # what cmake says at each try (None: it succeeds), tries, exit status, whether a download is named
    ("no trouble", [None], 1, 0, False),
    ("broke once", [DOWNLOAD, None], 2, 0, True),
    ("broke twice", [DOWNLOAD, DOWNLOAD, None], 3, 0, True),
    ("breaks every time", [DOWNLOAD] * 4, 3, 7, True),
    ("another error", [OTHER, None], 1, 7, False),
    ("a wrong file", [WRONG_FILE, None], 1, 7, False),
    ("then another error", [DOWNLOAD, OTHER, None], 2, 7, True),
]
bad = []
for name, says, tries, status, named in CASES:
    with tempfile.TemporaryDirectory(prefix="mscal_configure_") as d:
        for i, text in enumerate(says):
            if text is not None:
                with open(f"{d}/{i}", "w") as f:
                    f.write(text)
        with open(d + "/cmake", "w") as f:
            f.write(f'#!/bin/bash\nn=$(cat {d}/n 2> /dev/null || echo 0); echo $((n + 1)) > {d}/n; echo "$*" >> {d}/args\n'
                    f'[ ! -e {d}/$n ] || {{ cat {d}/$n >&2; exit 7; }}\n')
        os.chmod(d + "/cmake", 0o755)
        env = dict(os.environ, PATH=f"{d}:{os.environ['PATH']}", MSCAL_DOWNLOAD_WAIT_S="0", TMPDIR=d)
        r = subprocess.run(["bash", os.path.join(sys.argv[1], "scripts", "cmake_configure.sh"), "--preset", "a b"], env=env, capture_output=True, text=True)
        with open(d + "/args") as f:
            args = f.read().splitlines()
        lines = [x for x in r.stdout.splitlines() if x.startswith("a download broke")]
        if args != ["--preset a b"] * tries or r.returncode != status or bool(lines) != named or any("a.invalid/x.tar.gz" not in x for x in lines):
            bad.append(f"{name}: {len(args)} tries, exit {r.returncode}, {lines}; expected {tries} tries, exit {status}")
if bad:
    sys.exit("\n".join(bad))
print("configured again only when a download broke: OK")
