"""Numbers read out of data go through core/parse.hpp, never std::stoll and its siblings.

std::stoll, std::stoull, std::stol, std::stoi and std::stod throw std::out_of_range on a number too
large for the type. On a string that came from a file that is not a caught mistake but
std::terminate: a 20-digit image file name, an npy header claiming 1e23 rows and a record whose
schema version had 20 digits each aborted mscal with a core dump (KI-10). parse_int64 / parse_uint64
/ parse_double return nothing instead, so the caller decides what the input means. Any new use in
src/ or apps/ fails here until it is looked at.

usage: number_parsing.py <source dir>
"""

import os
import re
import sys

THROWS = re.compile(r"\bstd::sto(?:i|l|ll|ul|ull|d|f|ld)\s*\(")
ALLOWED = {
    "src/core/include/mscal/core/parse.hpp": 0,  # names them in its comment only (no call)
}

bad = []
for top in ("src", "apps"):
    for folder, _, names in os.walk(os.path.join(sys.argv[1], top)):
        for n in names:
            if not n.endswith((".cpp", ".hpp")):
                continue
            path = os.path.join(folder, n)
            rel = os.path.relpath(path, sys.argv[1])
            with open(path, encoding="utf-8") as f:
                hits = [i + 1 for i, line in enumerate(f) if THROWS.search(line.split("//")[0])]
            if len(hits) != ALLOWED.get(rel, 0):
                bad.append(f"{rel}: {len(hits)} throwing conversion(s) at line(s) {hits}, expected {ALLOWED.get(rel, 0)}")
if bad:
    sys.exit("numbers parsed with a throwing conversion instead of core/parse.hpp:\n  " + "\n  ".join(bad))
print("numbers from data go through core/parse.hpp: OK")
