"""Every dataset image is read through data::read_gray / read_bgr (GUI: load_dataset_image), which convert a raw Bayer or
10 / 12-bit recording. A direct cv::imread or QImage(path) would silently treat a mosaic as a gray image, so any new
one in src/ or apps/ fails here until it is looked at.

usage: image_reads.py <source dir>
"""

import os
import re
import sys

# file -> number of direct reads allowed, and why
ALLOWED = {
    "src/data/src/pixel_format.cpp": 4,    # the loader itself (files, and files held in memory)
    "src/data/src/dataset_reader.cpp": 1,  # header facts of the stored file (size, channels, depth)
    "src/devices/src/sources.cpp": 1,      # replay of formats other than PNG / JPEG: stored pixels passed on
    "apps/gui/widgets.cpp": 2,             # load_dataset_image (plain formats); evidence images written by mscal
}
DIRECT = re.compile(r"\b(?:cv::)?(?:imread|imdecode)\s*\(|\bQImage\s*\(\s*(?:qs|QString)|\bQImageReader\b|\bQPixmap\s+\w+\(\w+\[")

bad = []
for top in ("src", "apps"):
    for folder, _, names in os.walk(os.path.join(sys.argv[1], top)):
        for n in names:
            if not n.endswith((".cpp", ".hpp")):
                continue
            path = os.path.join(folder, n)
            rel = os.path.relpath(path, sys.argv[1])
            with open(path, encoding="utf-8") as f:
                hits = [i + 1 for i, line in enumerate(f) if DIRECT.search(line.split("//")[0])]
            if len(hits) != ALLOWED.get(rel, 0):
                bad.append(f"{rel}: {len(hits)} direct image read(s) at line(s) {hits}, expected {ALLOWED.get(rel, 0)}")
if bad:
    sys.exit("direct image reads outside the pixel-format loader:\n  " + "\n  ".join(bad))
print("image reads go through the pixel-format loader: OK")
