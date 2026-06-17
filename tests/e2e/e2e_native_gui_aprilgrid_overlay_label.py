#!/usr/bin/env python3
"""M6d2: AprilGrid overlay label logic and GUI source/doc checks.

Tests the tag-aware corner label formula in Python (mirrors the C++
aprilgrid_corner_label in camera_overlay_draw.cpp), checks that production
sources have the expected symbols, and verifies doc presence.

No desktop runtime required; the C++ compiled tests require MSCAL_WITH_GUI=ON
(desktop-dev preset) which is off in the headless CI presets.
"""

import os
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
WORKBENCH_DIR = os.path.join(REPO, "gui", "workbench")
NATIVE_DOC = os.path.join(REPO, "docs", "native_gui_workbench.md")
M6D2_DOC = os.path.join(
    REPO,
    "docs",
    "manual_validation",
    "runs",
    "m6d2_native_gui_aprilgrid_overlay_polish.md",
)

_CORNER_NAMES = ("TL", "TR", "BR", "BL")


def aprilgrid_corner_label(corner_id, tag_rows, tag_cols):
    """Python mirror of C++ aprilgrid_corner_label.

    Returns the label string, or None if the input is invalid.
    """
    if corner_id < 0 or tag_rows <= 0 or tag_cols <= 0:
        return None
    tag_id = corner_id // 4
    corner_k = corner_id % 4
    if tag_id >= tag_rows * tag_cols:
        return None
    tag_row = tag_id // tag_cols
    tag_col = tag_id % tag_cols
    return "t{} r{}c{} {}".format(tag_id, tag_row, tag_col, _CORNER_NAMES[corner_k])


def test_label_formula():
    """Test all M6d2 label cases against the C++ convention."""
    errors = []

    cases = [
        # (corner_id, tag_rows, tag_cols, expected)
        (0,  4, 4, "t0 r0c0 TL"),   # 1. id 0 -> tag 0 / r0 / c0 / TL
        (1,  4, 4, "t0 r0c0 TR"),   # 2. id 1 -> tag 0 / r0 / c0 / TR
        (2,  4, 4, "t0 r0c0 BR"),   # 3. id 2 -> tag 0 / r0 / c0 / BR
        (3,  4, 4, "t0 r0c0 BL"),   # 4. id 3 -> tag 0 / r0 / c0 / BL
        (35, 3, 3, "t8 r2c2 BL"),   # 5. last id for 3x3, id 35 -> t8 / r2 / c2 / BL
        # Additional boundary cases for the 4x4 fixture in aprilgrid_synthetic.yaml
        (4,  4, 4, "t1 r0c1 TL"),   # tag 1, row 0, col 1
        (63, 4, 4, "t15 r3c3 BL"),  # last corner of 4x4 grid
    ]

    for corner_id, tag_rows, tag_cols, expected in cases:
        got = aprilgrid_corner_label(corner_id, tag_rows, tag_cols)
        if got != expected:
            errors.append(
                "id=%d tag_rows=%d tag_cols=%d: got %r, want %r"
                % (corner_id, tag_rows, tag_cols, got, expected)
            )

    # 6. out-of-range id returns None (invalid / fallback)
    out_of_range = aprilgrid_corner_label(36, 3, 3)  # 3x3 has tags 0..8 (ids 0..35)
    if out_of_range is not None:
        errors.append(
            "out-of-range id=36 3x3: expected None, got %r" % out_of_range
        )

    negative_id = aprilgrid_corner_label(-1, 3, 3)
    if negative_id is not None:
        errors.append("negative id=-1: expected None, got %r" % negative_id)

    # 7. checkerboard: not routed through aprilgrid formatter; no label produced.
    # (Checkerboard uses numeric id labels; verified implicitly by no aprilgrid branch
    # being taken in camera_overlay_draw.cpp when target_type != "aprilgrid".)

    return errors


def test_production_sources():
    """Check that C++ production sources contain the expected M6d2 symbols."""
    errors = []

    draw_src_path = os.path.join(WORKBENCH_DIR, "camera_overlay_draw.cpp")
    draw_hdr_path = os.path.join(WORKBENCH_DIR, "camera_overlay_draw.hpp")
    model_hdr_path = os.path.join(WORKBENCH_DIR, "camera_overlay_model.hpp")
    loader_path = os.path.join(WORKBENCH_DIR,
                               "camera_target_observations_loader.cpp")
    panel_path = os.path.join(WORKBENCH_DIR, "camera_panel.cpp")

    for path in (draw_src_path, draw_hdr_path, model_hdr_path, loader_path,
                 panel_path):
        if not os.path.isfile(path):
            errors.append("missing source file: " + path)
            return errors

    def read(p):
        with open(p, encoding="utf-8") as f:
            return f.read()

    draw_src = read(draw_src_path)
    draw_hdr = read(draw_hdr_path)
    model_hdr = read(model_hdr_path)
    loader_src = read(loader_path)
    panel_src = read(panel_path)

    # Label function declared and implemented
    for needle in ("aprilgrid_corner_label",):
        if needle not in draw_src:
            errors.append("camera_overlay_draw.cpp missing: " + needle)
        if needle not in draw_hdr:
            errors.append("camera_overlay_draw.hpp missing: " + needle)

    # Corner name array
    if "TL" not in draw_src or "TR" not in draw_src or "BL" not in draw_src:
        errors.append("camera_overlay_draw.cpp missing corner name strings")

    # Label formula: tag_id = corner_id / 4
    if "corner_id / 4" not in draw_src and "corner_id/4" not in draw_src:
        errors.append("camera_overlay_draw.cpp missing tag_id derivation")

    # AprilGridLabelConfig struct in model header
    if "AprilGridLabelConfig" not in model_hdr:
        errors.append("camera_overlay_model.hpp missing AprilGridLabelConfig")

    # aprilgrid_label_config field on CameraTargetObservations
    if "aprilgrid_label_config" not in model_hdr:
        errors.append(
            "camera_overlay_model.hpp missing aprilgrid_label_config field"
        )

    # Loader parses aprilgrid_tag_rows / aprilgrid_tag_cols
    for needle in ("aprilgrid_tag_rows", "aprilgrid_tag_cols",
                   "aprilgrid_label_config"):
        if needle not in loader_src:
            errors.append(
                "camera_target_observations_loader.cpp missing: " + needle
            )

    # Panel passes aprilgrid_config to corner options
    if "aprilgrid_config" not in panel_src:
        errors.append("camera_panel.cpp missing aprilgrid_config wiring")

    # Render options carry the config
    if "aprilgrid_config" not in draw_hdr:
        errors.append("CameraOverlayRenderOptions missing aprilgrid_config")

    return errors


def test_docs():
    """Check M6d2 doc presence."""
    errors = []

    if not os.path.isfile(NATIVE_DOC):
        errors.append("missing native_gui_workbench.md")
        return errors

    native_doc = open(NATIVE_DOC, encoding="utf-8").read()
    for needle in ("M6d2", "AprilGrid", "tag-aware", "aprilgrid_corner_label"):
        if needle not in native_doc:
            errors.append("native_gui_workbench.md missing: " + needle)

    if not os.path.isfile(M6D2_DOC):
        errors.append("missing m6d2_native_gui_aprilgrid_overlay_polish.md")
        return errors

    m6d2_doc = open(M6D2_DOC, encoding="utf-8").read()
    for needle in ("M6d2", "AprilGrid", "tag-aware", "t0 r0c0 TL",
                   "checkerboard", "label convention", "system-deps"):
        if needle not in m6d2_doc:
            errors.append(
                "m6d2_native_gui_aprilgrid_overlay_polish.md missing: " + needle
            )

    return errors


def main():
    errors = []
    errors.extend(test_label_formula())
    errors.extend(test_production_sources())
    errors.extend(test_docs())

    if errors:
        for e in errors:
            print("[fail] " + e, file=sys.stderr)
        return 1

    print("[pass] e2e_native_gui_aprilgrid_overlay_label")
    return 0


if __name__ == "__main__":
    sys.exit(main())
