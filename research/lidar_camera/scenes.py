"""The scenes and start values of stage B (README.md)."""
# Main case: standing still, one scan per place, half of the texture seen alike by both sensors.
SCENES = {"32 lines": dict(rings=32), "64 lines": dict(), "128 lines": dict(rings=128),
          "32 lines, moved up and down": dict(rings=32, lifts=(0, .03, .06, .09, .12)), "64 lines, 90 deg": dict(fov=90),
          "64 lines, easy": dict(same=.7), "64 lines, little alike": dict(same=.3),
          "one_plane": dict(kind="one_plane"), "one_depth": dict(kind="one_depth"), "far": dict(kind="far"), "no_texture": dict(kind="no_texture")}
STARTS = [("deg", v) for v in (1, 2, 5, 10)] + [("cm", v) for v in (5, 10, 20, 50)]
FEW = [("deg", 2), ("cm", 10)]  # for the scenes that have to be refused
