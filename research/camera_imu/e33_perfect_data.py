"""Simulation: "gyro attitude" on perfect data, as the first test of any other implementation: no noise, no lost or cut pictures; IMU at 100 Hz.
With the settings recommended for building (coning, 0.02 deg, 2 mm/s) and without. usage: e33_perfect_data.py"""
s = open("e23_bias.py").read().split("for c in (False")[0].replace("on = sys.argv[1]", 'on = "none"'); exec(s)
for r_, l_ in ((0, 0), (.02, .002)):
    ga.ROT_FLOOR, ga.LEVER_FLOOR = r_, l_; show(f"floors {r_} deg {l_*1000:.0f} mm/s", D)
    for tag, a in (("5 deg and 15 ms off", 1), ): f = ga.fit_attitude(D, RCI @ Rot.from_rotvec(np.radians([3, -3, 2.6])).as_matrix(), np.zeros(3), SHIFT + .015); print("   start", tag, ": rotation", round(ang(f["R_ci"], RCI), 4), "deg, shift", round((f["shift_s"] - SHIFT) * 1e3, 4), "ms")
