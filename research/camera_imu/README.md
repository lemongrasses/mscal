# Camera + IMU: research scripts

Not part of the program, not built or tested with it. Results and what they mean: `docs/evidence/camera_imu_methods.md`.

1. `scripts/dev.sh build headless`, then `./build.sh`: makes `build/research/camimu_tool`, which calls the program's own detection and solve.
2. Put the intrinsics and boards into `build/research/in/` as `<name>_intr.json` and `<name>_target.json`: the `values` of an intrinsics
   result of mscal, and the resolved target settings of a run. `*_ref_intr` holds the published values of EuRoC and TUM-VI, `*_own_intr` mscal's own.
3. `MSCAL_DATASETS=... ./dump_all.sh 8 rig1 rig3 ...`: finds the board once and keeps the corners in `build/research/dump/`. Recordings are only read.
4. `python3 e1_baseline.py` and so on. Each says in its first lines what it does. `lab.py`, `gyroatt.py` and `degrade.py` are shared.

At most 8 jobs at once are used. Everything is written below `build/`.

**A new recording of the rig:** `new_recording.py`; what is run in which order, and the limits: `docs/evidence/when_new_recordings_arrive.md`.
