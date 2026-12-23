# LiDAR–IMU on a ground vehicle: runs

**In short (2026-12-24).** 15 vehicle recordings, three programs, limits 1°, 3 cm, 5 ms, fixed before any run:

- **Repeatable: only the tilt and the time offset, and only with licalib_tilted_ground.** Tilted Husky bags: tilt within 0.24°, time within 2.2 ms
  (7 of 8 bags determined). Off-road: tilt within 0.38° (3 of 3), but there the bags share an input (below).
- **Yaw and the horizontal lever arm are repeatable nowhere.** licalib, tilted Husky: 2.4° and 8.7 cm between bags, 4 of 8 determined.
- **The vertical lever arm is given** by the heights typed in. It is not measured.
- GRIL-Calib: nothing is repeatable. mscal: no run passes its validation, rightly.
- This is about **these drives** (most Husky bags last 32 to 85 s), not about what a vehicle can ever determine.

![What a drive tells about the mounting: tilt and time offset known, yaw and horizontal distance not known, height given by the user](lidar_imu_vehicle_parts.svg)

Real recordings (Zenodo 22098085, CC BY 4.0), no ground truth. Criteria: addendum 8 of [`benchmark_plan.md`](benchmark_plan.md), fixed before any run.

## The present `lidar_imu` (2026-12-23)

Program built at 491e67f (`src/` and `apps/` as on 1935a33), defaults, bags converted with `rosbag1_lidar_imu.py` 1.1.

- 15 bags as they are: 5 refused, 10 ran and failed validation, none passed. The 5 refused have IMU stamps that stand still or go back.
- `adapted` = a copy without those samples (13 in all: flat1 2, flat3 2, Outdoors3 5, Outdoors4 2, Outdoors5 2). All 5 ran and failed validation.
- `win120` = the first 120 s, for the comparison with other tools; the other bags are shorter.
- `featuresAndGps` is the same file as `parkingLot` and was left out.
- Off-road clouds have no time field: time = column / 2048 × 0.1 s. Husky scan stamps are the end of the sweep.
- The PC was not quiet.

`*` = limit not met. Limits: weakest axis 0.20 rad/s, correlation 0.90, halves 1°, 5 ms, 3 cm. Turning = sum of the angles of all steps.

| run | verdict | weakest axis rad/s | corr. | turning, odometry / gyro [deg] | halves: rot deg, dt ms, trans m | dt ms | T_imu_lidar t m |
|---|---|---|---|---|---|---|---|
| flat1 whole | run failed: IMU stream too short or timestamps not increasing | | | | | | |
| flat1 whole, adapted | failed, 10 of 15 checks | 0.0102* | 0.53* | 2094 / 997 | 7.83*, 113*, 3.71* | -16.2 | 1.53, -1.72, -0.14 |
| flat2 whole | failed, 10 of 15 checks | 0.013* | 0.665* | 1109 / 761 | 156*, 10.8*, 0.432* | -16.9 | 0.21, -0.09, -0.61 |
| flat3 whole | run failed: IMU stream too short or timestamps not increasing | | | | | | |
| flat3 whole, adapted | failed, 10 of 15 checks | 0.0105* | 0.358* | 1183 / 693 | 10.8*, 35.1*, 0.873* | -10.9 | 0.04, -0.71, -0.24 |
| Outdoors2 whole | failed, 7 of 15 checks | 0.0122* | 0.992 | 628 / 640 | 88.1*, 33.3*, 118* | -37.5 | 0.36, -0.14, 21.70 |
| Outdoors3 whole | run failed: IMU stream too short or timestamps not increasing | | | | | | |
| Outdoors3 whole, adapted | failed, 10 of 15 checks | 0.0201* | 0.919 | 3932 / 1919 | 44.3*, 5.37*, 6.16* | -15.7 | -1.10, 0.33, -11.79 |
| Outdoors3 win120 | run failed: IMU stream too short or timestamps not increasing | | | | | | |
| Outdoors3 win120, adapted | failed, 10 of 15 checks | 0.0201* | 0.919 | 2985 / 1888 | 44.3*, 5.37*, 6.71* | -15.7 | -0.81, 0.37, -12.52 |
| Outdoors4 whole | run failed: IMU stream too short or timestamps not increasing | | | | | | |
| Outdoors4 whole, adapted | failed, 6 of 15 checks | 0.0135* | 0.992 | 769 / 778 | 95.1*, 3.1, 150* | -33.6 | -0.19, 0.35, 430.29 |
| Outdoors5 whole | run failed: IMU stream too short or timestamps not increasing | | | | | | |
| Outdoors5 whole, adapted | failed, 6 of 15 checks | 0.0106* | 0.996 | 619 / 621 | 68.4*, 2.81, 36.2* | -40.4 | 0.94, 0.21, 450.11 |
| Outdoors6 whole | failed, 7 of 15 checks | 0.0125* | 0.994 | 634 / 631 | 14.2*, 21.3*, 122* | -35.0 | 0.29, 1.15, 379.77 |
| Outdoors7 whole | failed, 7 of 15 checks | 0.012* | 0.969 | 1363 / 1512 | 18.7*, 4.17, 182* | -30.6 | -0.05, -0.01, 388.80 |
| Y_Outdoors1 whole | failed, 8 of 15 checks | 0.0169* | 0.979 | 865 / 876 | 25.1*, 9.86*, 140* | -25.1 | -0.60, 2.05, 646.08 |
| Y_Outdoors2 whole | failed, 6 of 15 checks | 0.00828* | 0.979 | 173 / 187 | 3.83*, 2.41, 47.7* | -26.2 | 2.07, -0.76, 275.03 |
| insideGarage-Charlie8 whole | failed, 6 of 15 checks | 0.00682* | 0.998 | 2469 / 2357 | 4.16*, 2.42, 0.296* | -26.0 | -0.66, 1.27, -0.10 |
| insideGarage-Charlie8 win120 | failed, 6 of 15 checks | 0.00742* | 0.998 | 1387 / 1348 | 2.53*, 4.11, 0.456* | -28.0 | -0.65, 1.29, -0.27 |
| field-Charlie8 whole | failed, 9 of 15 checks | 0.0248* | 0.77* | 1552 / 1207 | 0.745, 14*, 0.616* | -38.5 | -0.39, 1.07, -0.29 |
| field-Charlie8 win120 | failed, 9 of 15 checks | 0.0241* | 0.739* | 1236 / 949 | 0.442, 10.4*, 0.554* | -38.5 | -0.42, 1.05, -0.28 |
| ditches-Charlie8 whole | failed, 8 of 15 checks | 0.0389* | 0.963 | 4508 / 4369 | 1.27*, 0.185, 0.48* | -26.3 | -0.52, 1.31, -1.82 |
| ditches-Charlie8 win120 | failed, 9 of 15 checks | 0.0399* | 0.968 | 1764 / 1740 | 1.61*, 5.49*, 0.326* | -24.9 | -0.70, 1.30, -1.01 |
| parkingLot-Charlie8 whole | failed, 7 of 15 checks | 0.0194* | 0.983 | 1494 / 1406 | 2.45*, 0.281, 0.256* | -25.5 | -0.56, 1.23, -1.14 |
| parkingLot-Charlie8 win120 | failed, 7 of 15 checks | 0.0225* | 0.979 | 762 / 736 | 2.91*, 2.46, 1.27* | -25.3 | -0.45, 1.20, -0.69 |

- Husky outdoors: the halves differ by 4° to 95° in rotation and the vertical lever arm is metres to hundreds of metres off.
- Off-road: the halves agree to 0.4° to 4.2°, the horizontal lever arm is similar between bags, the vertical one is not (−0.10 to −1.82 m).
- flat1, flat2, flat3, Outdoors3 and field: the LiDAR odometry did not follow the vehicle (KI-38). Their numbers say nothing about the method.

## The two reference tools (2026-12-23/24)

Reference-tool comparison on real recordings. GRIL-Calib c09b01a (68 runs) and licalib_tilted_ground 27095a0 (87 runs and an installation check), each in
its own container; none of their code is in mscal. Criteria: addendum 8 with 8a and 8b.

Changed to make them run: GRIL-Calib off-road got clouds rewritten as Ouster clouds and `lidar_type` 3, because the authors' type 8 is not in the public
code. licalib's image took its ROS packages from another address, same versions. licalib got gravity from flat recordings off-road (rule e); parkingLot, of
another day, ran without the orientation term.

"Off" is the difference from the authors' measured mounting, shown and not judged. S0 starts at that mounting, S1 and S2 5° about each axis and 20 cm on each axis away.
**So a small "off" at S0 says little by itself; the spread over the starts says whether the drive determined the value.**

### licalib_tilted_ground, bags as they are

| Bag | tilt off [deg] | yaw off [deg] | horizontal arm off [cm] | arm along the axis [cm] | time [ms] | spread S0, S1, S2: tilt, yaw, horizontal, vertical, time | over the limit |
|---|---|---|---|---|---|---|---|
| flat1 | 0.18 | -2.52 | 1.1 | 42.6 | 3.9 | 0.02, 0.15, 0.7, 0.0, 1.2 | - |
| flat2 | 0.17 | -2.43 | 1.4 | 43.8 | 2.6 | 0.85, 32.46, 46.8, 15.0, 33.0 | yaw, horizontal arm, vertical arm, time; time at its bound |
| flat3 | 0.17 | -2.53 | 1.3 | 44.3 | 6.5 | 0.01, 0.04, 0.9, 0.1, 0.1 | - |
| Outdoors2 | 0.04 | -2.26 | 1.4 | 41.0 | 6.1 | 0.22, 0.40, 2.3, 0.1, 0.2 | - |
| Outdoors3 | 0.29 | -1.99 | 3.3 | 46.3 | 5.6 | 0.08, 0.35, 1.5, 0.1, 0.0 | - |
| Outdoors4 | 0.11 | -7.56 | 7.2 | 42.3 | 4.7 | 0.02, 3.19, 2.9, 0.0, 3.1 | yaw |
| Outdoors5 | 0.15 | -3.99 | 2.2 | 43.5 | 6.6 | 0.05, 0.64, 1.7, 0.0, 1.0 | - |
| Outdoors6 | 0.19 | -0.88 | 1.3 | 41.7 | 6.8 | 0.05, 1.41, 3.2, 0.0, 0.9 | yaw, horizontal arm |
| Outdoors7 | 0.18 | -0.68 | 2.3 | 39.6 | 6.9 | 0.05, 1.43, 3.6, 0.0, 0.8 | yaw, horizontal arm |
| Y_Outdoors1 | 0.18 | -1.56 | 1.1 | 46.6 | 7.0 | 0.04, 0.38, 5.6, 0.0, 0.4 | horizontal arm |
| Y_Outdoors2 | 2.08 | -1.68 | 22.7 | 42.3 | 6.3 | 12.76, 7.21, 147.1, 12.4, 7.2 | tilt, yaw, horizontal arm, vertical arm, time |
| insideGarage | 0.54 | -0.17 | 1.5 | 34.4 | -20.0 | 0.66, 6.78, 64.5, 2.7, 0.0 | yaw, horizontal arm; time at its bound |
| field | 0.56 | -1.87 | 13.1 | 31.9 | -20.0 | 0.03, 0.50, 44.4, 0.4, 0.0 | horizontal arm; time at its bound |
| ditches | 0.91 | -2.45 | 7.4 | 31.6 | -20.0 | 0.28, 1.63, 74.2, 1.1, 0.0 | yaw, horizontal arm; time at its bound |
| parkingLot | 0.53 | -0.60 | 6.1 | 34.3 | -20.0 | 0.11, 0.71, 71.1, 2.0, 0.0 | horizontal arm; time at its bound |

### licalib_tilted_ground with the tilted-ground term (8b, additional)

| Bag | tilt off [deg] | yaw off [deg] | horizontal arm off [cm] | arm along the axis [cm] | time [ms] | spread S0, S1, S2: tilt, yaw, horizontal, vertical, time | over the limit |
|---|---|---|---|---|---|---|---|
| Outdoors2 | 0.02 | -2.22 | 1.4 | 41.0 | 6.0 | 0.23, 0.50, 2.3, 0.1, 0.3 | - |
| Outdoors3 | 0.29 | -1.98 | 3.3 | 46.3 | 5.6 | 0.08, 0.36, 1.6, 0.1, 0.0 | - |
| Outdoors4 | 0.11 | -7.40 | 7.4 | 42.3 | 4.5 | 0.02, 2.96, 2.7, 0.0, 2.7 | yaw |
| Outdoors5 | 0.15 | -4.10 | 2.1 | 43.5 | 6.8 | 0.06, 0.67, 3.1, 0.1, 0.8 | horizontal arm |
| Outdoors6 | 0.19 | -0.88 | 1.4 | 41.7 | 6.7 | 0.05, 1.65, 3.2, 0.0, 0.6 | yaw, horizontal arm |
| Outdoors7 | 0.18 | -0.61 | 2.3 | 39.6 | 6.8 | 0.05, 1.58, 3.6, 0.0, 0.7 | yaw, horizontal arm |
| Y_Outdoors1 | 0.18 | -1.56 | 1.1 | 46.6 | 7.2 | 0.04, 0.40, 5.6, 0.0, 0.6 | horizontal arm |
| Y_Outdoors2 | 3.03 | -3.99 | 14.1 | 41.7 | 6.3 | 15.19, 9.54, 155.9, 11.3, 14.6 | tilt, yaw, horizontal arm, vertical arm, time |

### licalib_tilted_ground, adapted copies

| Bag | tilt off [deg] | yaw off [deg] | horizontal arm off [cm] | arm along the axis [cm] | time [ms] | spread S0, S1, S2: tilt, yaw, horizontal, vertical, time | over the limit |
|---|---|---|---|---|---|---|---|
| flat1 | 0.18 | -2.42 | 1.0 | 42.6 | 4.1 | 0.02, 0.43, 0.3, 0.1, 1.0 | - |
| flat3 | 0.17 | -2.55 | 1.4 | 44.3 | 6.4 | 0.02, 0.03, 0.7, 0.1, 0.3 | - |
| Outdoors3 | 0.30 | -1.75 | 2.6 | 46.3 | 5.5 | 1.09, 2.51, 6.5, 0.0, 1.6 | tilt, yaw, horizontal arm |
| Outdoors4 | 0.12 | -4.40 | 5.3 | 42.3 | 3.8 | 0.06, 5.42, 2.0, 0.0, 2.0 | yaw |
| Outdoors5 | 0.18 | -1.84 | 1.9 | 43.5 | 7.0 | 0.07, 2.07, 2.0, 0.1, 0.8 | yaw |

### GRIL-Calib, bags as they are

| Bag | tilt off [deg] | yaw off [deg] | horizontal arm off [cm] | arm along the axis [cm] | time [ms] | spread S0, S1, S2: tilt, yaw, horizontal, vertical, time | over the limit |
|---|---|---|---|---|---|---|---|
| flat1 | 0.25 | 2.33 | 8.7 | 42.9 | 129.7 | 0.06, 0.11, 0.8, 0.0, 0.2 | - |
| flat2 | 0.08 | -3.97 | 1.8 | 43.8 | 95.3 | 0.09, 1.11, 0.3, 0.0, 0.3 | yaw |
| flat3 | 0.42 | -0.97 | 10.6 | 43.8 | 122.7 | 0.00, 0.23, 0.6, 0.1, 0.0 | - |
| Outdoors2 | 3.31 | -55.06 | 39.7 | 41.8 | 113.9 | 2.02, 35.12, 19.0, 0.7, 65.0 | tilt, yaw, horizontal arm, time |
| Outdoors3 | 3.70 | -3.92 | 37.7 | 46.3 | 178.9 | 0.59, 5.78, 6.4, 0.3, 0.4 | yaw, horizontal arm |
| Outdoors4 | 4.70 | 144.73 | 117.6 | 37.8 | 122.4 | 3.00, 37.15, 136.5, 11.9, 6.8 | tilt, yaw, horizontal arm, vertical arm, time |
| Outdoors5 | 3.17 | 89.21 | 64.8 | 47.3 | 116.1 | 0.55, 8.41, 10.5, 0.5, 0.4 | yaw, horizontal arm |
| Outdoors6 | 1.21 | -2.15 | 27.6 | 43.8 | 114.4 | 0.10, 0.86, 0.9, 0.0, 0.3 | - |
| Outdoors7 | 1.76 | -25.37 | 14.7 | 44.0 | 112.3 | 0.26, 10.09, 25.2, 0.3, 0.8 | yaw, horizontal arm |
| Y_Outdoors1 | 4.52 | 164.33 | 33.9 | 47.5 | 111.3 | 0.69, 12.90, 33.6, 1.5, 2.5 | yaw, horizontal arm |
| Y_Outdoors2 | refused | | | | | | |
| insideGarage | 1.84 | -15.91 | 56.5 | 26.4 | 49.8 | 0.23, 4.47, 11.4, 1.1, 40.0 | yaw, horizontal arm, time |
| field | 0.55 | 0.71 | 66.0 | 32.8 | 57.7 | 0.23, 0.66, 28.8, 0.7, 1.5 | horizontal arm |
| ditches | 2.34 | 1.43 | 92.5 | 17.8 | 60.0 | 0.54, 0.61, 19.6, 0.3, 0.4 | horizontal arm |
| parkingLot | 0.16 | -4.99 | 78.0 | 25.8 | 96.7 | 0.09, 0.92, 8.6, 0.3, 1.7 | horizontal arm |

### GRIL-Calib, adapted copies

| Bag | tilt off [deg] | yaw off [deg] | horizontal arm off [cm] | arm along the axis [cm] | time [ms] | spread S0, S1, S2: tilt, yaw, horizontal, vertical, time | over the limit |
|---|---|---|---|---|---|---|---|
| flat1 | 0.25 | 2.83 | 9.0 | 42.8 | 129.6 | 0.06, 0.44, 1.1, 0.0, 0.2 | - |
| flat3 | 0.28 | 1.12 | 5.8 | 43.8 | 128.8 | 0.07, 0.04, 0.2, 0.0, 0.0 | - |
| Outdoors3 | 3.71 | -3.94 | 37.6 | 46.3 | 178.9 | 1.15, 12.80, 11.1, 0.8, 0.4 | tilt, yaw, horizontal arm |
| Outdoors4 | 3.78 | 170.87 | 33.2 | 46.7 | 118.3 | 3.27, 63.28, 68.2, 3.1, 61.0 | tilt, yaw, horizontal arm, vertical arm, time |
| Outdoors5 | 2.40 | 89.26 | 54.9 | 48.0 | 116.2 | 0.45, 6.99, 26.7, 0.2, 0.6 | yaw, horizontal arm |

### Verdicts

Largest difference between determined bags, and how many bags were determined.

| Group | Tool | Tilt | Yaw | Horizontal arm | Vertical arm | Time |
|---|---|---|---|---|---|---|
| Husky tilted, 8 bags | licalib | **Repeatable**, 0.24°, 7 | Not repeatable, 2.4°, 4 | Not repeatable, 8.7 cm, 4 | Given | **Repeatable**, 2.2 ms, 7 |
| | licalib, 8b | **Repeatable**, 0.27°, 7 | Not repeatable, 2.5°, 4 | Not determined, 3 | Given | **Repeatable**, 2.8 ms, 7 |
| | GRIL-Calib | Not repeatable, 8.1°, 5 | Not repeatable (playback) | Not determined, 1 | Given | Not repeatable, 68 ms, 5 |
| Off-road 09-17, 3 bags | licalib | **Repeatable**, 0.38°, 3 | Not determined, 1 | Not determined, 0 | Given | Not determined, at its bound |
| | GRIL-Calib | Not repeatable, 2.9°, 3 | Not repeatable (playback) | Not repeatable (playback) | Given | Not repeatable (playback) |
| Husky flat, 2 and 1 bags; off-road 08-07, 1 bag | both | fewer than three bags: no "Repeatable" possible | | | | |

On the three adapted tilted copies licalib's time is also repeatable (3.1 ms, 3 of 3); its tilt is determined on 2 of 3 only.
"Playback": GRIL-Calib played three times on one bag with the same settings already differs by more than the limit.

### Single extra runs, difference to S0

| Run | tilt [deg] | yaw [deg] | horizontal [cm] | vertical [cm] | time [ms] |
|---|---|---|---|---|---|
| GRIL-Calib flat2 S0_play2 | 0.09 | 1.12 | 0.28 | -0.04 | 0.35 |
| GRIL-Calib flat2 S0_play3 | 0.09 | 1.09 | 0.26 | -0.02 | 0.35 |
| GRIL-Calib flat2 authors | 0.09 | 1.05 | 0.24 | -0.00 | 0.37 |
| GRIL-Calib flat2 S0_height+5cm | 0.08 | 0.85 | 0.04 | -4.83 | 0.04 |
| GRIL-Calib flat2 S0_imu+20ms | 0.08 | -0.54 | 0.83 | -0.04 | 15.77 |
| GRIL-Calib insideGarage S0_play2 | 0.16 | 3.54 | 10.67 | 1.34 | -35.88 |
| GRIL-Calib insideGarage S0_play3 | 0.16 | 3.60 | 10.84 | 1.33 | -35.90 |
| GRIL-Calib insideGarage S0_height+5cm | 0.15 | 3.92 | 8.47 | -3.90 | 2.49 |
| licalib flat2 S0_height+5cm | 0.00 | -0.00 | 0.03 | -4.92 | 0.13 |
| licalib flat2 S0_imu+20ms | 0.03 | -0.70 | 1.56 | 2.13 | 19.89 |
| licalib insideGarage S0_height+5cm | 0.18 | -0.02 | 0.44 | -2.02 | 0.00 |

### To read with care

- **licalib, off-road, horizontal arm: mostly the start handed back.** S1 and S2 lie 57 cm apart in the plane, the results 44 to 74 cm. The 1.5 to 13 cm
  "off" at S0 are no measurement. This is the tool with the authors' settings: one iteration, time at its bound. It does not show what the drive holds.
- **licalib, off-road, time:** −20.0 ms is the bound of its first optimisation. mscal gives −25 to −38 ms on the same bags.
- **licalib, off-road, tilt:** with these settings the ground normal is tied to a gravity vector, and all three bags got the same one (insideGarage). Their
  agreement is not fully independent. The same holds for 8b. The Husky main runs do not use it, so they are the main evidence; parkingLot
  ran without that term and its starts agree within 0.11°.
- **licalib is sensitive on yaw.** Leaving out 2 IMU samples of about 20000 moves the yaw by 3.2° (Outdoors4) and 2.2° (Outdoors5); leaving out 5 takes the
  tilt of Outdoors3 from a spread of 0.08° to 1.09°. We did not repeat a run with the same input. Eight of the nine Husky bags shorter than the authors' 80 s window
  come out within 0.5 cm of their published position, so repeating alone seems not to be the cause.
- **The three flat Husky bags look excellent at S0** (yaw −2.4 to −2.5°, 1.1 to 1.4 cm) and stay "Not determined": they are two groups, and flat2 moves by 32°
  and 47 cm with the start.
- GRIL-Calib's Husky times contain about 99.4 ms from its guessed point times. It stopped by itself after 17 to 72 s.
- +20 ms on the IMU stamps: licalib 19.9 ms, GRIL-Calib 15.8 ms. Both signs are right; GRIL-Calib's missing 4.2 ms are not explained.

### Gross disagreements (above 5° or 20 cm from the measured mounting), looked into

| Run | What was found |
|---|---|
| licalib, Outdoors4, yaw −7.6° | The authors publish the same: 82.66° where the mounting is 90°, ours 82.44°; positions 0.2 cm apart. So not our installation. The value depends on the start (3.2°). Why this bag: not known |
| licalib, Y_Outdoors2, 22.7 cm | The authors' position there is off the same way, 1.7 cm from ours. It is the Husky bag that turns least (0.18 rad/s); GRIL-Calib refuses it. licalib ends without an error, although its starts differ by 12.8° in tilt and 147 cm |
| GRIL-Calib, yaw on 5 tilted bags (25 to 164°) and insideGarage (16°); horizontal arm on 6 tilted and all off-road bags | The authors' own GRIL-Calib values on the tilted bags scatter as widely (−69° to 156° where the measured mounting is −90°). Cause not known |
| mscal, yaw on all Husky bags and the lever arms | Expected: yaw and vertical arm are not determined by turning about one axis. On flat1, flat2, flat3, Outdoors3 and field the odometry was lost as well (KI-38) |

### The predictions of addendum 8

| | Prediction | Outcome |
|---|---|---|
| 1 | mscal refuses every flat sequence on `rotational_excitation` | Held (flat1 and flat3: on the adapted copies; as they are, refused for their stamps) |
| 2 | Tilt is the best determined quantity in all tools; mscal's tilt is usable, its yaw is not | Held for licalib. Wrong for GRIL-Calib (8.1° between tilted bags). mscal: tilt differs by at most 0.74° between the tilted Husky bags, yaw by 160°; no verdict, since it has no starts and its halves are not split into tilt and yaw |
| 3 | mscal's vertical arm on flat ground is meaningless | Held in substance; the flat bags are spoiled by KI-38, the tilted ones give metres to hundreds of metres |
| 4 | The reference tools' vertical arm follows the given IMU height one to one | Held on the Husky (4.8 and 4.9 of 5 cm). Not off-road: GRIL-Calib 3.9 (playing alone changes it by 1.3), licalib 2.0 of 5 cm |
| 5 | The horizontal arm is not repeatable within 3 cm for at least one tool | Held for licalib; GRIL-Calib's is not determined or not repeatable |
