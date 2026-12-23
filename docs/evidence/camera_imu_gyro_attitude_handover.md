# Hand-over: "gyro attitude" as a camera + IMU method in the program

2026-12-23. **Not a decision to build.** For whoever builds it in C++ if the owner says yes. What the method does, and the evidence, is in
[`camera_imu_methods.md`](camera_imu_methods.md); the reference implementation is `research/camera_imu/gyroatt.py` (Python, own work). All formulas here are derived from that code
or are standard; nothing is taken from GPL or unlicensed code, and nothing may be.

## 1. What goes in

| Input | From | Needed for |
|---|---|---|
| Pictures' times, s, camera clock | `Observations::poses[].t` | all steps |
| Corners in px with their places on the board | `Observations::views` | steps 1 (weights) and 2 |
| Pose of the board in each picture, R_ct and p_tc | `Observations::poses` (PnP) | start and residual of step 1, start of step 2 |
| Intrinsics with distortion | `Observations::cam` | directions of the corners; f = (fx + fy) / 2 only scales to px |
| IMU times, gyro, accelerometer | `Observations::imu` | steps 1 and 3 |
| A start: R_ci, gyro bias, shift | today's `estimate_shift` and `estimate_rotation` | step 1. A start 5 deg and 15 ms off gives the same result |

Conventions are the program's: p_cam = R_ci p_imu + t_ci; t_imu = t_cam + shift. R_tc = R_ctᵀ; p_tc is the camera's place on the board. exp and log are those of rotations, [v]x the cross
product matrix. A covariance "per px²" is for corners with an error of 1 px.

## 2. The method

### Step 0: attitude from the gyro alone

Between samples k and k+1, dt apart, with w = gyro - b:

    phi = (w_k + w_k+1) / 2 * dt  +  (w_k x w_k+1) * dt² / 12      (the second term is coning)
    Q_k+1 = Q_k exp(phi)
    S_k+1 = S_k + (Q_k + Q_k+1) / 2 * dt                            (integral of Q, for the bias)

At a time between two samples: gyro interpolated linearly, half the sum with the sample before, times the part of dt. Q takes IMU axes to the axes the stretch began with.

**Stretches** of 10 s, each with a free attitude R0_s (board <- start of the stretch). A new one begins every 10 s **and after every IMU interval over `data::kImuGapS`**.
*The reference does not do the second:* it integrates across a gap. The recordings used had none, so the results stand, but it must not be copied. Pictures within
0.15 s of either end of the IMU data are left out.

### Step 1: turning, shift and gyro bias, from all pictures at once

Weights first. For each picture the corner residuals on the tangent plane of the observed ray (as in `vi_refine`: two rows for each corner, scaled by f / distance), with
Y the corner in the camera and E the 2 x 3 projection onto that plane:

    r = E Y,   dr/d(turn) = -E [Y]x,   dr/d(shift of place) = E,   C = (JᵀJ)⁻¹   (6 x 6, per px²)

The residual of picture i in stretch s, 3 numbers, with Q at t_i + shift:

    r_i = log( R0_sᵀ R_tc,i R_ci Qᵀ )

| Unknown | Change applied | dr/d |
|---|---|---|
| R_ci | R_ci exp(a) | Q |
| gyro bias b | + | S |
| shift | +, at most 10 ms in one step | -Q (w - b) |
| R0_s, for each stretch | R0_s exp(c) | -I |

Weight: C_r = F C_turn Fᵀ + (0.02 deg / 0.5 px)² I with F = R0_sᵀ R_tc,i. The second part is **the least error the integrated gyro is given**; without it a picture's turning about the view axis is
believed to 0.01 deg and small gyro errors are magnified. Whiten with the Cholesky factor of C_r: z.

Robust: m = |z| / sqrt(3); sigma = median(m) / 0.888; weight min(1, 2 sigma / m), and 0 for m > 6 sigma (only 1.0.0; since 1.1.0 a setting, off). Gauss-Newton, Q and S integrated again in each step; 5 steps at least, 12 at most,
done when a and the shift move by less than 1e-7. The unknowns are 7 + 3 for each stretch; eliminate the stretches or solve densely (2 min: 43 unknowns).

### Step 2: the camera's place with that turning held

R_tc,i = R0_s Q R_ciᵀ. Only p (3 numbers) is solved from the corners: r = E R_tcᵀ (X - p), 3 steps, weight min(1, 3 median|r| / |r|). H = JᵀWJ; C_p = H⁻¹ per px².

### Step 3: the lever arm

As `estimate_lever_arm`, with three differences: the attitude comes from step 1 and not from the single picture, the place from step 2, and each equation has a weight.
For pictures a, b, c with b the first at least 0.5 s after a, c the first at least 0.5 s after b, both distances D1, D2 under 0.75 s, all in one stretch, no IMU gap:

    (R_tc,c - R_tc,b)/D2 t - (R_tc,b - R_tc,a)/D1 t  -  (D1 + D2)/2 g  +  B ba   =   A  -  [ (p_c - p_b)/D2 - (p_b - p_a)/D1 ]

    A = R0_s [ (P_c - P_b)/D2 - (P_b - P_a)/D1 ],   P = double integral of Q accel
    B = R0_s [ (G_c - G_b)/D2 - (G_b - G_a)/D1 ],   G = double integral of Q

Unknown: t = t_ci, g (gravity on the board, free in length), ba. The velocities cancel. Covariance of the right side:

    C_p,a / D1²  +  C_p,b (1/D1 + 1/D2)²  +  C_p,c / D2²  +  (2 mm/s / 0.5 px)² I

Whiten; robust with m = |residual|: weight min(1, 1.5 median / m), until it settles. **No triple is left out** (section 4 C says why; the reference `gyroatt.py` still does, over 5 medians).

**Scale check:** the same with one more unknown k on the measured path (right side A, k times the bracket on the left).
**Focal length and board size, together, never one alone:** two more unknowns, e_f with column from -R_tc(:,3) times the mean depth of the corners, e_s from p itself, differenced like p.

### Stated uncertainty

Neighbouring pictures err alike. So the gradient of each residual is summed over blocks (1 s in step 1, 2 s in step 3), and cov = N⁻¹ (sum of g gᵀ) N⁻¹; the larger of this and the plain one is stated.
**It is still 2 to 3 times too small.** Say so where it is shown.

## 3. Left out or fixed, and why

| Left out or fixed | Why |
|---|---|
| Joint solve of steps 1 to 3 | exists as `refine = ceres`; breaks on uneven times. This method's worth is that it does not |
| Correcting focal length or board size | see section 6 |
| Leaving out or weighing down blurred pictures; more than 12 corners | tried, no gain |
| Window 0.5 s | 0.25 s the same, 2 s worse |
| Stretch 10 s, one gyro bias for the recording | not varied systematically; recordings of 2 to 3.5 min. A longer one needs a look at the bias |
| Rolling shutter | the rig's camera is taken as global shutter |
| Gyro and accelerometer scale, axes not at right angles | not visible apart from the rest in these recordings; the six sides measure the accelerometer |
| The two least errors, 0.02 deg and 2 mm/s | chosen on simulated sessions, checked on public data, **not** tuned on the rig. For an IMU of another class they need a look |

## 4. Tests with numbers

Limits in tests are regression guards, not product tolerances. Take them from the C++ version's own results once these are met; do not loosen them to pass.

**A. Perfect data (synthetic).** Two axes of circling and a roll with a push, IMU at 100 Hz, no noise. Reference: **0.017 deg, 0.003 ms, 1.1 mm, scale 1.0008**, from a start 5 deg and 15 ms off as well
(`e33_perfect_data.py`). Without coning and least errors it is 0.089 deg and 2.8 mm. A test that fails without the coning term belongs in the suite.

**B. Simulated recipe with the rig's losses (synthetic).** Truth: camera at +7, +5, -3 cm. Median, worst in brackets:

| | distance from the truth | halves | script |
|---|---|---|---|
| 6 sessions, push 20 cm | 0.053 deg, 1.7 mm (2.6) | 0.16 deg, 3.2 mm | `e24_floor.py sim 1` to `6` |
| 4 sessions, also to the side | 0.03 deg, 1.6 mm (2) | 2 mm | `e22_recipe.py`, sessions 10 to 13 |
| the same, focal length 1 % too long | 23.5 mm (24) | 2 mm | **must be visible in the advisory check, and must not be corrected** |

The random numbers of Python will not be met in C++: write the corners and IMU data of one session as a fixture, or make the sessions anew and compare the size of the errors.
`test_camera_imu_refine.cpp` already makes corners from a true motion and can be extended.

**C. Public data against the published references (dataset replay).** Published intrinsics, separated corners as decided by the program. With the least errors:

| | from the reference | halves | shift | scale | today's method |
|---|---|---|---|---|---|
| EuRoC `imu_april` | 0.162 deg, 6.0 mm | 0.07 deg, 1.7 mm | -0.46 ms | 1.000 | 0.309 deg, 9.4 mm; halves 9.5 mm |
| TUM-VI `calib-imu1` 1024 | 0.069 deg, 4.8 mm | 0.07 deg, 8.6 mm | +0.20 ms | 0.999 | 0.068 deg, 2.9 mm; halves 7.3 mm |

**TUM-VI gets worse, by 1.9 mm. The cause is found (2026-12-23, dataset replay, `e34_tumvi_cause.py`, `e35_outlier_rule.py`): the rule of step 3 that leaves triples out over 5 medians.** It makes a
second answer possible, 6 mm away, and small things decide between the two. About 4 % of TUM-VI's triples are over the limit; none of EuRoC's are, and EuRoC does not change without the rule.

| Window 0.5 s, published intrinsics | from the reference | halves | R_ci turned by 0.05 deg in 12 directions moves the lever arm by, middle (most) |
|---|---|---|---|
| TUM-VI, as in step 3 | 4.8 mm | 8.6 mm | 0.5 (**6.2**) mm |
| TUM-VI, weight min(1, 1.5 median / m), none left out | 3.5 mm | 4.7 mm | 0.3 (0.5) mm |
| TUM-VI, all triples alike | 3.3 mm | 2.5 mm | 0.2 (0.3) mm |
| EuRoC, as in step 3 / none left out | 6.0 / 6.0 mm | 1.7 / 1.7 mm | 0.3 (0.4) / 0.3 (0.4) mm |

**So no triple is left out, only weighed down** (the program's rule; step 3 above is changed). The reason is the jump, not the distance from the reference. Tried where triples are really wrong
(`e36_bad_triples.py`: "wrong" means that in 5 % of the pictures all corners are 10 to 30 px off in one direction). Middle of the cases, distance / halves in mm, then the largest move for 0.05 deg.
**Do not compare today's 89 and 91 mm in the simulated rows with the 26 mm in `camera_imu_methods.md`:** the pictures here have a smooth error of 0.5 px, there 0.18 px, which gives the rig's turning error
(read from the settings of the two scripts; the 26 mm were not run again).

| | cases | leaving out | **weighing down** | all alike | today's method |
|---|---|---|---|---|---|
| TUM-VI untouched | 2 intrinsics | 4.5 / 8.5, 6.2 | **3.1 / 4.7, 0.5** | 2.9 / 2.5, 0.3 | 2.0 / 6.3, 1.4 |
| TUM-VI wrong | 3 seeds | 4.5 / 7.8, 5.0 | **3.4 / 4.9, 0.4** | 1.9 / 8.2, 0.3 | 0.9 / 6.5, 0.6 |
| TUM-VI, rig 1's losses | 3 seeds | 4.6 / 3.6, 4.6 | **4.2 / 2.5, 0.9** | 4.0 / 3.5, 0.4 | 3.2 / 8.9, 1.0 |
| TUM-VI, both | 1 | 4.4 / 4.7, 1.1 | **4.4 / 3.2, 0.8** | 6.4 / 10.6, 0.4 | 3.6 / 14.0, 0.4 |
| TUM-VI, 4 px noise | 2 seeds | 2.3 / 5.2, 0.4 | **2.3 / 5.1, 0.4** | 2.3 / 4.2, 0.3 | 4.5 / 34.8, 0.1 |
| EuRoC untouched | 2 intrinsics | 7.6 / 1.9, 0.4 | **7.6 / 1.9, 0.4** | 8.0 / 2.2, 0.4 | 9.2 / 8.6, 0.2 |
| EuRoC wrong | 3 seeds | 5.9 / 2.6, 0.6 | **5.8 / 3.2, 0.4** | 5.7 / 7.5, 0.4 | 9.5 / 9.5, 0.2 |
| EuRoC, rig 1's losses | 3 seeds | 6.0 / 4.7, 0.6 | **6.0 / 5.0, 0.6** | 6.0 / 5.7, 0.6 | 10.8 / 29.2, 1.3 |
| EuRoC, both | 1 | 6.0 / 9.5, 1.2 | **5.3 / 14.2, 0.4** | 9.0 / 27.4, 0.5 | 12.1 / 37.8, 0.5 |
| EuRoC, 4 px noise | 2 seeds | 6.7 / 4.6, 0.4 | **6.7 / 4.6, 0.4** | 6.7 / 4.6, 0.4 | 12.6 / 54.9, 0.1 |
| Simulated recipe | 4 sessions | 1.9 / 4.4, 0.5 | **1.9 / 4.4, 0.5** | 1.9 / 4.5, 0.5 | 88.9 / 43.0, 0.3 |
| Simulated recipe, wrong | 4 sessions | 2.0 / 5.2, 0.5 | **1.9 / 5.0, 0.5** | 3.1 / 6.9, 0.5 | 90.7 / 43.0, 0.3 |
| Rig 1 counted (no truth) | 1 | - / 5.4, 0.5 | **- / 5.4, 0.5** | - / 5.4, 0.5 | - / 218, 1.2 |
| Rig 3 (no truth) | 1 | - / 16.5, 0.7 | **- / 17.0, 0.7** | - / 18.1, 0.7 | - / 666, 0.5 |

- **Does the choice stand without the simulated rows, whose pictures are twice as wrong as the rig's? Yes:** it rests on TUM-VI (a turn of 0.05 deg moves the lever arm by up to 6.2 mm with leaving out, by 0.9 mm at most
  with weighing down) and on the 24 of the 32 cases that use no simulation; the 8 simulated ones argued neither way (1.9 against 1.9 mm, 2.0 against 1.9). It is not opened.
- **The 8 simulated cases again with 0.18 px. Rule written 2026-12-23, 10:59, before the run:** the choice is opened again only if weighing down is further from the truth than leaving out by more than 1 mm in the middle of the
  8 cases, or if a turn of 0.05 deg moves its lever arm by more than 1 mm in any of them. Otherwise it stays, and the 0.18 px rows stand beside the 0.5 px rows.
  **Result (simulation, Python reference, 2026-12-23): it stays.** Middle of the 8 cases: weighing down 1.65 mm from the truth, leaving out 1.75. The largest move is 0.5 mm. The rows, as in the table above:

  | 0.18 px | cases | leaving out | **weighing down** | all alike | today's method |
  |---|---|---|---|---|---|
  | Simulated recipe | 4 sessions | 1.8 / 3.2, 0.5 | **1.8 / 3.2, 0.5** | 1.8 / 3.1, 0.5 | 31.4 / 21.2, 0.3 |
  | Simulated recipe, wrong | 4 sessions | 1.8 / 3.9, 0.5 | **1.6 / 4.2, 0.5** | 2.6 / 6.9, 0.5 | 32.8 / 23.5, 0.3 |

  The errors of these pictures are independent from picture to picture, unlike the rig's: too hard on today's method ([the comparison](camera_imu_comparison.md)).
- Weighing down moves by 0.9 mm at most in all 32 cases (leaving out: 6.2). Its price: with wrong pictures **and** few of them its halves are worse than with leaving out (EuRoC, both: 14.2 against 9.5 mm).
- Treating all alike is not robust: halves up to 27 mm with wrong pictures.
- On TUM-VI today's method stays nearer to the reference in every case but the noisy one, by about 1 to 2.5 mm. **No cause known for that rest.**
- **Today's method** also has a hard limit (4 medians). It moves by 1.4 mm at most (TUM-VI, own intrinsics; usually 0.1 to 0.7): the same kind of step, far smaller. Known, and decided 2026-12-23: no action.
- Limits of this test: one kind of wrong picture, one share (5 %), 1 to 4 seeds or sessions per case.

**It is not the half pixel** of separated corners (KI-18): taking it out turns TUM-VI's R_ci by 0.064 deg here and the lever arm goes from 4.8 to 5.0 mm. EuRoC's shift is
about 0.4 ms from what is expected; not explained.

**D. Degraded public data (dataset replay).** The clearest test that the method does its work; without the least errors, middle of the seeds: EuRoC with rig 1's losses 0.20 deg, 6.0 mm (today 1.21 deg, 10.8 mm); TUM-VI
with 4 px of noise 0.11 deg, 5.7 mm (today 6.86 deg, 27.3 mm). `e3_degraded.py`, `degrade.py`.

**E. The rig's recordings: consistency only, never truth.** There is no reference, and all three **fail** the turning check. With the least errors:

| | halves | shift | scale | camera in IMU axes, cm |
|---|---|---|---|---|
| Rig 1, IMU by counting | 0.66 deg, 5.4 mm | -24.38 ms | 0.998 | +5.6, +4.9, -1.5 |
| Rig 3 | 0.32 deg, 16.5 mm | -21.15 ms | 0.982 | +5.3, +5.9, -1.1 |

A test may say that these numbers are reproduced. It may not say that they are right: the focal length in use may be 1 % off, which moves the first number of the camera by 2 to 3 cm.

**F. Must fail or refuse:** turning about one axis only (lever arm along it is free); a rig at rest; too few triples (`kMinTriples`); an IMU gap in every second; times that do not increase. Each with a message in words.

## 5. What its own checks should measure

| Check | Measures | Limit |
|---|---|---|
| Halves: rotation, shift, place | each half calculated by itself, only the start shared | today's: 1 deg, 5 ms, 20 mm. Kept as they are |
| Scale, gravity | step 3 | today's: 3 %, 0.1 m/s². Kept as they are |
| Turning | the gyro's, about the weakest axis, over the stretches held by pictures. A lost picture inside a stretch does not lower it | **open** |
| Pictures against gyro | sigma of step 1 and the middle turning error in deg. Meant to take the place of the correlation peak and `residual_rms` | **open** |
| Correlation peak, `residual_rms` | as today, on the start | today's: 0.9 Mandatory, 0.05 rad/s Required. **Kept on purpose** (see below) |
| Share of the motion with IMU data | `imu_support` is by pairs of pictures; here by stretches and triples | **open** |
| Stretches held | how many have pictures enough, and how much of the time | **open** |
| Stated uncertainty | advisory only, with the factor of 2 to 3 said | none |
| Focal length and board size | advisory. Shown only when the motion tells them apart: both stated under about 0.3 %, correlation under about 0.9 in size (proposal) | none |

**Correlation peak and `residual_rms` stay deciding, with today's class and limits** (decided 2026-12-23). They say whether camera and IMU show the same motion at all, and nothing replaces
them while "pictures against gyro" has no limit. Making them advisory is a decision for after the owner's new recordings, together with that limit.

**The open limits are NOT to be set before the owner's new recordings** made by the recipe. Until then the method's results can only be **candidates**, as with LiDAR + IMU, and
`rotational_excitation` >= 0.20 as measured today stays mandatory beside them. No limit is to be chosen so that recordings 1 to 3 pass.

## 6. What it must never do

1. **Correct a focal length or a board size by itself.** Three causes look alike (focal length, accelerometer, board size). In the simulation the wrong correction made a result of 1 to 3 mm wrong by 24 to 30 mm. It may say that something
   is off, by how much, and which recording tells the causes apart.
2. **Present a failed result as usable**, whatever was done to it, or fall back to another method without saying so.
3. Change what is stored: sealed runs stay; a recording calculated again is a new run.
4. Show its stated uncertainty as if it were the accuracy.
5. Integrate across missing IMU data, or time an IMU by counting its samples where any is lost.

## 7. Where it sits

- **`src/algorithms/src/camera_imu/`**: `gyro_attitude.hpp/.cpp` (steps 0 to 2, plain functions on `PoseSample`, `View`, `ImuSample`), step 3 beside `lever_arm`, and an algorithm of its own, e.g.
  `camera_imu.gyro_attitude` 1.0 with validator `camera_imu.gyro_attitude.checks` 1.0. OpenCV stays inside, as today. No Ceres needed.
- **Shared as it is:** `observe`, `target_pose`, `parse_settings`, stream times, area of use, `estimate_shift` and `estimate_rotation` as the start, `imu_gap`, `check_imu`, `loss_suffix`, the result's format (same `kind`, so export and drawing work).
- **Shared after a change:** the residual of a corner on the tangent plane sits inside `vi_refine.cpp`; take it out rather than write it twice. `preintegrate` in `lever_arm.cpp` takes no attitude from outside.
- **A trap in the engine:** `Engine::create_task` picks an algorithm by kind only **when there is exactly one**. With a second one for `camera_imu`, everything that names only the kind stops working:
  the collecting page, the capture window (`camera_imu_capture_window.cpp`), tests. Give today's method as the default explicitly, first, in a change of its own.
- `camera_imu_capture.cpp` and `evidence.cpp` name today's algorithm or its checks. "Enough" while collecting stays with today's measure until the owner has decided.
- **Timing by counting** belongs in the reading of the times (data layer), not in the method. It is a proposal of its own.

**Order that keeps every step testable:** (1) default algorithm explicit; (2) steps 0 and 1 with tests A; (3) steps 2 and 3 with A and B; (4) the algorithm, its validator with the open checks shown as advisory, C and D;
(5) F and the messages; (6) the page, only after the discussion.

## 8. Open before or while building

- TUM-VI worse by 1.9 mm: mostly the rule that left triples out, now changed (section 4 C). The rest, 0.6 mm with the published intrinsics and 1.5 mm with our own, has no known cause.
- EuRoC's shift, 0.4 ms.
- The stated uncertainty, 2 to 3 times too small.
- The effect of corners not refined, and of the half pixel (KI-18), on the weights of step 1.
- Time of calculation: the reference takes seconds for a recording on a PC; not measured on the Jetson.
