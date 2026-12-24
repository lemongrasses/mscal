# ADR-0010: LiDAR + camera without a calibration board

**Status:** Proposed. Design note (stage A) of 2026-12-23, before any product code and before any run.
**Deciders:** Product/project owner (data, sensors, what the result is for), engineering (method)

Evidence labels: *paper* = the authors' own figure, not repeated by us; *calculated* = from the formula given; *read* = read from a file here. Nothing in this note was measured with a method of ours.

## In short

- **Proposed:** compare LiDAR intensity with picture brightness (NID) first; then, as a second method of another kind, picture points followed over several pictures and held to the LiDAR's surfaces.
  Edges serve as a check, motion against motion only as a start value. Which one stays is decided by the runs, not here.
- **One thing in the brief is different on the disk:** the KITTI data here is five standing recordings of the board room, boards at 5 to 8 m. **There is no street drive.** They have to be downloaded (section 7).
- **Already here and not thought of:** two Hilti 2021 recordings with an Ouster, a Livox, five cameras and the provider's calibration.
- **The hard part is the translation,** as in KI-2. Turning and shifting look the same in a picture unless near and far things are both in it. The papers show it too.
- **The owner's own case is the rig** with an Ouster of 32, 64 or 128 lines, standing still at several places (answers of 2026-12-23, section 9). Angles and shift must both be good. The UAV is not considered for now;
  at one height it would give the angles only, with a measured lever arm.
- Zenodo refused again (403) on 2026-12-23, one request for the file list. Not tried further.

## 1. The task, as given

The owner, 2026-12-23: "有光達跟相機的外參率定演算法嗎？" and then "有targetless的嗎？ 參考做法自己做沒問題。"
So mscal gets a LiDAR + camera extrinsic method that needs **no calibration board**, built by us, with published methods as the guide.

**What exists and stays:** `lidar_camera.target_planes` (`src/algorithms/src/lidar_camera/`, [evidence](../evidence/lidar_camera.md)): boards seen by both sensors, plane alignment, a coarse
prior `initial_T_cam_lidar`; candidate only; KI-2 (its checks do not bound the translation) and KI-3. An algorithm is never deleted when another comes; all are tested and the best is chosen
at the end, perhaps per kind of data. The new one is a second algorithm beside it, candidate only like every LiDAR result (owner, 2026-12-11), not on the simple page for now.

**Stage A is this note, and ends with it.** It holds:

1. The published ways, each with what it needs and where it fails: depth edges against picture edges (Levinson and Thrun 2013; Yuan et al. 2021); picture brightness against LiDAR intensity by
   mutual information or NID (Pandey et al.; Koide et al. 2023); motion against motion (hand-eye from two odometries); lines and planes of buildings; learned ones (named, we do not train); others
   found. The papers are read, not only the abstracts.
2. The licence of each public code base, read from its own files. No code, header or parameter file is copied into mscal from anything GPL or without a licence; from a permissive one we still write
   our own and name the source.
3. Which fit which sensors: KITTI (64-line spinning LiDAR, cameras, streets); the owner's UAV flights (Ouster OS1-64, Sony 24 mm straight down from 65 to 70 m, about 20 % of the LiDAR pixels
   reach the ground, exposure times not known exactly); the rig (no LiDAR connected today; which one comes is a question for the owner).
4. The start value: what is needed and where it comes from: the chain T_cam_imu and T_imu_lidar when both exist, a CAD value, or the coarse prior. How far off it may be is measured later, not assumed.
5. The checks: how a run can tell that its result is wrong. KI-2's lesson: a small residual is not that. Proposals: independent halves or frames agree; sensitivity of the cost per direction;
   frames held out. No limit is set from the data that is then used to judge.
6. Data and criteria, written before any run: success on data with a reference; which recordings are for building and which are held out and not looked at before the end.
   - KITTI raw is here (only the board room, see section 7) (`MSCAL_DATASETS`, `docs/datasets.md`, `scripts/kitti/`); reference = KITTI's own calibration; label "public vs reference". CC BY-NC-SA: never in the repository or in CI.
   - Koide's set (Zenodo 7779880, CC BY 4.0) is in the catalog as `koide_lidar_camera_livox`, not downloaded: Zenodo refused automated download on 2026-10-22. No way round a refusal. Name the
     wanted files and their sizes; the owner downloads by browser if they agree.
   - UAV data: not before the method works on data with a reference. The UAV analysis session and its folder are the owner's: look only, write nothing there, send it no message.
   - No download above 1 GB without the managing session's yes.
7. A plan in stages: synthetic with a known answer (`tests/unit/lidar_camera_scene.hpp` exists), KITTI, held-out, then engine, CLI and Advanced; the simple page last and only on the owner's word.
   With what is shown at the end of each.

**Rules:** AGENTS.md; layering; no OpenCV or third-party types in public headers of model, store, engine; versioned records; no test or limit weakened; evidence labelled by kind; commits only, no push;
exact paths staged; no local path in a diff; ask "suite now?" before a suite. Branch `work/lidar-camera-targetless` from `next` 87dc65d. No build and no heavy run until the managing session names the CPUs;
short scripts at nice 19 are fine. Questions for the owner are collected here and go through the managing session.

## 2. The published ways

Read in their main parts (method, experiments, limits): Levinson and Thrun 2013, Pandey 2012, Koide 2023, Yuan 2021, plane-constrained bundle adjustment (Li 2023), SceneCalib 2023, Park 2020,
Ishikawa 2018, PLK-Calib 2025, EdgeCalib 2023, Calib-Anything 2023. Read only in part: mlcc (Liu 2022), MFCalib 2024, CRLF 2021, Galibr 2024, MIAS-LCEC 2024, TLC-Calib 2025, "Cal or No Cal" 2025,
CMRNext, LCCNet. Not obtained: the survey of Li et al. 2022; the UAV method of ISPRS 2020 (paywalled).

| Way | Needs | Fails or is weak when | Figures (*paper*) |
|---|---|---|---|
| **Depth edges on picture edges** (Levinson 2013) | Near objects in front of far ones; many frames; a good start value | Open ground without objects; the beam is wide, so near objects look too large (Yuan: 1.4 cm at 6 m); parallax | Tells a wrong calibration from a right one from 0.25° or 10 cm up, 9 frames. Follows slow turning to 0.10° on average; no absolute translation error given |
| **Edges where two planes meet** (Yuan 2021; mlcc) | A dense cloud: Livox standing, or a spinning LiDAR moved slowly with odometry | Round objects; edges in one part of the picture; edges in one direction only | Found the same answer from ±5° / ±10 cm (Livox), ±3° / ±5 cm (OS2-64). Koide measured it at 1.33° / 23.6 cm with an OS1-64, started at the right answer |
| **Several kinds of edges** (MFCalib, EdgeCalib) | As above. EdgeCalib uses a large trained network (SAM) for the picture edges | Without the network: 1.49° / 8.4 cm instead of 0.09° / 1.0 cm | KITTI odometry 0 and 7, start 2° / 10 cm off |
| **Intensity against brightness** (Pandey 2012, MI; Koide 2023, NID) | LiDAR intensity; both sensors see the same thing; a dense cloud or many scans | Shadows and lamps; no near objects: then the translation is poorly known (Pandey says so); intensity that differs from laser to laser | Koide, OS1-64 and pinhole camera: 0.37° / 4.3 cm from one pair, **0.41° / 3.4 cm** from 15 pairs together (see the note below) |
| **Motion against motion** (hand-eye; Ishikawa 2018, first step of Park 2020) | Odometry of both sensors; clear turning about at least two axes | A car: it turns about one axis, so the shift along that axis is not determined. Time offset. One camera has no scale | Park, first step: 0.4° to 6.9°, 0.7 to 63 cm. No common view needed |
| **Picture points held to LiDAR surfaces** (Park 2020, SceneCalib 2023, Li 2023) | Movement, pictures with texture, LiDAR odometry, a start value | Night, rain, snow (SceneCalib); all planes in one direction | Li, KITTI: 0.13° / 3.8 cm, **but** two of eleven sequences are left out of that mean: 17 and 39 cm off with only 0.21° and 0.14° |
| **Lines** (PLK-Calib 2025, CRLF 2021) | At least three lines that are not parallel; lanes and poles for CRLF | Parallel lines: no answer | CRLF, KITTI: 0.2 to 0.5° and 5 to 10 cm per axis |
| **Segments** (Calib-Anything, MIAS-LCEC) | A large trained network | Few segments (PLK-Calib saw it in a yard) | Calib-Anything, KITTI: 0.17° / 10.7 cm |
| **Learned end to end** (LCCNet, CMRNext) and **scene rendering** (TLC-Calib) | Training or a graphics card | New sensors (LCCNet's kind). Named only: we do not train | — |

What to take from it:

- **Koide's paper contradicts itself on our case.** Its text gives 1.0 cm / 0.13° for Ouster and pinhole camera; its Table IV gives that figure to the **Livox**, and 3.4 cm / 0.41° to the Ouster. We expect the table's.
- **Others get less from the same methods.** Galibr's authors ran Koide's method on KITTI sequence 06: 4.5 to 6.0 cm and 0.9 to 1.0° **per axis**.
- **A small angle error says nothing about the translation** (Li's two sequences). That is KI-2 on other data.
- Most reference values are themselves another tool's result; the errors above are differences from those.

## 3. Licences

Read from the repositories' own files on 2026-12-23. **No source code was read.** An absent file means "not found", not "free".

| Code | Licence | Where it stands |
|---|---|---|
| livox_camera_calib (Yuan), mlcc, MFCalib | GPL-2.0 | LICENSE file |
| CMRNext; tier4 CalibrationTools | GPL-3.0 | LICENSE file |
| SensorsCalibration (OpenCalib, with CRLF); MiscalibrationDetection | Apache-2.0 | LICENSE file |
| MIAS-LCEC | MIT | LICENSE file |
| direct_visual_lidar_calibration (Koide) | MIT | README and package.xml; no LICENSE file |
| automatic_lidar_camera_calibration (Pandey's method, by others) | MIT | badge in the README only |
| SuperGlue (Koide's automatic start value) | **non-commercial research only** | LICENSE file |
| CMRNet | CC BY-NC-SA 4.0 | LICENSE file |
| TLC-Calib | non-commercial only | LICENSE file |
| CalibAnything, LCCNet | none found | nothing in the main folder or README |
| joint-lidar-camera-calib (Li) | not known | the address in the paper is not reachable (404) |
| Levinson, SceneCalib, Park, Ishikawa, EdgeCalib, PLK-Calib, Galibr | — | no code address found in the text of the paper |

**Rule for this work: no code, header or parameter file is copied into mscal from anything that is GPL or has no licence. From a permissive one we still write our own and name the source.**
We work from the papers. SuperGlue and SAM are not used, also not for a start value.

## 4. What fits which sensors

**Why depth decides.** What an error does in the picture, *calculated* (focal length × shift / distance; focal length × angle):

| | 5 cm sideways or up | 5 cm forward, 35° off the middle | 0.1° of turning | 5 cm sideways looks like |
|---|---|---|---|---|
| KITTI (984 px), 5 m | 9.8 px | 6.9 px | 1.7 px | 0.57° |
| KITTI, 10 m | 4.9 px | 3.4 px | 1.7 px | 0.29° |
| KITTI, 20 m | 2.5 px | 1.7 px | 1.7 px | 0.14° |
| KITTI, 50 m | 1.0 px | 0.7 px | 1.7 px | 0.06° |
| UAV (about 6300 px), 67 m | 4.7 px | (not calculated) | 11 px | 0.04° |

Things at 50 m give the angles, things at 5 m the shift, and only both together keep them apart. A shift forward does nothing in the middle of the picture, so it needs near things towards the edges.

| Sensors | Fits | Does not, or beware |
|---|---|---|
| **KITTI**, 64 lines, streets | NID over many scans; picture points on surfaces (the car moves); edges as a check | Hand-eye: the car turns about one axis. The scan is **not** untwisted (KITTI's readme): the camera's 90° are swept in 25 ms, so at 10 m/s up to 12.5 cm at the picture's edges (*calculated*), which looks like a wrong calibration. Intensity probably differs from laser to laser; Pandey corrected it first |
| **UAV**, OS1-64, 24 mm, 65 to 70 m | Angles only, with the lever arm measured and held. Start value and cross-check from the chain camera–SBG–LiDAR | **One height: the shift cannot be told from the angles** (5 cm = 0.04°). 10 ms of time error = 6.4 cm along the flight. Neighbouring LiDAR columns are 0.41 m apart on the ground, about 39 px, so single-scan edges are useless |
| **Rig**, no LiDAR yet | Standing still at 5 to 10 places, near and far things in view: NID. Livox: just wait. Spinning: move it slowly up and down (Koide: 10 s, longer for 16 or 32 lines) | Depends on the LiDAR (question 1). The rig's pictures blur when it moves (known from camera + IMU) |

**The order proposed**

1. **NID** on a cloud built from several scans, with points hidden from the camera removed. Works standing still, uses the whole picture, few parts, all of which we can write.
2. **Picture points held to LiDAR surfaces.** Uses no intensity, so its errors are of another kind. Needs movement; `lidar_odometry` with untwisting exists.
3. **Depth edges** only as a check on the other two. With ordinary picture edges they were the weakest in the papers.

If NID alone meets the criteria of section 7, number 2 is still built, because two different ways that agree are the best check we have (section 6).

Fit with mscal: algorithm of its own beside `target_planes`, working name `lidar_camera.scene_nid`, same direction `T_cam_lidar` (p_cam = R p_lidar + t), own validator, versioned records, candidate only.
Only picture parts inside the intrinsics' validated area of use. No OpenCV types in public headers. `target_planes` is not touched.

## 5. The start value

All the methods proposed improve a start value; none finds it from nothing. Published starts lie at 2 to 5° and 5 to 50 cm.

| From | Good to (expected, not measured) | When |
|---|---|---|
| The chain T_cam_imu × T_imu_lidar from steps 2 and 3 | Angles well; shift as good as the two lever arms, which are weak on the rig | Both steps in use |
| A drawing (CAD) or a tape measure | 1 to 3 cm; angles only as the brackets are square | Rig, UAV |
| Coarse prior `initial_T_cam_lidar`, as in `target_planes` | About 10° / 0.3 m is what that method needs | Always possible |

If the angles are too coarse: a search over the angles alone with a coarse picture, before the full fit. The run records which start value it had.
**How far off the start may be is measured** in stages B and C: starts 1, 2, 5, 10° and 5, 10, 20, 50 cm off, in random directions, 20 of each; reported as the share that arrives at the same answer.

## 6. How a run can tell that it is wrong

A small remaining error is not a sign (KI-2). Proposed, with what each one **cannot** see:

| Check | Catches | Cannot see |
|---|---|---|
| **Two parts of the recording, from different places, agree** | Too little to go on; a lucky fit | What both parts share: wrong intrinsics, time offset, the wide beam |
| **NID and picture points on surfaces agree** | Errors of one way (shadows, laser intensity, edges) | Wrong intrinsics and time offset, which both use |
| **Several start values arrive at the same answer** | A side minimum | A wrong minimum that attracts them all |
| **Small changes make it worse on frames that were held out** (Levinson's test, also with the edge cost, which was not used for the fit) | Errors from 0.25° / 10 cm up (*paper*) | On the frames that were fitted it is nearly empty: every minimum passes |
| **Near and far agree:** fit the angles from far points, the shift from near ones, compare with the full fit | The trade between turning and shifting, KI-2's fault | Whether it is right when there is nothing near or far: then "not known" |
| **Standing or slow against fast; left against right turns** | Time offset, untwisting | A constant shift of the picture |
| **The chain through the IMU agrees,** when steps 2 and 3 are in use | Gross errors, angles | Shifts smaller than the lever arms' own error |
| **Sensitivity per direction** (how steeply the cost rises) | Says which direction is weak | Whether the answer is right. Calculated, so **advisory only** (requirement 4.12.13) |

- As in ADR-0009: a direction the recording does not determine is reported as **"not known from this recording"**, not as a number.
- **The checks are tested themselves.** Wrong results are put in on purpose, above all turning and shifting that cancel at one depth, and we count how many pass. The list is in section 7, the same for building and held-out drives.
- **No limit is set from the data that is then judged.** Limits come from the synthetic scenes and the building data, are written down here and committed, and only then are the held-out recordings opened.

## 7. Data and criteria

**Here now** (*read* on the disk)

| Data | Use | Beware |
|---|---|---|
| KITTI board room, 5 drives on 5 days, 11 to 35 pictures, 21 to 67 scans | Building: first real pictures, untwisting not needed | Same scene each time, 5 to 8 m, looked at many times (KI-2, KI-3). **Never "held out"** |
| Hilti 2021 `UZH_Tracking_Area_Run_2` (89.5 s) and `LAB_Survey_2` (135.7 s): Ouster, Livox, 5 fisheye cameras at 10 Hz | Second sensor set | Only LiDAR and IMU were ever converted: a converter for pictures is needed. How the provider's calibration was made and how the clocks relate is not checked. One rig, so one reference |

**Wanted: KITTI street drives,** `_extract` files (pictures as taken, laser order kept). Sizes asked from the server, nothing downloaded:

| Drive | Role | Size |
|---|---|---|
| 2011_09_26_drive_0005 | building | 978 MB |
| 2011_09_26_drive_0035 | building | 778 MB |
| 2011_09_28_drive_0016 | **held out** | 1158 MB |
| 2011_09_29_drive_0026 | **held out** | 903 MB |
| 2011_09_30_drive_0016 | **held out** | 1724 MB |
| Together | | **5.54 GB** (building alone 1.76 GB; 89 GB free) |

Each held-out drive is from another day with its own reference. What they show (town, campus, road) is to be confirmed on KITTI's page; if one has no near objects it is replaced **before** it is opened.
CC BY-NC-SA: never in the repository or in CI.

**Koide's set** (Zenodo 7779880, CC BY 4.0). Files named in the tool's own guide: `livox.tar.gz` (2 195 827 574 bytes by our catalog), `ouster.tar.gz`, and the same two as `_ros1`; the size of the others is **not known**, Zenodo refuses us.
Wanted, if any: `ouster.tar.gz` first, then `livox.tar.gz`, by browser. **But** the guide pages read do not mention a reference transform in the record. Without one it only shows whether recordings agree with each other. (Since the owner's answers the Ouster file is wanted, section 9.)

**UAV:** not considered for now (owner, 2026-12-23). What section 4 says about one height stays as a finding.

**How good is the reference?** KITTI's own differ by up to 1.0° / 6.8 cm between days (KI-2); how much of that is a real change is not known. If they were made from the board room, they may hold the same trade between turning and
shifting as our own board method. So we compare in three ways: degrees and centimetres; **pixels at 5, 10, 20 and 50 m**; and a test without `velo_to_cam`: calibrate two cameras to the LiDAR separately and compare the
step from camera to camera with KITTI's stereo calibration (Pandey did this). Errors common to both cameras cancel in that test.

**Criteria, proposed, written before any run.** For each held-out drive:

| | Limit | Why this |
|---|---|---|
| Against KITTI's reference | 0.5° and 10 cm | *Public vs reference.* Better than our board method on KITTI (mean 1.7° / 16.6 cm); in reach by the papers; finer than the reference can judge would be empty |
| Camera to camera (left and right grey) against the stereo calibration | 0.3° and 5 cm | Does not use the LiDAR reference |
| Two halves of the drive | 0.3° and 5 cm | Must be clearly tighter than the first line |
| Wrong results put in that pass all checks | at most 1 in 20 of all, and at most 1 in 20 of the pairs that cancel | The point of section 6 |
| Right results that are refused | at most 1 in 5 | A check that refuses everything is no use |

### The wrong results that are put in

Written 2026-12-23, before any run. **72 per drive**, the same list on the synthetic scenes, the building drives and the held-out ones. Each is put on top of the drive's own answer for the left grey camera (whole drive):
p' = R(turn) p + shift, in camera axes (x right, y down, z forward).

| Group | Sizes | Directions | Count |
|---|---|---|---|
| Turning only | 1, 2, 3° | about x, y, z, both signs | 18 |
| Shifting only | 15, 25, 40 cm | along x, y, z, both signs | 18 |
| **Pairs that cancel** at 5, 10 or 20 m in the middle of the picture | shift 15, 25, 40 cm, with the turn below | turn about y with shift along x; turn about x with shift along y; both signs | 36 |

| Turn of the pair (shift / depth, *calculated*) | cancels at 5 m | at 10 m | at 20 m |
|---|---|---|---|
| 15 cm | 1.72° | 0.86° | 0.43° |
| 25 cm | 2.86° | 1.43° | 0.72° |
| 40 cm | 4.58° | 2.29° | 1.15° |

Signs: turn about y by +a goes with shift x = −a × depth; turn about x by +a with shift y = +a × depth.

- **How it is judged:** the put-in result takes the place of the answer. Every check compares what it finds itself (each half, the second method, the other start values, near and far, the held-out frames) with that answer. It passes if all required checks pass.
- **1 in 20 means at most 3 of 72 per drive, and the pairs have the same limit of their own: at most 1 of the 36 per drive.** Both must hold, so that the easy ones do not hide the pairs.
- A put-in result that the checks answer with "not known from this recording" counts as refused, not as passed.
- A put-in result that happens to land within 0.5° and 10 cm of the reference is not wrong; it is taken out, and how many is reported. Both limits are then 1 in 20 of the rest, rounded down.
- If the drive's own answer is refused, nothing is counted for that drive: refusing the 72 would prove nothing.
- The 72 come from one drive and are not independent; the number describes the checks on that drive, not a probability.
- **A wrong answer put in is easier to notice than one the method found itself.** So two more counts are reported beside it, without a limit: fits from bad start values that ended wrong, and whole runs repeated with wrong
  inputs (focal length ±1 %, picture centre ±10 px in x and in y, time offset ±10 and ±30 ms: 10 per drive), with those that end beyond 0.5° or 10 cm and still pass.

### What a right result is

A fit within **0.5° and 10 cm of KITTI's reference** (on synthetic scenes: of the known answer). Nothing else is asked, and none of the checks of section 6 takes part in deciding it.

- Counted on 20 fits per drive: the drive cut into 10 stretches of equal time, each fitted alone, for the left and for the right grey camera. Each fit goes through the checks as a recording of its own.
- Of those that are right, at most 1 in 5 may be refused. If fewer than 10 of the 20 are right, the line is **not judged** for that drive and the numbers are given; the line is then not met.
- Its weakness: the reference may itself be off (above). The number is therefore given with the camera-to-camera test beside it, which does not change what counts as right.

### Success

**Success** = all three held-out drives meet every line. The outcome is reported **for each drive by itself**, never only as a mean. What we will say otherwise, fixed now, per drive:

- The checks pass, the reference disagrees, camera to camera agrees: **undecided**, not a success. Reported with the pixels per distance.
- The checks pass and camera to camera disagrees: the method **or its checks** failed. It stays out of the product.
- The checks refuse a drive: the check worked; the drive does not count as a success.
- A drive that was replaced before it was opened is named in the report, with the reason and what was known of it at that moment.
- No limit is changed after the held-out drives are opened. A second try needs new held-out drives.

These limits are for this comparison, not product accuracy. That depends on what the result is for (question 2).

## 8. Plan

| Stage | What | Shown at the end | Needs |
|---|---|---|---|
| **A** | This note | The note and the questions | — |
| **B** Synthetic | Scene with a known answer: the room and the mounting of `lidar_camera_scene.hpp` (boards, a wall, a floor, no usable texture), written again in Python for the trial (`research/lidar_camera/`). Added: surfaces with an **imperfect** relation of intensity to brightness, shadows, hidden points, 2 to 40 m, **32, 64 and 128 rings**, standing still with one scan per place as the main case. NID written as a trial | Error and reach of the start value per scene; **scenes that must be refused:** one plane, one depth, everything far, no texture; wrong intrinsics and time offset put in, and which check sees them | CPUs, yes to code |
| **C** KITTI, building | Board room, then the two drives of 09_26. Second method. Checks tried with wrong results put in | Table per method; how often wrong ones pass; **limits written down and committed** | Download 1.76 GB |
| **D** Held out | The three other days, once | The table of section 7, whatever it says | Download 3.78 GB |
| **E** Second sensor set | Hilti: converter for pictures, clocks, then both recordings (moving, see section 9) | Same table, "public vs reference" | Yes to the converter |
| **F** Product | Engine, CLI, Advanced; candidate only | Full CI, help texts, evidence page | D passed |
| **G** Owner's data | The rig when it has its Ouster, standing still | Two sets of places agree; agreement with the chain through the IMU | D passed, owner |
| Simple page | Last, only on the owner's word | — | Owner |

If D fails the method stays a script with its evidence, and the note says so.

## 9. Questions for the owner, and the answers of 2026-12-23

In the owner's words: "1.ouster lidar 32/64/128 / 2.各種用途都會用 / 3. 可以 / 4. uav算額外的先不考慮了。"

| Asked | Answer | What follows |
|---|---|---|
| Which LiDAR will the rig get? | Ouster, 32, 64 or 128 lines | All three are served. **Open:** the model, so the vertical field of view; a common clock or trigger |
| What is the result for, at what distance? | All kinds of use | Angles **and** shift must be good, near and far. No relief on the shift |
| Can the rig stand still at 5 to 10 places, near and far things in view? | Yes | NID standing still is the main case |
| Next UAV flights | Extra, not considered for now | Dropped from the plan |
| KITTI street drives | Told, no answer | The managing session decides when |
| Koide's set | No answer | See below |

### What to expect from an Ouster standing still

Distance between neighbouring rings, *calculated*; the fields of view (OS0 90°, OS1 45°, OS2 22.5°) are from memory, to be checked on the data sheet of the model:

| | 32 lines | 64 lines | 128 lines |
|---|---|---|---|
| 45°, at 10 m | 25 cm | 12 cm | 6 cm |
| 45°, in the rig's picture (2378 px) | 60 px | 30 px | 15 px |
| 90°, at 10 m | 51 cm | 25 cm | 12 cm |

- **Standing still, recording longer adds no new lines:** every turn hits the same rings again and only the noise gets smaller. More detail comes from **more places**, or from moving the LiDAR slowly up and down. Koide's longer
  recording for 16 and 32 lines means moving for longer.
- NID does not need the gaps filled: it uses the points there are, over all places together. Expected (not measured): 128 lines good, 64 usable, **32 the doubtful one**. It needs more places, or slow movement with odometry, whose
  own error then comes in. Turning about the picture's x axis and shifting up are what thin rings show worst.
- Finding hidden points gets worse with thin clouds: a gap between rings can look like a free view.
- Standing still, a time offset does no harm, as long as picture and scan are both taken while the rig stands. The recording must show that it stood. For moving recordings the offset has to be found or reported.
- The field of view stays open: only the part that both sensors see counts, and the run reports how much of the picture that is.

### Hilti earlier, or Koide's Ouster files?

- **Hilti stays where it is, stage E.** It has an Ouster, but it moves: read from its IMU, `UZH_Tracking_Area_Run_2` stands still once, for the first 10 s, and `LAB_Survey_2` never for a whole second. Half of the time the sensor
  turns faster than 21 and 14 °/s, so 10 ms between the clocks would already be 0.2° and 0.1°. That tests odometry and clocks, not the rig's main case.
- **Koide's `ouster.tar.gz` is now wanted**, for building only. By its guide the sensor is at rest when a recording starts and is then moved slowly up and down, so each start gives a standing scan and a picture: the nearest thing to
  the rig that is known to us. Still true: no reference is mentioned, so it shows whether recordings agree, not whether they are right; its size is not known to us. By browser, by the owner, if they agree. Stage B and C do not wait for it.

## 10. Not done and not known

- No method was run; every accuracy above is the authors'.
- The papers in the second list were read only in part, and two were not obtained.
- Whether KITTI's reference comes from the board room is a supposition.
- That intensity differs between KITTI's lasers is taken from Pandey's need to correct the same kind of LiDAR; not looked at on our data.

## Sources

[Levinson and Thrun 2013](https://www.roboticsproceedings.org/rss09/p29.pdf) (Robotics: Science and Systems IX) ·
Pandey et al. 2012 (AAAI) · [Yuan 2021](https://arxiv.org/abs/2103.01627) · [mlcc](https://arxiv.org/abs/2109.06550) · [Koide 2023](https://arxiv.org/abs/2302.05094) and its
[guide](https://koide3.github.io/direct_visual_lidar_calibration/) · [Li 2023](https://arxiv.org/abs/2308.12629) · [SceneCalib](https://arxiv.org/abs/2304.05530) · [Park 2020](https://arxiv.org/abs/2001.06175) ·
[Ishikawa 2018](https://arxiv.org/abs/1804.05178) · [PLK-Calib](https://arxiv.org/abs/2503.07955) · [CRLF](https://arxiv.org/abs/2103.04558) · [EdgeCalib](https://arxiv.org/abs/2310.16629) ·
[MFCalib](https://arxiv.org/abs/2409.00992) · [Calib-Anything](https://arxiv.org/abs/2306.02656) · [MIAS-LCEC](https://arxiv.org/abs/2404.18083) · [Galibr](https://arxiv.org/abs/2406.11599) ·
[TLC-Calib](https://arxiv.org/abs/2504.04597) · [Cal or No Cal](https://arxiv.org/abs/2504.01040) · [CMRNext](https://arxiv.org/abs/2402.00129) · [LCCNet](https://arxiv.org/abs/2012.13901) ·
KITTI raw data development kit, readme

## 11. Findings of stage B (added 2026-12-24)

Everything above this heading is the note as recorded before any result (321 lines, sha256 22ee79b9d4488f5a42a3050ffccad215fa4812db8ed43d35a0e1fdcfd85eec47) and is not changed. Synthetic only, NID alone. Tables: `research/lidar_camera/RESULTS_B.md`.

**Two things this method cannot see.** Of 64 results made wrong by wrong inputs, 48 passed every check:

- **The picture centre.** 10 px off, in x or y, gave 0.7 to 0.9° of error in all 32 runs, and no check refused one. The turn takes the error up, and every part of the recording shares it. The centre must therefore come from trusted
  intrinsics; the method cannot check it. Picture points held to surfaces use the same centre, so they are not expected to help (not tried).
- **A time offset when all turns go the same way.** 30 ms at 20°/s gave 0.6° in all 16 runs, none refused. With turns both ways, comparing left with right turns refused all 32 runs, at 30 ms and at 10 ms. So for a moving recording
  turns both ways are required, or the time offset is reported as "not known". Standing still there is no time problem.

**Also found:**

- The four scenes that must be refused were refused in all 16 recordings. In 7 of the 16 "not known", said when nothing is near or nothing is far, was the **only** check that did it. It is a required check.
- Of the 66 fits that ended wrong from bad start values (mostly 10° off), none passed the checks. The 72 put in: none of 288 passed. Both on the easy scene.
- "Small changes make it worse" missed two results that were 2.6 m off (0.95 and 0.99 of the changes made them worse). It stays a figure to report, not a check to rely on.
- The scene is too easy: errors of a few hundredths of a degree with half of the texture alike. No limit is set from these figures alone.

**Fixed on 2026-12-24, before any KITTI street result exists** (rule by the managing session):

- "The held-out drives are touched only if at least one method is within 0.5 deg and 10 cm of KITTI's reference for the whole drive on BOTH 0005 and 0035. Otherwise stage C stops there and comes back to the managing session."
- Going on to the held-out drives needs the managing session's word in any case. They are the three named in section 7: 2011_09_28_drive_0016, 2011_09_29_drive_0026, 2011_09_30_drive_0016.
- Beside this rule and not part of it: five starts per building drive, 5° and 20 cm off, to see whether the reach found on the synthetic scene holds on real data.

## 12. Stage C, NID on the building drives (added 2026-12-24)

Sections 1 to 11 are unchanged. Public data against KITTI's reference. Tables: `research/lidar_camera/RESULTS_C.md`.

**NID misses the rule of section 11 on both drives:** 0005 by 3.54° / 56.4 cm, 0035 by 0.51° / 13.3 cm (limit 0.5° / 10 cm). The halves refused both results, so a run would have noticed. The held-out drives stay closed; the picture-point method decides the rule.
This does not settle the rig's main case: the car never stands on these drives.

## 13. Stage C ends: picture points, a corrected reader, a standing rig (added 2026-12-24)

Sections 1 to 12 are unchanged. Tables and which file ran: `research/lidar_camera/RESULTS_C2.md`.

**Neither method meets the rule of section 11 on both drives. Stage C stops, the held-out drives stay closed, and nothing goes into the product.** Whole drive, left camera, public data against KITTI's reference (limit 0.5° / 10 cm):

| | 0005 | 0035 |
|---|---|---|
| NID | 3.54° / 56.4 cm, missed | 0.51° / 13.3 cm, missed |
| Picture points held to surfaces | 0.29° / 5.8 cm, met | 0.19° / 24.8 cm, missed |

- On 0035 the halves refuse the picture points' answer, so a run would have noticed. On both drives left against right turns refuse, on 0005 a result that is right.
- Five far starts (5°, 20 cm) all came back to the same answer, on 0035 to the same wrong one: agreement between starts does not show that a result is right.

**A mistake of ours, found after these results.** KITTI's scans are already corrected for the car's motion; our reader did it again. Shown without any calibration (`seam.py`). Section 12 rests on the same reader.
A **second look** with only that changed gives NID 7.42° / 396.0 cm and 0.38° / 7.6 cm, picture points 0.17° / 2.8 cm and 0.17° / 16.6 cm. Still neither on both, so the verdict stays. It is the same data again and no new evidence for a method.

**The rest of the miss on 0035** lies along the driving direction, 16.2 cm (second look).

- *Calculated by the managing session, not tested:* at a median 4.6 m/s this equals about 35 ms. On a car that only drives forward, a shift along the way, a time offset and an error of the reference cannot be told apart. This is the blind spot of section 11 in another form; left against right turns refused there. A rig standing at separate places does not have it.
- *Looked at afterwards, no new fit:* one **fixed** time offset or reference error does not fit well. The slow half (3.2 m/s) is off by 24.1 cm along the way and the fast half (6.4 m/s) by 4.8 cm; 0005, with the same reference, by 1.0 cm the other way. The cause is not known.

**For the rig, standing** (synthetic, an easy scene: it says what is too little, not what is enough; picture points):

- **At least 8 places.** With 5 the answers were right, but the halves accepted only 5 of 20; with 8, 10, 15 and 20 all.
- **The places must be really apart,** up to 0.8 m to the side in the scene. A pan head on one spot gave no right answer in 50 recordings. Turning on the spot about several axes worked only with near-perfect LiDAR motion.
- **The LiDAR's motion between the places decides.** With errors of 0.05° / 1 cm the halves refuse nearly every right result, with 0.1° / 4 cm many results are wrong. What a standing Ouster reaches is not known.
- No wrong result was accepted in the 400 recordings.

**To the picture centre in section 11:** the 0.7 to 0.9° for 10 px belong to the synthetic camera, focal length 600 px. On the rig (about 2400 px) 10 px would be about 0.24° (*calculated by the managing session, not measured*).

**What is open:** a recording of a rig that stands, 10 or more places, near and far things in view. Neither KITTI drive has one, so the rig's main case has not been tested on real data.

## 14. A rehearsal on a real Ouster: Koide's recording (added 2026-12-24)

Sections 1 to 13 are unchanged. Rule written before any fit: `research/lidar_camera/KOIDE_OUSTER.md`. Results: `research/lidar_camera/RESULTS_KOIDE.md`.

**Both methods: "Refused on this recording; undecided whether the places are too few or the method fails."** No accuracy is claimed: the recording has no reference and only 4 standing places, two per bag, 23 and 8 cm apart. The verdict of stage C stays, the held-out drives stay closed.

- **NID** gave an answer in seconds, but its two bags differ by 1.26° / 8.4 cm (limit 0.3° / 5 cm), near and far do not agree, and none of five far starts came back.
- **Picture points gave no answer.** They look for a surface within 25 px of a pixel, set on a camera of 600 px focal length. In this camera (1455 px) the 32 rings lie about 75 px apart, so only points of one ring are in reach.

**What this means for the rig** (*calculated, the rig's LiDAR model is not known yet*): at about 2400 px, rings are 60 / 30 / 15 px apart for 32 / 64 / 128 lines over 45°, and twice that over 90°. The method as it stands fails with 32 lines and probably with 64 over 45°.
A reach that follows the ring spacing would be a new version of the method. It needs a list of its own, written before it runs.

The list of what a standing recording of the rig must have is in the results file. First on it: 10 or more places really apart, about 5 s at each, near and far things in view.

## 15. Picture points that follow the rings, and NID on a dense scan (added 2026-12-24)

Sections 1 to 14 are unchanged. Rules written before the runs: `research/lidar_camera/RINGS.md` and `FARO.md`. Results: `RESULTS_RINGS.md` and `RESULTS_FARO.md` in the same folder.

**Nothing goes into the product, stage C's verdict stays, the held-out drives stay closed.** The owner's LiDAR is an Ouster OS1, used with 32, 64 and 128 lines.

**Picture points, version 2:** the surface under a pixel comes from the three rings nearest to it, no longer from a fixed distance in pixels.

- *Synthetic, ten standing places, the rig's camera:* it works for the OS1 with 32, 64 and 128 lines (right 10 of 10, accepted 9, 10, 10) and for the OS0 with 64 and 128. **OS0-32: "not for this LiDAR".** Version 1 works only with OS1-128. No wrong result was accepted in 296 runs.
- **The LiDAR's motion between the places decides.** With an error of 0.02° / 0.5 cm the halves accept 2 of 10, with 0.05° / 1 cm none. What a standing Ouster reaches is still not known.
- *KITTI:* 0005 0.21° / 4.5 cm, met; 0035 0.15° / 15.6 cm, missed. On 0005 its halves now refuse. So: **"version 2 for sparse rings only, not shown on real data"**; version 1 stays the one for dense rings.

**NID on one dense survey scan, for information:** it came back to a pose made by hand from 0 of 20 starts. One place and a comparison made by hand, so no verdict on the method.

**A fault of ours, found there (KI-45):** the test for hidden points, shared by all methods, drops surfaces seen at a flat angle, above all the ground. On one scan of each KITTI drive only 29 and 32 % of the ground points were kept; at the rig's focal length, on synthetic scans of an OS1, 80 to 98 %. Whether it changed a result is not known. It is not repaired: that would be a new version, with a list of its own.

**On a real recording a program must say which pair of places it left out and how many remain.**

## 16. A witness for the LiDAR's motion, and the test for hidden points (added 2026-12-24)

Sections 1 to 15 are unchanged. Rules written before the runs: `research/lidar_camera/TURN_CHECK.md`, `TURN_CHECK2.md`, `HIDDEN.md`. Results: `RESULTS_WITNESS.md` in the same folder. All synthetic; nothing goes into the product.

**The pictures' turn as a check of the LiDAR's turn between places.** It is the only witness we have from outside the LiDAR. It sees the turn, not the shift.

- Version 1, all pairs of places: **missed.** No alarm in any run, because the camera's own turn is far off in a quarter of the pairs.
- Version 2, only pairs whose camera turn has a small calculated deviation: **passes** for the OS1 with 32, 64 and 128 lines. Of 10 recordings each, 9 without error give no alarm, 9 with 0.05° / 1 cm and 9 with 0.1° / 4 cm give one, and 1 is "not known" because too few pairs are left. An error of 0.02° / 0.5 cm is out of its reach. Not shown on real data.

**The new test for hidden points (KI-45): missed, narrowly, and stopped.** At 600 px it passes for all LiDARs. At 2400 px 11.3 % (OS1-32) and 10.9 % (OS0-64) of the hidden points get through, limit 10 %, and the ground kept falls with OS1-32 and OS1-64. No calibration was made with it, KITTI was not run again, and the old test stays in use.

**The work without a board rests here** until the owner's first standing recording with the OS1 on the rig. What to check on it first, in this order, is in `RESULTS_WITNESS.md`.
