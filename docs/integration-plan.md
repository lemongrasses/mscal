# Bringing the simple workflow and the existing system together (plan, 2026-12-17)

Owner's decision (2026-12-17): the simple page of `vnext/simple-collect` (ADR-0008) is the intended way to use mscal. Keep
the robustness of the engine underneath, remove what exists twice, and cut the release candidate from the result.
This plan was prepared from a review of that branch at `ba1560a` and agreed between the two sessions that work on the
branches.

**State, 2026-12-18:** the simple page is in (step 9, owner's go-ahead): `80438a8`, which is also `main` since then, here and on origin. On that
commit the full local CI passed (232, 269, 232 and 269 tests, x86 and emulated ARM64; dataset and screenshot tests skipped) and so did the
ARM64 package check in an emulated container. The drawn camera screens followed (`6f3973b`). Open: step 7, and `0.2.0~rc1`. What comes next is
in [direction.md](direction.md). Below is the record of how it got there.

**State, 2026-12-17, evening:** steps 1 to 4, 6 and 8 are done on `vnext/simple-collect` (`275a8bb`; local, not pushed), reviewed by the
core session by reading. Step 5 followed (`cef9ffc`). Open: 7 and 9. The full local CI with ARM64 passed on `275a8bb`. On
`8739461`, with step 5 and `vnext/main` up to `59784c8`, it did **not** pass: three of the four jobs did, and the ARM64 dev job
failed 1 of 267 tests, `GuiSimple.ThePageTheReviewAndTheProgramAgree`. Two causes, both in the test:
its 60 s wait for the page to finish replaying had almost no margin on emulated ARM64 (39 s alone, 53 to 56 s beside other load); and,
found by the other session once the wait was longer, page and program had chosen different pictures (45 and 46, two copies of one view).
Each had replayed the source, and a replay stamps pictures when it delivers them, so they judged two recordings. A gap over
0.5 s before a picture makes `CaptureSession::choose` judge its movement against the next picture, not the one before. Changing only that gap
in one recording brings the difference about; that it did so in the failing run is inferred, its files were gone. On one recording the choice does not
vary. On `409727d` the program judges the page's own recording and the wait is 180 s; no calibration limit changed. The
full local CI **passed** on that commit, all four jobs (232, 268, 232 and 268 tests), this test on emulated ARM64 beside the others in 252 s.
Skipped as always there: the dataset and screenshot tests, and on ARM64 also the ROS 2 and rosbag ones. The CI does not build the ROS 2 listener (step 7);
the other session built and tested it on this PC (`build/dev-ros2`, 268 tests). Its first wait took 95 s there and ended: slow, not stuck. The
ARM64 package check passed on the same commit (emulated container, not a Jetson). Step 9 waited for the owner's go-ahead.

## Result of the review

**Sound, and worth integrating.** The page is a thin layer over the engine: it records with the ordinary Recorder, feeds
the same capture sessions as the review windows, makes the same tasks and runs, and adoption stays an explicit step. It
opens no second way around the hardware gates. Older recordings still open (manifest `mscal.capture/4`, `/1` to `/3` read).

| Checked | How | Result |
|---|---|---|
| Both branches together | trial merge of `ad3bcc3` and `ba1560a` in a throwaway clone, ROS 2 listener built in | no text conflict; 243 tests, none failed, 7 always skipped on this PC |
| Loss between driver and mscal | fake driver, 1920×1200 at 20 Hz for 60 s, local | 1200 sent, 1152 written, 48 reported lost: exact |
| Listener crash, NaN samples, changed picture size, closing while recording, two cameras | fault injection | each is stopped or refused, and named |
| The rig's recording of 2026-12-16 | replay | **defect**: "23 gaps … missing" although all 9139 samples are there (cause: arrival in bursts). Fixed in `af62642`: replayed again, no such warning |
| The same recording with 80 ms of IMU data cut out of every 600 ms | replay at `af62642` | the gaps are named ("IMU without gaps: 0 %"). The board is hardly in view in this recording, so it was not enough for that reason alone; the other session showed the verdict on EuRoC `imu_april`. It also showed a defect of the core: the amount read 0.05 % instead of 14 % (fixed) |
| Pictures lost between the driver and the listener | fake driver, 1920×1200 at 20 Hz | best effort loses 2 to 7 %, reliable none. `428f660` asks for reliable delivery when the driver offers it |
| Whole test suite at `af62642`, listener built in | x86, throwaway clone | 246 tests, one failed: two test runs on this PC heard each other's pictures (the test used fixed topic names; changed in `428f660`) |

None of this touched a sensor.

## What exists twice, and which one stays

| | Today | After |
|---|---|---|
| "Enough" | the page's verdict follows the checks of the validator; the review window turns green by the older position bars (`CaptureCoverage::good_enough`) | one verdict, the page's; the bars (`good_enough`) become hints |
| Limits behind it | `limits_of` (page) and `check_threshold` (timing report) each read the validator's defaults | one function that also honours the task's own limits |
| Advice for a failed check | one table for the page, one for the result view | one table with a short and a full text; a test asks for both on every deciding check |
| Recording loop | `engine::record` and `Collector::run` | one loop with a place to look at samples as they pass |
| Outlier pictures | the trial calibration repeats the rule of the run | one function |
| Lost IMU samples | the page counts gaps its own way | the reader's sentence (`loss_note`) and the share used by the check (`PairSupport`) |

## Steps

Each step is one or a few commits with all tests passing. "Page" is the session working on `vnext/simple-collect`, "core" the
one on `vnext/main`. A file has one owner at a time.

| # | Step | Who | Done when |
|---|---|---|---|
| 1 | Merge `vnext/main` **into** `vnext/simple-collect`, so that the mainline stays releasable meanwhile. Repeated when `vnext/main` moves | page | **done** up to `7239cd4` |
| 2 | Lost IMU data: `loss_note` in the warnings, motion across a gap not counted, ENOUGH asks for the share of `imu_support` and for enough time without a gap for the lever arm. Reliable delivery from the drivers where they offer it | page | **done**: the rig's recording gives no false warning; a recording the check will refuse is not called ENOUGH |
| 3 | One verdict and one set of limits, used by the page, the review window and `mscal collect` | page; core for the limits | **done** (`275a8bb`): one synthetic recording, enough and not enough; same pictures, verdict and checks |
| 4 | One advice table, one recording loop, one outlier rule. The loop writes everything; what selects pictures only looks on | core: table, outlier rule; page: loop | **done** (`9c0e5e5`, `2882c1b`) |
| 5 | A recording that was cut off is offered for recovery when the page opens | page | **done** (`cef9ffc`): a killed collection is found, recovered and used, in a test; "Leave it" deletes nothing |
| 6 | Every picture of the camera step is kept; the calibration uses the selection, which can be reviewed and changed later. The search after Stop uses a selection: searching one picture takes 0.5 to 0.7 s on the Jetson | page; core for the selection | **done** (`c71a2c9`, `186f84a`, `68ba20c`): a collection can be opened again, shows what was selected and why, and a changed selection gives a new task and run. The time of the search on the Jetson is not measured (B4b) |
| 7 | Local CI and the GitHub workflow also build and test with the listener | core | a fourth configuration in `scripts/ci_local.sh` |
| 8 | Endurance tests, offline: camera at full size and rate, IMU for hours | core | **done**: 30 min of camera and IMU and 100 min of IMU, all there, bit for bit. The first 100 min showed a defect of the recorder (samples lost while the disk stood still), fixed before these |
| 9 | `vnext/main` takes the branch; full local CI and package check on that commit; `0.2.0~rc1` | core, after the owner's go-ahead | merge, CI and package check **done** (`80438a8`); the candidate is open, `docs/release-candidate.md` part A |

Steps 2 to 5 do not depend on a sensor. The rig comes after 9, with an authorisation for that session; see decision 3 for
the package that is on the Jetson meanwhile.

**Open, cause unknown:** `WorkflowStatesTest.ExternalIntrinsicsInputIsNotWaiting` failed once on `vnext/simple-collect`; the
output was not kept. Since then 240 and 5384 repeats under load passed. If it comes back, keep the log.

## Decisions for the owner

1. **Decided 2026-12-17: the camera step keeps every picture.** "Keep every recorded image, but use only the selected images for
   calibration. Preserve the selection status and allow users to review or reselect frames later." To plan for: about 1.9 GB per
   minute as lossless PNG (measured on the rig's own pictures, 1920×1200 at 20 Hz), so 8 minutes in the 16 GB that the Jetson had
   free on 2026-12-16; whether the Jetson can encode at that rate beside its drivers is not measured (B4 of
   `docs/release-candidate.md`).
2. **Decided 2026-12-17: a calibration still fails when more than half of the motion has IMU gaps**, "however, being below 50% should
   not automatically imply sufficient data quality. The remaining usable motion and timing continuity still need to satisfy the
   calibration requirements." What guards that, and the one pattern that gets past: `docs/evidence/imu_loss.md` (KI-12).
3. **An interim package for the Jetson?** The package that is there, or was handed over for it, has the false "data is missing" warning and
   loses some pictures between driver and mscal. **Recommended:** one new package from `vnext/simple-collect` once its ARM64
   tests and package check pass. It is not the release candidate; installing it is the owner's step.
4. **Should `lever_arm_support` decide?** Short gaps about once a second can leave a slightly wrong lever arm that passes every check
   (10 of 117 on one public recording, none of 105 on others). As a Required check at one half it would refuse all ten, and about
   three quarters of the good results from recordings damaged that way; it never touches a recording without gaps. **Recommended:** keep
   it Advisory, as it is now, until the rig has recordings with real loss.

## Not part of this

LiDAR and IMU noise stay under **Advanced**, unchanged; LiDAR results stay candidates. No new calibration, no change of a
limit. (It also said no merge into `main`; the owner decided otherwise on 2026-12-18.)
