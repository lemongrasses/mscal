# KI-52: does matching with the surroundings cure it?

Written before the run and closed with checksums. The cure is the setting `odometry_map = surroundings` of the LiDAR + IMU step (1.4.0). The way until then is `last_scans`, in the same program.

## What is different

| | Until now (`last_scans`) | New (`surroundings`) |
|---|---|---|
| Map that a scan is matched with | the 10 scans before it | all scans before and after it, up to 100 m of path away |
| Its cells | 60 cm, also across an edge | 80 cm, split to 40 and 20 cm until flat |
| Motion within a sweep | straight lines between the scan poses | a curve through the poses around it |
| Pose of a scan | at the start of its sweep | in the middle of its sweep |
| Passes over the recording | 3 | 4 |

The gyro takes no part in it, so the LiDAR's turning can still be checked against the gyro. No check and no limit is changed.

## Part 1: simulated

**60 new recordings,** made exactly as in [QUICK_TURNS.md](QUICK_TURNS.md): the turning of step 2 and of step 3, OS1 with 32, 64 and 128 lines, seeds 301 to 310, never used before. Both ways are calculated from the same recording, one after the other.

**Words**
- *Passes* and *wrong* (more than 1°, 3 cm or 5 ms) as in QUICK_TURNS.md.
- *Good:* at most 1.5 cm, 0.25° and 2 ms.

**Verdict**

| | Cured when, with the new way |
|---|---|
| **Side 1:** wrong results pass (step 2) | none of 30 passes and is wrong, **and** at least 29 of 30 are good, **and** at least 27 of 30 pass |
| **Side 2:** right results are refused (step 3) | at least 27 of 30 pass, **and** none of them is wrong |
| **No harm** | in none of the 60 is the place more than 5 mm farther off than with the old way |

- One pass that is wrong, in either step, and KI-52 is not cured, whatever else came out.
- If a row is missing there is no verdict.
- Each side is said by itself. If side 1 holds and side 2 does not, the entry says: "wrong results no longer pass; the turning of step 3 is still refused".

**Reported, in no verdict:** the middle and largest error, which checks refuse, turning and moving against the true path and turning against the gyro.

**What side 1 proves.** That these wrong results no longer *arise*, in these simulations. It does not prove that a check would catch one: no check is changed, and `last_scans` can still be chosen and still has the defect. The check that should have caught it is the LiDAR's turning against the gyro (3.6 to 5.6 % too much in step 2, see [RESULTS_QUICK_TURNS.md](RESULTS_QUICK_TURNS.md)). The program has both and never compares how much they turn. That check is work of its own, with its own rule.

**The price**
- Time from the start of the calculation to its end, by the run's own record; reading in and checking the recording is the same for both ways and is not in it.
- Accepted when the new way takes at most 1.25 times as long as the old one, as the middle of the 60 ratios. It is no part of the cure: if it is missed, that is said beside the verdict.
- A row that was paused while it ran is written into `held.txt` at the pause and left out of the time only.
- Besides, one development recording (OS1-128, step 2, 120 s) runs alone, both ways: seconds and the most memory used.

## Part 2: real recordings

Public ones, Hilti SLAM Challenge 2021, a LiDAR with 64 lines carried by hand: UZH run 2 (90 s) and LAB Survey 2 (136 s), each whole, each with three IMUs. The new way has not been run on either. Nobody turned the rig for a calibration there, so no result has to pass.

| | Holds when |
|---|---|
| **Turning against the gyro** | nearer to 1 than with the old way for all six pairs, **and** within 1.0 % in the mean of the three gyros, for both recordings |
| **Length of the path** against the reference (motion capture, published ground truth; `scripts/hilti/odometry_scale.py`) | not farther from 1 than with the old way by more than 0.005, for both |
| **Mounting** against the provider's calibration (IMU of the cameras and of the LiDAR, so four pairs) | not farther from it than with the old way by more than 5 mm or 0.1° |

- All three hold: *"holds on real recordings"*. The first fails: *"not confirmed on real recordings"*. Otherwise: *"mixed"*, with what failed.
- The three gyros differ among themselves by about 1.2 %. How exact the provider's calibration and the references are is not stated by the provider.

## What follows

| Came out | The new way |
|---|---|
| Side 1, no harm and part 2 hold; side 2 holds or not | becomes the usual one, after the vehicle session has read the code and the whole test suite is green. The old one stays selectable. If side 2 failed, KI-52 stays open for step 3 |
| Side 1 fails | does not become the usual one |
| "No harm" fails | does not become the usual one before the reason for each such recording is known |
| Part 2 is not "holds" | does not become the usual one before the reason is known, however part 1 came out |

## For all rows

- One program for all of them: `next` 046c038 with the cure. Its checksum is closed together with this text and the scripts, and each simulated row keeps the program's own.
- As in QUICK_TURNS.md: no row is repeated or left out; after a crash only the missing ones are run; a recording without a result counts as not passed and not good.

## What I know already

- **Ten development recordings** (simulated, seeds 9001 to 9005, in no table). The new way was made on 9001 and tried on the others:

| | Old way, off | New way, off | New way passes |
|---|---|---|---|
| Step 2 (5) | 26 to 101 mm | 0.7 to 2.0 mm | 5 of 5 |
| Step 3 (5) | 3.5 to 29 mm | 2.0 to 5.6 mm | 3 of 5 |

- The two of step 3 that were refused were 2 and 3 mm off; the scale check refused them (0.957 and 0.960, limit 0.97).
- **Ten more** (seeds 9006 to 9010), run with the finished code, which was not changed after them (the program was only built again on the new `next`, and repeats a row of each step):

| | Old way, off | New way, off | New way passes |
|---|---|---|---|
| Step 2 (7) | 42 to 92 mm | 1.0 to 2.0 mm | 7 of 7 |
| Step 3 (3) | 9 to 26 mm | 1.8 to 5.2 mm | 2 of 3 |

- **The scale comes out too small by itself where the path shakes a little.** With the *true* path and 1.5 mm of unrest from scan to scan the estimate is 0.88 to 0.91 for step 3 and 0.997 to 0.999 for step 2. With step 3 hardly anything but the straying of 5 cm shows the scale.
- **So I expect** side 1 to hold, with errors of 1 to 3 mm, and **side 2 to fail:** of 17 development recordings of step 3 with the new way, 12 passed and 5 were refused, all by the scale. That would be about 21 of 30. For the time I expect about the same.
- Tried and dropped, on seed 9001: a map of 5 s before and after (its slow tilting stays: 23 mm); the map of the whole recording straight after the first pass (it holds walls twice: 183 mm). That is why one pass with a growing map comes first.
- **Real recordings, old way,** run today with the same program to test the script:

| | Turning against the three gyros | Length | From the provider's mounting (cameras' IMU, LiDAR's IMU) |
|---|---|---|---|
| UZH run 2 | 1.032, 1.044, 1.039 | 0.982 | 19.4 mm, 0.17° and 17.6 mm, 0.21° |
| LAB Survey 2 | 1.013, 1.020, 1.018 | 0.997 | 9.5 mm, 0.21° and 23.9 mm, 0.28° |

  All six are refused, each of them also because the rig turns too little. For the new way I expect turning within 1 %; for length and mounting I have no expectation.
- The room of the simulation is an easy one: flat walls, nobody walks through it. Part 2 is the test against that.
