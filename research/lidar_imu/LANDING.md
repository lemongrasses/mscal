# KI-52: may the corrected way land as a choice on trial?

Written before the run and closed with checksums. It is about `odometry_map = surroundings` after the correction of 25 December 2026 (a scan is left out of its own map, a failure stays a failure, a failed scan touches neither the map nor its neighbours).

**It decides one thing: whether this way may land as a choice, marked "on trial".** The usual way stays `last_scans`. Whether it ever becomes the usual one is decided by "The next judge" in [RESULTS_SURROUNDINGS.md](RESULTS_SURROUNDINGS.md), on recordings of the rig's own OS1.

*Passes*, *wrong* (more than 1°, 3 cm or 5 ms) and *good* (at most 1.5 cm, 0.25° and 2 ms) are as in [SURROUNDINGS.md](SURROUNDINGS.md).

## What is run

| | Recordings | Seeds |
|---|---|---|
| **Clean**, simulated | 60: step 2 and step 3, OS1 with 32, 64 and 128 lines, both ways each | 311 to 320, never used |
| **With faults**, simulated | 72: the same turnings and LiDARs, 60 s, new way only, six kinds of fault | 331 and 332, never used |
| **Time**, alone on the machine's cores that are mine | step 2, 120 s, one per LiDAR, old, new, old, new | 311 |
| **Real** | Hilti UZH run 2 and LAB Survey 2, three IMUs each, both ways | |

**The faults** (`faults.py`)
- *Foreign:* ten single scans, the first one among them, become scans of ten other rooms, turned askew.
- *Blocked:* 15 such scans in a row, so 1.5 s.
- *Slip:* from one scan on the LiDAR sits differently in its mount, by 30° and 60 cm, 10° and 30 cm, 5° and 15 cm, or 2° and 5 cm.

## It may land when all of these hold

| | Condition |
|---|---|
| **1. No wrong result passes** | 0 of the 60 clean recordings and 0 of the 24 with foreign or blocked scans |
| **2. The cure is still there** | step 2: at least 29 of 30 good and at least 27 of 30 pass |
| **3. No harm** | in none of the 60 is the place more than 5 mm farther off than with the old way |
| **4. Faults are counted** | every foreign and every blocked scan (300) counts as failed |
| **5. No false alarm** | in each of the 60 clean recordings at most 1 % of the scans count as failed |
| **6. A slip does not pass** | 0 of the 48 results with a slip pass |
| **7. Time** | for each of the three LiDARs at most 1.25 times the old way's (mean of two over mean of two) |
| **8. Real, turning** | nearer to 1 against the gyro than the old way in all six pairs, and within 1.0 % in the mean of the three gyros, in both recordings |
| **9. Real, length** | not farther from 1 than the old way by more than 0.005, in both recordings |

One that fails, and it does not land. A row that is missing: no verdict. The vehicle session has read the code before the run; if all conditions hold, the whole test suite follows before it lands.

**Why 6 asks for the result and not for a failed scan.** When the LiDAR moves in its mount and the path follows it, the path is right and there is nothing to count. What is wrong is the mounting, and that is for the other checks. So how many slips are counted is reported, and the condition is that no such result passes.

## Reported, but no condition here

- **Hilti's mounting.** It was a condition in SURROUNDINGS.md and it **failed**: the place came out up to 28 mm farther from the provider's than with the old way. The reason has not been found, and the correction does not touch it (it moves the places by 0.2 mm). It is not asked again here, because an answer would be known beforehand and asking in another form would only hide the failure. It is the reason why this way can only land as a trial. All four numbers are reported.
- **Step 3's share of passes.** It also **failed** before (21 of 30, 27 needed) and is expected to come out the same: the scale check refuses right results. Reported with what refuses them.
- **Refused after a block:** of the 12 recordings with a blocked LiDAR, how many are refused, and how many of those had a right result. That is the price a user pays: a good recording made again.
- Errors, checks that refuse, and the number of failed scans of every recording, Hilti above all: a path that is lost stays lost, so this way can refuse good recordings. For each refused row which checks refused it, so that a wrong path held back by a single check is seen; for each row that passes how many scans failed.
- The distances between pairs of recordings in "The next judge" are calculated again from the 60 clean rows; its limits stay.

## For all rows

One program, its checksum closed with this text and the scripts. No row is repeated or left out; after a crash only the missing ones are run. A recording without a result counts as not passed and not good, and if it had faults put in, its faults as not counted.

**Closed with these checksums** (sha256). The code is not on `next` yet; it is commit 80dca08b1e of its own branch, and it is known by the sums of its files, because the commit gets a new name when `next` moves on.

| | |
|---|---|
| program `mscal` | `6e55cc47c9c890cf3c0c3d8def36840c1f250b0a0664fa68f65fe47d0f867eda` |
| program `scans` (from `scans.cpp`) | `fd2ac684f554d2b7ce424032af9138c84882acc300c8449f5de474b1021f8f8e` |
| `lidar_imu.cpp` | `b937e84469289faa90ea73a274093260140ad3081c476bbae4ade49dee3caceb` |
| `lidar_odometry.cpp` | `a8bc3c8f2faaeff1959d653a70314f8941f7ff295a7b007cf9fb23417c98b1f3` |
| `lidar_odometry.hpp` | `823b91724b8c90412285045ba563d6d8f7e8758e62aba65b0efe2de16cbc2412` |

This text and the scripts: `landing.sha256`, checked from the top folder of the repository.

## What I know already

- **Development, simulated:** faults on seeds 9021 to 9023 (24 recordings) with this code: 100 of 100 foreign and blocked scans counted, no wrong result passes, none of 16 with a slip passes, 2 of the slips are counted. After each of the 4 blocks the path was lost and the result refused.
- **Condition 1 can fail.** In one of the four with foreign scans the path took up again in a wrong place without further failed scans, and the place came out 44 cm wrong. Gravity, scale and the halves refused it. Nothing makes sure that they always do.
- **Time** with nearly this code (before failed scans were kept out of the map and off the path), alone, seed 9003: 1.04, 1.08 and 1.07 for 32, 64 and 128 lines.
- **Hilti** has been run with the scan left out of its map, and the mountings moved by at most 0.2 mm. So I expect 8 and 9 to come out as last time: 1.006 and 1.004, 0.979 and 0.997. Conditions 8 and 9 can show that something broke; they are no new evidence.
- **The clean ones** I expect as last time: step 2 all good, step 3 about 21 of 30 passing, all refusals by the scale.
