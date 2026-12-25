# KI-52: matching with the surroundings, results

Judged by [SURROUNDINGS.md](SURROUNDINGS.md), closed before the run. 25 December 2026, 16:11:50 to 17:32:12; 60 of 60 simulated and 12 of 12 real rows, none repeated or paused, checksums the same before and after.

**In simulation the wrong results are gone. On real recordings the mounting did not hold, so the new way does not become the usual one before the reason is known.**

## Part 1: simulated, seeds 301 to 310

| | Old way | New way | Verdict |
|---|---|---|---|
| Step 2: passes and is wrong | 3 of 30 | 0 of 30 | |
| Step 2: good | 0 | 30 | |
| Step 2: passes | 3 | 30 | **Side 1 holds** |
| Step 2: place off, middle (largest) | 78 (111) mm | 1.8 (3.0) mm | |
| Step 3: passes, none of them wrong | 0 of 30 | 21 of 30, 27 needed | **Side 2 fails** |
| Step 3: place off, middle (largest) | 16 (49) mm | 3.7 (6.4) mm | |

- **Side 2:** the nine refused results are right. The scale check alone refuses them. This was expected.
- **No harm holds:** the new way is nearer to the truth in all 60.
- **Time holds:** 0.96 times the old way's, as the middle of the 60 ratios.
- **Memory,** one development recording (OS1-128, two minutes) alone: 336 MB against 89 MB; 149 and 157 s against 151 and 204 s.

## Part 2: real, Hilti SLAM Challenge 2021: mixed

| | Old way | New way | |
|---|---|---|---|
| Turning against the gyro, mean of three, UZH | 1.038 | 1.006 | |
| The same, LAB | 1.017 | 1.004 | **holds,** nearer to 1 in 6 of 6 |
| Length of the path, UZH | 0.982 | 0.979 | |
| The same, LAB | 0.997 | 0.997 | **holds** |
| From the provider's mounting: UZH, cameras' IMU | 19.4 mm, 0.17° | 26.6 mm, 0.13° | |
| UZH, LiDAR's IMU | 17.6 mm, 0.21° | 24.4 mm, 0.27° | |
| LAB, cameras' IMU | 9.5 mm, 0.21° | 37.4 mm, 0.16° | |
| LAB, LiDAR's IMU | 23.9 mm, 0.28° | 19.2 mm, 0.22° | **fails,** 5 mm farther allowed |

The program refuses all 12, old and new, each at least because the rig turns too little.

## Looked at afterwards, not judged

- **Halves agree, recordings do not.** With the new way the halves of a recording agree within 4 to 10 mm (old: 25 to 42 mm). The two recordings still give places 17 to 22 mm apart for the same mounting (old: 20 to 22 mm). So halves that agree do not show here that the place is right.
- **It is not the estimator** (*simulated* from the real motion with a known answer; what each outcome means was written before):

| What the estimator got | Place off |
|---|---|
| The true path | at most 0.5 mm |
| Path with unrest as large as the real misfit, 20 draws | LAB at most 2.9 mm; UZH middle 3 mm, largest 10.5 mm |
| Accelerometer 1 % too small, axes 0.5° askew, or a path that tilts slowly by 0.1° | at most 5.7 mm |

- **So the reason is open.** Not tested: larger faults of the IMU, a path that is wrong in another way, and the provider's own values, whose accuracy is not stated.
