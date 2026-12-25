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

## A second look, not planned before

Real data, new way, places along the LiDAR's z axis. The difference has two parts:
- **Between the recordings** all three IMUs move together, by 16 to 21 mm. So this part comes from the path or the motion and not from one IMU.
- **Between the cameras' IMU and the LiDAR's** we get 82 to 87 mm, in both recordings and with either way. The provider says 111.5 mm. So at least one of our two places is well off the provider's, whichever way is used. Who is right is not known. It does not explain the first part.

## Where the 16 to 21 mm come from: not found

Expectations and limits were written before each look.

| Tried | What it does along z | |
|---|---|---|
| Height of the path stretched by up to 4 % (real) | at most 1.6 mm; gravity unchanged | not it |
| Accelerometer scaled so that gravity is 9.81 (real) | 2 to 13 mm, the gap grows | not it |
| Gyro scaled by 1 % (real) | 1 to 4 mm, both recordings alike | not it |
| Every range 30 mm longer or shorter, path calculated again (real) | at most 3.6 mm | not it |
| Errors of the path that change slowly, as large as the real misfit (simulated) | spread 5 to 6 mm on UZH, 1 to 2 mm on LAB | perhaps a part, not all |

- **UZH is the weaker recording:** its misfit is larger, the quarters of it scatter by about 10 mm, and a window of 1 s instead of 0.5 s moves its places by 15 to 22 mm (LAB 6 to 8 mm). So something is not modelled there. What it is, is open.
- **Gravity:** the fits give 9.60 to 9.76. In the calmest second of each recording the accelerometers read 9.71 to 9.79. That decides nothing.
- **Not tested:** larger or combined faults of the IMUs, and a path that is wrong in another way.

## The next judge

Written on 25 December 2026, before any recording of the rig with its own LiDAR (an Ouster OS1) and IMU exists. The rule and the verdict above stay as they are.

**What the owner does differently: records step 3 twice instead of once, and touches nothing on the mounting in between.**
- No screw is loosened and no sensor is taken off. If one was, the two recordings are no pair.
- Each time as the guide asks: walls and corners around, back and forth about every axis, starting and stopping, half a minute or more. Better a full minute, and both about equally long.
- The second one starts at another spot in the room, facing another way. Then the same walls do not give the same error twice.

**What we do.** One program calculates both recordings with both ways. Only `odometry_map` differs, all else is as delivered. Every recording that was made is reported, also a refused one.

**What decides:** the distance between the two places of the LiDAR that the new way gives, each result having passed all its checks.

| | New way |
|---|---|
| **Yes** | Both pass, and the places agree within 5 mm |
| **No** | Both pass, and the places are more than 12 mm apart |
| **Open** | A recording is refused, or both pass and the places are 5 to 12 mm apart |

- **Yes** means the new way may be proposed as the usual one. If the old way also passes both and its places agree at least as well, the pair does not tell the ways apart, and the answer is open.
- **No** means it stays a choice, and the reason is looked for.
- **Open after a refusal:** record again. No check is loosened.
- **Open at 5 to 12 mm:** record a third time. Yes if then at least two of the three distances are within 5 mm and none is above 12 mm; no if one is above 12 mm; otherwise it stays open.
- **The old way** runs beside it and is reported in full. Apart from the case above it decides nothing.
- Also reported, without deciding: the angle and the time between the two results, the turning against the gyro, and the distance from what a tape measure says.

**Why there is a gap between yes and no.** *Calculated* afterwards from the simulated recordings of Part 1, each with each of the same LiDAR, 135 pairs:

| New way | Apart, middle (largest) | Both pass | Of these within 5 mm |
|---|---|---|---|
| Step 3 | 4.8 (11.5) mm | 64 pairs | 37 |
| Step 2, quick turning | 1.5 (3.5) mm | 135 pairs | 135 |

So with step 3 as it is, results that are all right (at most 6.4 mm off) miss the 5 mm in 27 of 64 pairs. A miss of 5 mm alone is therefore no proof against the new way; more than 12 mm never happened. The old way's pairs were 21 (56) mm apart in step 3, and none was within 5 mm.

**What a yes does not show.** An error that both recordings share stays hidden. In the simulation that part is about 1.5 mm; on the real rig it is not known.

### A second pair, with quick turning

Also written on 25 December 2026, before any recording of the rig with its OS1 exists. Quick turning is where the old way goes wrong, and the simulated pairs lie closer together there.

**What the owner does:** records twice more, two minutes each, in the same session and still without touching the mounting. The motion is that of step 2 in [collect.md](../../docs/guide/collect.md): circle for 10 s, tilt sideways with the push forward and back for 7 s, circle the other way round, tilt again, and so on. No board is needed; walls and corners around are. The second recording again starts at another spot, facing another way. So there are four recordings in all, about six minutes.

| | New way, quick turning |
|---|---|
| **Yes** | Both pass, and the places agree within 5 mm |
| **No** | Both pass, and the places are more than 12 mm apart. *Until 25 December 2026, 22:18: more than 5 mm* |
| **Open** | A recording is refused: record it again once. Refused again: it stays open, and the reason is looked for. *New:* both pass and the places are 5 to 12 mm apart: a third recording, counted as for step 3 |

**Changed on 25 December 2026, before any recording of the rig with its OS1 exists.** At first there was no gap between yes and no, because all 135 simulated pairs passed and were at most 3.5 mm apart. With the corrected code and new recordings 7 of 135 pairs of right results are more than 5 mm apart, at most 8.4 mm. A way that is right would have got a "no" in about 1 of 20 cases. The change makes the "no" looser; the "yes" stays as it was.

**The two pairs together:**
- **Yes** only if both pairs say yes, and the middle of the one pair is at most 12 mm from the middle of the other. *Calculated* from the simulation: 2.7 mm, at most 5.8 mm; with the old way 71 mm, at most 119 mm. This also shows an error that depends on how the rig is turned, which one pair alone cannot.
- **No** if one of the pairs says no.
- **Open** otherwise.
- The old way counts as above: if it passes all four and agrees at least as well, the answer is open.

**About the simulated numbers in this section:** those above were calculated with the code of commit d73ad90, which could hide its own failures. They are **old**. The code has been corrected and judged on new recordings ([RESULTS_LANDING.md](RESULTS_LANDING.md)); from those, seeds 311 to 320, *calculated* on 25 December 2026:

| New way | Old numbers | New numbers |
|---|---|---|
| Step 3: apart, middle (largest) | 4.8 (11.5) mm | 4.5 (8.8) mm |
| Step 3: both pass, of these within 5 mm | 64 pairs, 37 | 31 pairs, 14 |
| Quick turning: apart, middle (largest) | 1.5 (3.5) mm | 2.1 (8.4) mm |
| Quick turning: both pass, of these within 5 mm | 135 pairs, 135 | 135 pairs, **128** |
| Middle of the one pair to the middle of the other | 2.7, at most 5.8 mm | 2.7, at most 6.2 mm |

**One limit was changed for it,** the "no" of the quick pair (above); all others stay. In the 7 of 135 quick pairs that are more than 5 mm apart every result is right (at most 5.9 mm off). The new way did not get worse by the correction; these are other recordings.
