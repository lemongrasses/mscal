# Do step 1 and step 2 give what Kalibr gave on a camera + IMU recording? The result

Written 2027-01-01, 05:37. Rule: [kalibr_camera_imu_rule.md](kalibr_camera_imu_rule.md), committed 05:35:18 before anything was solved. *Reference-tool comparison*, dataset replay. Program 71f3914, default settings. Scripts: `research/own_calib/kalibr_imu.py`, `kalibr.py`.

## In short

- **Step 1: open, and close to Kalibr.** 440.0 against 436.2 px, 0.86 ± 0.77 % longer; fx / fy, the middle sideways and the distortion agree. Both lenses fit all pictures equally well. Step 1 itself does **not pass**: the tilt spread in the weakest direction is 4.87° where 5° is asked.
- **Step 2: both methods refuse the recording, and by the rule the result differs from Kalibr's.** Refused mainly for too little turning: two of the three axes are under the 0.2 rad/s asked (mandatory). Rotation (0.9°) and arm (11 to 29 mm) are **open**, the **time offset differs by 9 to 11 ms**.
- **On the time offset** (*seen afterwards*) the pictures' turning and the gyro fit the program's value better than Kalibr's.
- **So this neither confirms step 2 nor refutes it.** Nothing shows that a usable recording was thrown away: the default's halves disagree, and the two methods lie 17 to 20 mm apart. The recording is too short and turns too little to be a reference for rotation or arm.
- `board_shape` reads -0.2 ± 0.5 mm along the rows: by the rule not bent by 3 mm.

## a. Step 1

| | fx, fy | Mean | Middle | k1, k2 | p1, p2 |
|---|---|---|---|---|---|
| **Kalibr** | 436.82, 435.61 | **436.2** ± 2.4 | 316.6, 240.1 | 0.025, -0.016 | -0.0000, -0.0023 |
| **Program**, 44 pictures (6 of 50 left out) | 440.69, 439.24 | **440.0** | 316.6, 238.2 | 0.021, -0.007 | -0.0001, -0.0025 |
| **Research**, 545 of 575 pictures | 440.65, 439.21 | **439.9** ± 2.5 | 316.5, 238.3 | 0.021, -0.009 | -0.0002, -0.0023 |

| | Kalibr → program (**decides**) | Kalibr → research | Research → program |
|---|---|---|---|
| Focal length | +0.86 ± 0.77 %, open | +0.85 ± 0.77 %, open | +0.01 ± 0.53 %, open |
| fx / fy | +0.05 %, agrees | +0.05 %, agrees | 0.00 %, agrees |
| Middle, x | 0.0 ± 1.0 px, agrees | -0.1 ± 1.0 px, agrees | +0.1 ± 0.5 px, agrees |
| Middle, y | -1.9 ± 1.8 px, open | -1.7 ± 1.8 px, open | -0.1 ± 1.1 px, agrees |
| Distortion | 0.16 px, agrees | 0.14 px, agrees | 0.03 px, agrees |
| **Together** | **open** | **open** | **open** |

- The program lies 1.6 times Kalibr's own ± away. All pictures fit both lenses equally well (0.3145 and 0.3141 px).
- Twenty choices of 50 pictures give 436 to 444 px. So the recording fixes the focal length to about 0.5 % only. The check that failed does not measure that: it asks for tilt, and misses its limit by 0.13°.
- k3 free moves the focal length by 0.3 %.

- **The print** was decided as 2 bits and *not separated* (0.125 against 0.284 px). In [April 2026](kalibr_comparison_result.md) and on all five rig recordings it was *separated*.
- **The board:** the check gives -0.2 ± 0.5 mm along the rows and -0.3 ± 0.5 along the columns. Whether it is the rig's board is **open**: its mark, 2 mm narrower at tags 30 to 35, comes out as 0.3 ± 1.1 mm, and the print was decided differently.
  So nothing here says that one board bent over the years. The solve with the bend free, which the rule asked for beside it, moves the focal length by 0.4 %; no more was looked for.

## b. Step 2

Kalibr: arm 45.4, 0.2, 2.9 mm (the camera seen from the IMU, IMU axes), time -1.86 ms.

| Method, lens | Rotation from Kalibr's | Arm, mm | From Kalibr's | Time | From Kalibr's | |
|---|---|---|---|---|---|---|
| **Default, step 1's (decides)** | 0.88 ± 1.1°, open | 28, 13, 22 | 29 ± 65 mm, open | -12.7 ms | **-10.8 ± 3.7 ms, differs** | **differs** |
| Second, step 1's | 0.89°, open | 39, 8, 6 | 11 mm, open | -10.5 ms | -8.7 ms, differs | differs |
| Default, Kalibr's | 0.77°, open | 23, 14, 13 | 28 mm, open | -12.6 ms | -10.8 ms, differs | differs |
| Second, Kalibr's | 0.73°, open | 33, 9, 1 | 15 mm, open | -10.5 ms | -8.6 ms, differs | differs |

- The error is the same for all four: 1.1°, 65 mm, 3.7 ms. The 65 mm come from the second method's own figure times three.
- **The lens does not decide the outcome:** step 1's against Kalibr's, same method, moves the result by 0.2° and 8 to 10 mm. **The two methods lie further apart,** 0.7° and 17 to 20 mm with the same lens. So neither is good to 10 mm here.

**Which checks refuse it** (alike with both lenses):

| | Default | Second method |
|---|---|---|
| Turning about the weakest axis, 0.2 rad/s asked (mandatory); the other two are 0.13 and 0.22 | **0.076** | **0.076** |
| Halves apart: rotation, 1° | **1.5 / 1.4°** | 0.4° |
| Halves apart: arm, 20 mm | **37 / 32 mm** | 8 mm |
| Halves apart: time, 5 ms | 3.9 / 4.0 ms | **5.2 / 5.0 ms** (5.018) |
| Arm's own error, 5 mm (advisory) | **25 mm** | no limit |
| Correlation, 0.9 | 0.93 | 0.93 |
| Distance scale off by, 0.03 | 0.020 / 0.013 | 0.005 / 0.001 |
| Gravity off by, 0.1 m/s² | 0.04 / 0.03 | 0.009 / 0.001 |

- **Is the refusal right?** By the rule: "the refusal is right, or Kalibr is wrong". For the default method it is right on its own evidence: its halves disagree. For the second only the turning and, narrowly, the time stand against it.
  Whether its rotation and arm are good cannot be told here.
- The lens came from outside, since step 1 did not pass. So even without these the runs could only have been "inconclusive".

### The time offset, looked at afterwards

*Not in the rule.* From the board poses and the gyro alone, with other code but the same corner search. The program's default method measures the offset in much the same way, so this repeats its measurement and does not confirm it from another side. The accelerometer, which Kalibr also used, was not looked at.

| Pictures compared | Best offset | Misfit there | At Kalibr's -1.86 ms | Made up with Kalibr's offset |
|---|---|---|---|---|
| Neighbours | **-12.9 ms** | 0.089 rad/s | 0.104 | -1.86 ms |
| 3 apart | **-12.8 ms** | 0.038 | 0.048 | -1.87 ms |
| 6 apart | **-13.0 ms** | 0.023 | 0.030 | -1.97 ms |

- In four pieces of the recording: -12.9, -8.4, -14.9, -15.4 ms. None is near Kalibr's. With Kalibr's rotation held the answers are the same.
- **It moves by some ms within 19 s.** A drift of the stamps or too little turning, not known which. Program and Kalibr both take it as constant.
- In the bag the header stamps and the record times are identical, so it was probably written afterwards. How the two clocks were related is not known.
- Why Kalibr gives another value is not known. It was told a gyro noise of 0.05 rad/s per sample, and its own residual is a quarter of that, so it gave the gyro little weight. That is a possible reason, not tested.
- The sign is no explanation: with +1.86 ms the distance would be larger.

## c. The rig

- Here the distance scale agrees with the accelerometer within 2 % and the correlation is 0.93; on the rig on 12-24 the scale was off by 8.5 and 7.4 %, and the correlation 0.80 and 0.84.
- More does not show by itself. Camera, IMU, distance and motion all differ from the rig's.

## What it means

- **Kalibr's camera-to-IMU of this set should not be used as a reference for step 2:** its time offset does not fit the gyro of its own recording, and no error is stated. Its lens can.
- No default, limit or calibration changes. One recording is no ground for it.
- A real reference for step 2 needs a longer recording with turning about all three axes, solved by both tools. For Kalibr the IMU's real noise has to be known.

## Faults

- My error for the arm (65 mm) is so large that only a gross mistake could have shown. It was fixed before the run and stays.
- Kalibr's share of step 2's error is an assumption.
- The look at the time offset uses the same board poses as the program. An error of the poses that acts like a delay would hit both.
