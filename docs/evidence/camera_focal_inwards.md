# Is the 2378 px of the calibration in use too low because corners are read inwards?

An experiment on the owner's two camera recordings of 2026-12-23 (real-hardware recordings, AprilGrid, read only): **170211**, from which the calibration in use was made (2377.6 px), and **165905** (no run of the owner). Nothing is adopted, nothing in the program changes. **The result does not pick a calibration.** It says whether 2378 px can be trusted; the owner's checkerboard recording is what confirms it.
Where it comes from: [the pieces of the board](camera_imu_pieces.md): the corners of each tag lie 0.5 to 0.7 px inwards on the camera + IMU recordings.

## Written before anything of it is run (19:34, 2026-12-23; asked for by the managing session)

**Known by then:** both recordings give 2380 px with the program as it is (cc513ba), 0.1 % apart. The checkerboard of 2026-12-11 gives 2424 (program) and 2420 px. In the study of the two boards the shift was taken away by a wider refinement and the focal length moved by under 10 px. On 170834 the board is most likely 1 to 3 mm out of flat after pressing; with the tag's size free that recording gave 2430 to 2466 px, from pictures with little tilt. **Not known:** the shift in these two recordings, their movement, and any focal length with the shift as an unknown.

### Test 1, no new unknown: still pictures against moving ones

- **Movement:** how far the corners move to the neighbouring picture (middle of all shared corners, the smaller of before and after). **Still:** up to 2 px. **Moving:** 6 px and more. If a recording has fewer than 40 still pictures of 12 tags or more, its stillest quarter is taken, and said so.
- **Like with like:** each still picture gets the moving one most alike in tilt, distance and place in the picture, each used once; pairs over 5 deg apart in tilt or 15 % in distance are dropped. Both sets are solved plainly. At least 30 pairs, else the test is "not possible".
- **"The still ones give another focal length":** the difference is at least 10 px and its 95 % range (pairs drawn again, 100 times) does not hold 0, with the same sign in both recordings.
- Also the inward shift by movement, in five groups. Expected: it grows with movement, but does not vanish at rest, as the lens seems focused further away than the board.

### Test 2: the control with simulated corners, before the real solve

The real poses of the pictures the program picked (170211: the owner's 49; 165905: its 70), a camera of 2400 px, noise as linked within a tag as measured, 20 draws each. Put in: a shift of 0, 0.35 and 0.7 px; each with a flat board and with one whose middle is 2 mm high.

| Solve | Unknowns besides camera and poses |
|---|---|
| M0 | none (as the program) |
| M1 | the inward shift |
| M2 | the inward shift and the board's bend, across and along |

**"Separable" for a solve:** in every case with a board it can describe (M1: flat; M2: both), the focal length is on average within 12 px of the truth, 95 % of the draws within 24 px (1 %), and the shift within 0.05 px on average. **If not, the real result of that solve is "not separable", whatever number comes out.** For M1 the error with the 2 mm board is given beside it: that is what a bend it does not know can do.

### Test 3: the real pictures, each recording alone

- First my solver's M0 against the program's result on the same pictures: within 5 px, or it stops there.
- "The same" between the two recordings: within 24 px. Spread: each fifth of the pictures left out in turn. One estimate per recording is all there is.

| If ... | then M1 (and M2) gives, on both recordings |
|---|---|
| the inward shift is the cause of 2378 against 2424 | 2401 px or more: at least half of the gap closed |
| it is not | under 2390 px |
| neither | 2390 to 2401, or the two differ: "in part, or open" |

**Expected:** by the study of the two boards, "it is not": M1 moves by under 10 px, to about 2385. By the camera + IMU recordings it would go up by 100 px and more, but there the board was hardly tilted. M2 goes to 2390 to 2410, from the rest of the bend. In test 1 no difference of 10 px. If M2 does what M1 does not, the bend is the likelier cause of the gap.

## Result 1: still pictures give the same focal length as moving ones

`e53_focal.py still`, plain solve, start from the adopted calibration. Pairs alike in tilt, distance and place.

| | 170211 | 165905 |
|---|---|---|
| Still pictures (up to 2 px) / pairs | 53 / 53 | 51 / 51 |
| fx still, moving | 2374, 2376 | 2383, 2381 |
| Difference, 95 % range | -1 px (-3 to +1) | +2 px (+1 to +4) |
| Inward shift by movement, five groups | 0.45, 0.45, 0.41, 0.44, 0.60 px | 0.39, 0.41, 0.46, 0.46, 0.64 px |

**No**, by the limits. The shift is 0.4 px at rest and grows only in the fastest fifth. So here it is mostly **not** a matter of moving. On the camera + IMU recordings it grew with the turning speed; in all, standing still will not remove it.

## Result 2: the control with simulated corners is passed

**M1 and M2 are "separable" on both recordings.** 20 draws for each case, true fx 2400 px:

| Solve | Flat board, shift 0 / 0.35 / 0.7 px | Middle 2 mm hollow | Middle 2 mm towards the camera, shift 0.35 (*added after, see below*) |
|---|---|---|---|
| M0 | 0 / -7 to -8 / -15 to -16 px | +39 to +64 px | -59 to -70 px |
| M1 | within 0.3 px on average, 2.5 px in 95 %; shift within 0.001 px | +53 to +64 px | -51 to -62 px |
| M2 | within 0.4 px on average, 2.8 px in 95 %; shift within 0.001 px | the same | the same |

- **Correction:** the plan says "middle 2 mm high"; what was simulated was a hollow middle, as the board's z axis points towards the camera. The other sign was run afterwards, before the real solve.
- With the tilts of these recordings an inward shift lowers the focal length by only about **22 px per px of shift**. A bend of 2 mm that is not known does several times that.
- The simulation knows no other error of the lens or the board, so it is kinder than the real pictures.

## Result 3: the real pictures

The program's own pictures (39 and 50; the plan said 49 and 70, which counts the ones it held back). One estimate per recording. My M0 gives the program's value within 0.8 px.

| | 170211 (the calibration in use) | 165905 | Error |
|---|---|---|---|
| M0, as the program | 2379.3 px (2376 to 2381) | 2381.1 (2379 to 2383) | 0.81 / 0.80 px |
| **M1, shift unknown** | **2388.2** (2385 to 2390), shift 0.43 px | **2391.8** (2389 to 2394), 0.47 px | 0.56 / 0.47 px |
| **M2, shift and bend** | **2390.4** (2388 to 2393), 0.43 px | **2400.3** (2398 to 2403), 0.47 px | 0.55 / 0.47 px |

In brackets: the range when each fifth of the pictures is left out. Bend found: middle 0.2 and 0.4 mm towards the camera across, 0.1 mm or less along.

- **By the limits: "in part, or open".** M1 is under 2390 px on one recording and between 2390 and 2401 on the other; M2 is between on both. In no case is half of the gap to 2424 px closed. The two recordings are "the same" (4 and 10 px apart, limit 24).
- **The inward shift is real and costs about 9 to 11 px** (0.4 %), as the simulation says it should for 0.45 px. The error falls by a third with that one unknown.
- **With the bend it is 11 to 19 px.** The board looks flat to within half a millimetre here; for how a free shape can be wrong see [two boards](two_boards.md).
- **24 to 36 px (1.0 to 1.5 %) to the checkerboard's 2424 px stay unexplained.** That one is from 2026-12-11, another day and another board.

## What this says about 2378 px

- **It is probably too low, by about 10 to 20 px.** 2388 to 2400 px fits these pictures better. This is a finding for the owner's checkerboard recording to confirm, not a calibration to use.
- It is near the 2389 px that the accelerometer found on the camera + IMU recordings ([variant 11](camera_imu_towards_cad.md)). The two are different recordings and different ways, but the same board, camera and corner search, so this is support and not proof.
- *Calculated, not run:* between +97 mm at 2378 px and +61 at 2424 px the camera's forward place moves by about 0.8 mm per px, so 2388 to 2400 px would mean about +80 to +89 mm. Variant 11 gave +87.

**My expectation** (M1 about 2385, M2 2390 to 2410, nothing in test 1) was right within a few px. The +106 and +293 px on whole boards of the camera + IMU recordings were, as said there, an effect of too little tilt.
