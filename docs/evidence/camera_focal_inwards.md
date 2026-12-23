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
