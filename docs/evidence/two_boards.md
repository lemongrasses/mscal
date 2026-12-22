# Checkerboard and AprilGrid solved together, and how flat the boards are

2026-12-22. An experiment; **nothing in the program is changed, nothing was sealed or adopted**. *Measured* unless marked *calculated* or *assumed*.
Rig recordings of 2026-12-11: checkerboard 19:16 (9 x 8 corners, 60 mm), AprilGrid 19:24 (6 x 6 tags, 66 mm, separated corners).

## In short

1. **As flat boards the two contradict each other:** focal length 2420 px (checkerboard) against 2173 px (AprilGrid), 10 %.
2. **The AprilGrid is bent, its middle towards the camera.** Left and right edges lie about 7 mm behind the middle, top and bottom about 3 mm. With this shape
   its focal length is 2383 to 2401 px, depending on my choices. The fit started flat and did not use the numbers of the other study of the same evening (I knew them); both agree, over three days.
3. **The checkerboard: a twist of about 1 mm, probably real**, but no larger than what the control on EuRoC gets wrong (1 to 2.5 mm). It does not explain the last 1 % of the focal
   length: with it, 2420 becomes 2412 px (0.3 %). A hollow of 2 mm, which would, is not excluded.
4. **Solved together, both free to bend: 2404 px.** No proof that this is better than the 2424 px in use. Even bent, the boards do not fully agree alone.
5. **Keep the 2424 px in use.** Before a merged result is trusted: a flat AprilGrid, tilted more, and both boards agreeing alone.

## Is the solver right? Simulation

Known camera (2420 px), 50 checkerboard pictures and 14 to 18 of the AprilGrid, noise 0.3 and 0.6 px.

| Simulated AprilGrid | Alone, taken as flat | Alone, shape free | Shape found |
|---|---|---|---|
| Flat | 2421 px | 2419 px | 0.1 ± 0.1 mm |
| Middle 4 mm off the corners, corners 0.5 px inwards | **2502 px, 80 px wrong** | 2428 px | 3.7 to 3.8 mm, -0.51 px |
| Middle 6 mm off, corners 0.3 px inwards | **2520 px, 100 px wrong** | 2427 to 2428 px | 5.8 to 6.0 mm, -0.28 px |

**With as little tilt as the rig's AprilGrid had** (tilt spread 3.3 to 3.9°, the rig 3.4°; 50 pictures, noise 0.3 px, six random sets each):

| Simulated board | Taken as flat | Shape free | Shape and corner shift free | Shape found: edges / corners |
|---|---|---|---|---|
| Flat | 2413 to 2432 px | 2414 to 2429 px | 2414 to 2429 px | 0.0 to 0.1 / 0.0 to 0.2 mm |
| Corners 9 mm behind the middle, corner shift -0.36 px | **2097 to 2186 px** | 2403 to 2416 px | 2411 to 2433 px | 4.4 to 4.6 (true 4.5) / 8.9 to 9.1 (true 9.0) mm |
| its error on unused pictures | 0.65 to 0.68 px | 0.54 to 0.55 px | 0.42 px | |
| *The rig's AprilGrid, for comparison* | *2173 px, 0.78 px* | *2394 px, 0.55 px* | *2399 px, 0.43 px* | |

So little tilt does not make a flat board look bent, and a bend of this size gives just what the rig shows. The simulation has no blur and no lens the model cannot follow.

For flat boards with equal weights it gives OpenCV's result to all printed digits. The flat simulated checkerboard comes out as 0.0 mm.

## The pictures

**The boards never stood still:** the median movement is 8 px (checkerboard) and 10 px (AprilGrid) from picture to picture. Taken was the calmest picture of
each stretch, moving at most 5 px. Limits of 3 and 8 px give the same picture (last table).

| | Checkerboard | AprilGrid |
|---|---|---|
| Pictures used | 56 | 33 |
| Tilt to the optical axis: least / median / 90 % / most | 1 / 18 / 45 / 59° | 4 / 9 / 17 / 20° |
| More than 20° / 30° | 25 / 17 pictures | 1 / 0 pictures |
| Tilt spread, weakest direction (the run asks for 5°) | 18.4° | **3.4°** |
| Reaches from the middle (needed) | **867 px (945)** | 1040 px (995) |

Tilts are from the flat solve. The checkerboard alone would fail for reach, the AprilGrid alone for tilt; together they would pass both (*calculated*, not a run).

## Each board alone

"Range": how far the value moves when each fifth of the pictures is left out. Error on pictures the solve did not use, px.

| Board | Taken as | fx | Range | cx | cy | k1 | k2 | Error, all | Error, over 700 px out |
|---|---|---|---|---|---|---|---|---|---|
| Checkerboard | flat | 2419.9 | 7.9 | 943.8 | 599.3 | -0.082 | 0.25 | 0.63 | 0.88 |
| Checkerboard | shape free | 2412.4 | 4.6 | 937.6 | 610.3 | -0.080 | 0.24 | 0.52 | 0.58 |
| AprilGrid | flat | **2173.3** | 31.6 | 902.7 | 629.1 | -0.114 | 0.15 | 0.78 | 0.94 |
| AprilGrid | shape free | **2394.1** | 4.9 | 937.6 | 571.5 | -0.087 | 0.28 | 0.55 | 0.54 |
| AprilGrid | shape and corner shift free | **2399.3** | 5.8 | 937.6 | 573.3 | -0.086 | 0.29 | 0.43 | 0.59 |

**Do they agree?** Agree means: the difference is below the two ranges added.

| | fx | cx | cy |
|---|---|---|---|
| Both flat | -247 px (40): **no** | -41 (10): **no** | +30 (7): **no** |
| Both shapes and the corner shift free | -13 px (10): **just not** | 0 (8): yes | -37 (11): **no** |

The difference in cy looks larger than it is: a camera turned a little sees nearly the same. After the best rotation the two bent results are 3.9 px apart over the picture and
2.5 px in its middle; the two flat ones 73 and 44 px.

## The shapes, for the ruler

How far the board lies **behind the plane that touches its middle**, in mm. The first number is the result of the solve with shape and corner shift free, the
range covers all variants (order of the shape, movement limit, corners, together or alone, stretch of the sheet).

| Board, place | 12-11 | 12-16 |
|---|---|---|
| **AprilGrid**, left and right edge | **6.7** (6.4 to 7.4) | 6.4 (6.4 to 7.3) |
| AprilGrid, first and last row | **2.6** (2.5 to 3.8) | 2.5 (2.5 to 3.6) |
| AprilGrid, its four corners | **9.2** (8.9 to 10.3) | 8.9 (8.4 to 10.1) |
| **Checkerboard**, left and right | -0.6 (-0.9 to -0.4): hollow | |
| Checkerboard, first and last row | +0.4 (+0.1 to +0.4) | |
| Checkerboard, one diagonal / the other | +0.7 / -1.3: twisted | |

- **Which way:** "left and right" is along a row of tags, from tag 0 to tag 5; "first and last row" is from tag 0 to tag 30. If the ruler shows the 7 mm the other way round, that refutes it too.
- **AprilGrid: ruler along the row direction, across the middle of the board**, from the outer edge of the first tag to that of the last (496 mm). It rests on the middle. Hold it so that both ends have
  the **same** gap: about **7 mm at each end**. The other way, tag 0 towards tag 30: about 3 mm at each end. Do not press one end down: on a smooth bow the ruler rolls and the other end shows far more.
- **Refuted** if the gap in the row direction is under 5 mm at each end. A middle that is hollow would refute it entirely.
- **Checkerboard: ruler across the middle, along the long side, the short side and both diagonals.** Expected under 1.5 mm everywhere, most on the diagonals: one hollow by about 1.3 mm, the other
  high by about 0.7 mm. 2 mm or more would mean that this method misses it.
- Measure the boards **as they were held or mounted while recording**; lying on a table or leaning they can bend differently.

**Three days** (12-22 and one 12-16 row from `camera_imu_methods.md`, made with another solver): left/right 6.7 mm (12-11), 6.4 mm and 6.5 mm (12-16),
6.7 to 7.0 mm (12-22); top/bottom 2.6, 2.5 and 3.0, 2.0 to 2.3 mm. **They agree within 1 mm.** (12-16 is the same recording in both studies.) Focal length with the shape free: 2383 to 2401 px (12-11), 12-16 here 2365 to 2378
and there 2386 to 2403 px, and 2397 to 2400 px. A spread of 1.6 %, much of it on 12-16, whose boards were hardly tilted.

**How far a free shape can be trusted: EuRoC** (its boards are *assumed* flat; published focal length 458.7 px).

| EuRoC cam0 | fx flat → shape free | Shape found: sides / rows / worst diagonal | Error on unused pictures |
|---|---|---|---|
| AprilGrid, not separated | 461.9 → 463.8 | +0.3 / +1.0 / +1.6 mm | 0.58 → 0.59 px |
| AprilGrid, separated | 460.8 → 462.1 | +1.4 / +0.7 / +2.5 mm | 0.50 → 0.49 px |
| Checkerboard | 464.2 → 467.1 | +0.7 / +0.5 / +1.3 mm | 0.29 → 0.28 px |

So a board that is flat can come out 1 to 2.5 mm bent, with the focal length 0.3 to 0.6 % off, **away from** the published value. There the error on unused pictures hardly
falls (at most 5 %); on the rig's AprilGrid it falls from 0.78 to 0.55 px. The 7 mm are far outside this. The rig's checkerboard lies between: its 1.3 mm are inside, but its error falls by
17 % (outer area 34 %) and the twist repeats with every movement limit, so it is probably real.

## Solved together

Tied together: focal lengths, principal point, distortion. Free: each picture's pose, one shape per board, the AprilGrid's corner shift. Weights: each board's own
noise (equal weights change the focal length by less than 6 px).

| Form | fx | Range | cx | cy | Unused pictures: checkerboard all / outer | AprilGrid all / outer |
|---|---|---|---|---|---|---|
| Both flat: an average of the contradiction | 2401.6 | 5.7 | 943.6 | 607.5 | 0.65 / 0.92 | 0.88 / 1.02 |
| AprilGrid bent, checkerboard flat | 2413.4 | 7.0 | 942.8 | 582.7 | 0.64 / 0.96 | 0.43 / 0.59 |
| Both bent | 2404.5 | 3.0 | 940.4 | 591.0 | 0.54 / 0.62 | 0.44 / 0.60 |

*Both flat* looks harmless, 2402 px, only because the checkerboard's tilted pictures outweigh the AprilGrid. The contradiction is still inside.

**Every camera under one measure.** Camera fixed; both shapes and the poses fitted for it; pictures not used, px.

| Camera from | fx | Checkerboard all / outer | AprilGrid all / outer |
|---|---|---|---|
| Checkerboard alone, flat | 2419.9 | 0.52 / 0.62 | 0.50 / 0.70 |
| AprilGrid alone, flat | 2173.3 | **1.60 / 2.48** | 0.58 / 0.88 |
| AprilGrid alone, bent | 2399.3 | 0.57 / 0.84 | 0.43 / 0.59 |
| Both flat | 2388.9 | 0.56 / 0.66 | 0.54 / 0.83 |
| Both bent | 2404.4 | 0.54 / 0.63 | 0.44 / 0.60 |
| In use, 162 pictures of the checkerboard | 2423.7 | 0.54 / 0.51 * | 0.49 / 0.67 |

\* These pictures are from its own recording, so this is flattering. (*Both flat* uses slightly other weights here than above.)

- **The 2173 px are refuted** by the checkerboard: three times the error.
- Among the others no camera is best on both boards. Each board prefers its own by 0.05 to 0.1 px. The merged one lies between; that is what an average does.

## The corners are not the cause (KI-22)

Measured on the pictures: edges next to each tag corner (6426 and 8292 of them on the rig, 1764 on EuRoC).

| | Rig 12-11 | Rig 12-16 | EuRoC |
|---|---|---|---|
| Gap between tag and square | 0.7 px | 0.7 px | 0.5 px |
| **Blur** (sigma of an edge) | **1.8 px** | **1.95 px** | **0.7 px** |
| Side of a tag | 107 px | 97 px | 40 px |
| The refined corner follows its start, search window 2 px (today) | 67 % | 76 % | 3 % |
| window 3 px | 12 % | 13 % | 1 % |
| **window 4 px** | **0 %** | **0 %** | 0 % |

- **The earlier guess was half right.** The gaps are small on both; **the blur is the difference**. The window of 2 px is no larger than the blur.
- **A larger window makes the refinement work on the rig.** 4 px is enough for it to forget its start; 6 px gives the lower error on unused pictures (0.39 against 0.52 px on 12-11, 0.35 against 0.48 on
  12-16). It is a candidate, not a decision: EuRoC and TUM-VI have to be calculated with it first. On EuRoC only the following was tested, from corners that were refined already, and 8 px is
  too much for its tags of 40 px. `detectors.cpp` notes that refining after separation once made TUM-VI worse.
- **What a board could do:** in the simulation of KI-18 wider gaps let today's window work at the same blur. A gap of clearly more than the blur is needed: more than 2 px in the picture, about 1.5 mm at 1.5 m
  (*calculated*). **The distance helps** (below), but how far is far enough is
  not known: nothing was recorded beyond 2.2 m, where the blur is still about 2 px.
- **The blur falls with distance** (added later the same evening; edges at other places and more pictures, so the values are a little higher than above):

  | Recording | Nearest | Middle | Furthest | Change per metre |
  |---|---|---|---|---|
  | Checkerboard 12-11 | 2.49 px at 1.00 to 1.25 m | 2.34 px at 1.32 to 1.37 m | 1.96 px at 1.65 to 2.16 m | -0.83 ± 0.05 px |
  | AprilGrid 12-11 | 2.29 px at 1.14 to 1.32 m | 1.91 px at 1.39 to 1.46 m | 1.69 px at 1.55 to 1.78 m | -1.59 ± 0.16 px |
  | AprilGrid 12-16 | 2.29 px at 1.17 to 1.42 m | 2.00 px at 1.47 to 1.61 m | 1.77 px at 1.73 to 1.87 m | -1.26 ± 0.04 px |

  Movement and place in the picture are taken into account; the middle of the picture alone shows the same. Movement adds 0 to 0.3 px per 10 px from picture to picture. It fits a lens that is
  focused further away than the board; that was not measured separately.
- **With corners refined that way** (windows 4 and 6 px) the AprilGrid is still 2171 to 2178 px when flat, and bent by 6.7 / 2.9 mm with 2385 to 2391 px when free. The corner shift is gone (0.00 to 0.05 px;
  before -0.36 px; on 12-16 up to 0.13, before -0.44). So the corners explain the shift, not the focal length.

## Does it depend on my choices?

| Variant | Pictures C / A | AprilGrid fx flat → bent | Left/right, rows | Both bent |
|---|---|---|---|---|
| Movement up to 3 px | 18 / 13 | 2155 → 2383 | 6.5, 2.6 mm | 2399 px |
| **5 px** | 56 / 33 | 2173 → 2399 | 6.7, 2.6 mm | 2404 px |
| 8 px | 81 / 67 | 2153 → 2395 | 6.6, 2.5 mm | 2402 px |
| Half pixel of KI-18 taken out | 56 / 33 | 2173 → 2399 | 6.7, 2.6 mm | 2404 px |
| Shape of 4th order | 56 / 33 | 2173 → 2397 | 6.9, 3.3 mm | 2404 px |
| Sheet bends without stretching | 56 / 33 | 2173 → 2401 | 6.5, 2.6 mm | 2405 px |

## What it would take to trust a merged result

1. Both boards agree **alone**, in fx, cx and cy, within their ranges. Today they do not.
2. The ruler confirms the shapes. Better: an AprilGrid that is flat, glued on a stiff plate. Then no shape has to be solved.
3. The AprilGrid tilted as the checkerboard was: a good part of the pictures at 30 to 45°.
4. The lens untouched between the two recordings: *assumed* here, eight minutes apart.

**For the next recording** (corrected: the distance is an addition, not a replacement). The lens stays as it is. Stop at every position. For each board:

- at **1.5 m** 9 holds: straight, then tilted by about 35° to the left, right, up, down and along the four diagonals, spread over the middle and all four corners of the picture;
- at **2.5 m** the same 9, more if there is time. If time is short, the extra ones at 2.5 m go first; **the near tilted ones stay**. Tilt matters most: of the AprilGrid pictures
  of 12-11 one was over 20°, by 0.1°.

Why the near ones stay: a **simulation of the camera + IMU research session**, not made or checked here (branch `work/camimu-method`, commits 7447b09 and 749306a, not on main;
18 pictures, tilt 35°, the whole checkerboard in the picture; these numbers replace earlier ones of the same evening):

| | 1.5 m and 2.5 m | 2.5 m only |
|---|---|---|
| Noise of the focal length, AprilGrid / checkerboard | 0.10 / 0.13 % | 0.20 / 0.26 % |
| Focal length wrong by a bend of 2 mm, AprilGrid / checkerboard | 1.3 / 1.6 % | 2.0 / 2.5 % |

So 2.5 m only gives about twice the noise and 1.5 to 1.6 times the harm from a bend. A mix with most pictures at 2.5 m was not simulated. That the near pictures bring more than their 0.3 px of extra blur costs is that session's judgement, not measured.

## What a product feature would need

- A run that takes two recordings with two targets, and keeps corners and errors per board; a new version of the stored record.
- A check "the boards agree alone", required. Without it a contradiction passes unseen: *both flat* above has an error under 1 px and a small range.
- The free shape as a **warning** ("this board seems bent by 7 mm"), not as a correction: under about 3 mm it is not reliable. It needs only one board, so it is worth more than the merging.

## Limits

- One camera, one evening, two recordings. The AprilGrid pictures are overexposed.
- The boards' sizes were not measured. A size wrong everywhere alike does not change the camera; one wrong only across would.
- The tilt of every picture is kept with the measurements, not in this document.
- The folds are parts of the same recordings, so the ranges are too small. The error of a pose fitted to each picture hides part of a wrong focal length.
- The shape is taken as smooth and the same in all pictures.
