# Does step 2 settle the focal length better from two distances? The rule

*Simulation only. Written on 2026-12-25, 13:39, before the program for it was changed or run. Asked for by the managing session.*

## Why it could

If the focal length is wrong by a share, the distance along the view is wrong by the same share, and the camera's place takes all of it: distance / focal length, about 1 mm per px from 2.5 m ([derived and seen](rig_recordings_20261224.md)). From one distance, a wrong focal length and a wrong place look alike; only the push tells them apart. From two distances the same wrong focal length gives two different places. So half of the time from nearer and half from further away should tell them apart.

## What is compared

| | Movement |
|---|---|
| **One** | the guide's circle and roll with push, 120 s, all from 2.3 m |
| **Two** | the same, 60 s from 2.0 m, then 60 s from 2.8 m, the walk between them left out |
| *Guide, for information* | the same, all from 2.5 m |

- `e22_recipe.py`: corners made from the true movement, the rig's camera, lost pictures as in recording 3, the smooth error of 0.18 px that gives the rig's turning error, push of 10 cm to each side as in the guide.
- **Changed for this:** the board is cut by the picture's edge only, not at random in half of the pictures. From 2.0 m the circle of 6.5 deg cuts it now and then, and that is part of the price.
- The same 20 sessions (seeds) for each, so they are compared in pairs. The board's size is known.
- Two things each: (a) the true focal length given, (b) one that is 1 % too long given. The gyro attitude method finds the focal length by the accelerometer.

## What decides

**"Two distances are better" only if all hold:**
1. the focal length found lies nearer to the truth with Two in at least 15 of the 20 sessions (by chance that happens in 2 of 100 cases);
2. its typical error (RMS) with Two is at most 0.7 times that with One;
3. the lever arm with the focal length found is not worse with Two (RMS at most 1.05 times);
4. as many sessions as with One, or more, meet the checks for turning, correlation, scale and halves with the true focal length.

- 1 or 2 missed: **not shown to be better**, and the guide stays with one distance. 1 and 2 met but 3 or 4 missed: said as it is, no change of the guide proposed.
- If with One the focal length is found to better than 4 px already, there is little to gain, and that is said first.
- The check of the method: with (a) and (b) the focal length found must agree within 0.1 % in the middle of the sessions, for each movement. If not, nothing is decided.

**Beforehand I expect** Two to be better by about a third. The real recordings already changed their distance by 20 to 34 cm (standard deviation), and there the accelerometer gave the focal length to 5 to 7 px.

**What it cannot say:** whether the accelerometer's own scale is right, which goes into the focal length one to one; what blur and corners found too far inside do at two distances.

One session is timed first and reported before the rest is run. Not before the suite of KI-57.
