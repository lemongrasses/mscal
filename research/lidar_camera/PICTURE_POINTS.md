# Stage C, run c: picture points held to the LiDAR's surfaces

Written 2026-12-24, before any run listed here. The method is `surface.py`. While it was written it ran on one synthetic recording (seed 11), standing and moving, which goes into no table; its settings were not changed after that. It had not run on any KITTI drive.

## What it does and what it needs from a recording

A point seen in one picture is put on the surface that the scan of the same moment measured there. The LiDAR's own motion (scan registered to scan) carries it to another view, and there it is compared with where the picture shows it. No intensity is used.

- **It needs the sensors at different places.** One place, or turning on the spot, says little about the shift. Whether they are moving **while** the data is taken does not matter: standing at several places will do, if the pictures see the same things.
- It needs texture in the pictures, flat pieces of surface (walls, floor, boxes) at more than one distance, and scans that can be registered to each other.
- **How far apart the places must be is measured in part 1.** If it passes only when moving, or only from some distance on, the result says so.
- It uses the picture centre like NID does, so it is not expected to notice a wrong one.

## Part 1: synthetic, seeds 1 to 4, half of the texture alike

"Places" = the five standing places of the earlier runs (up to 0.8 m to the side, 0.2 m up, 0.5 m ahead, turned up to 12°), all ten pairs. "Moving" = nine views on a way of 1.76 m, turning up to 6° left and right, pairs 2, 4 and 8 views apart.
The registration begins 0.6° and 5 cm (one sigma, per axis) off the known motion.

| Recording | Scenes |
|---|---|
| Places | 32, 64, 128 lines; 64 lines with 90° view |
| Moving | 32, 64 lines |
| Places, 64 lines, **the distances between them multiplied by 0, 0.1, 0.25, 0.5** (turns kept) | how much movement it needs; 0 = turning on the spot |
| Must be refused, places | one_plane, one_depth, far, no_texture |

14 scenes × 4 recordings = 56 runs. Each: a fit from 2° and 10 cm off (the start of `checks_run.py`), five from 5° and 20 cm off, and the checks:

- **halves:** places 1-2 against 3-5; moving: views 1-4 against 5-9. More than 0.3° or 5 cm: refused.
- **four other starts,** 2° and 10 cm around the answer. One ends more than 0.3° or 5 cm away: refused.
- **near and far:** fewer than 200 of the points used are nearer than 10 m, or fewer than 200 farther: "not known", refused.
- **too little:** a fit with fewer than 30 points gives no answer: refused.

Right = within 0.5° and 10 cm. A scene that must be refused counts as refused only if all four recordings are.

## Part 2: KITTI 0005 and 0035, the same fits as run b

Public data against KITTI's reference, building only. The reading of a drive, the scans, the starts, the limits and what counts are those of STAGE_C.md. **The rule:** "The held-out drives are touched only if at least one method is within 0.5 deg and 10 cm of KITTI's reference for the whole drive on BOTH 0005 and 0035.
Otherwise stage C stops there and comes back to the managing session." For this method it is judged on the whole drive, left camera, started 2° and 10 cm off.

- A single scan is not enough here: every scan of run b's lists is paired with the scans 2, 5 and 10 later (about 0.2, 0.5 and 1 s; at 4.5 m/s 0.9, 2.3 and 4.6 m). Pairs beyond the end of the drive are left out.
- The motion between scans is found by registration, started from the car's own speed and turn rate. People and cars that move are not removed; the pictures' common motion and the weights must cope.
- 33 fits per drive as in run b (whole left and right, halves, 20 stretches, 5 far starts, "late", "not untwisted", left against right turns), and one more control: **"car's motion"**, the motion between scans from the GPS/IMU unit alone, without registration.
- For the whole drive, left camera, also the four other starts and the near and far count of part 1. Together with the halves and the left against right turns they say whether a run would have noticed a wrong result.
- Whether untwisting or the car's motion could explain a miss is said with the result. **A pass here is a pass while driving;** for the standing rig only part 1 speaks, and that is synthetic.
