# How would a standing rig have to be recorded? (synthetic, informative only, no pass rule)

Written 2026-12-24, before it ran. Method: picture points (`surface.py`). Scene, limits and checks of PICTURE_POINTS.md, start 2° and 10 cm off, seeds 1 to 10. **An easy scene: the numbers say what is too little, not what is enough on a real rig.**

## (a) How many standing places?

- 5, 8, 10, 15, 20 places, 32 and 64 lines. A recording has 20 places, drawn like the five of before (up to 0.8 m to the side, 0.2 m up, 0.5 m ahead, turned up to 12° / 3° / 3°); the smaller numbers are its first ones. All pairs of views.
- Halves: the first half of the places against the second (5: 2 against 3). Refused beyond 0.3° or 5 cm, or when a half gives no answer.
- **Asked:** from how many places on do the halves accept a right result in at least 8 of 10 recordings, there and at every larger number?

## (b) Is turning on the spot enough when the LiDAR's own motion has errors?

- 10 places, 64 lines. Distances between the places × 0, 0.25, 1. Turns as above ("all axes"), and turns about the vertical axis only, as on a tripod with a pan head ("vertical only").
- The LiDAR's motion is registered as before; then every place gets an error of its own, random in direction, so that a pair of places is off by about the level:

| Level | Turn, shift between two places | Where it comes from |
|---|---|---|
| 0 | as registered | here about 0.01° / 0.2 cm |
| 1 | 0.02° / 0.5 cm | twice the worst usual here |
| 2 | 0.05° / 1 cm | between |
| 3 | 0.1° / 4 cm | KITTI 0035: registration against the car's own motion, median 0.10° / 4.1 cm |
| 4 | 0.2° / 8 cm | KITTI 0005: the same, 0.20° / 8.1 cm |

- Levels 3 and 4 hold the errors of the car's GPS/IMU unit too, so they are an upper end for the registration. The papers at hand give no usable number for it.
- **Reported:** right results of 10, median and largest error, and how many the halves refuse.
