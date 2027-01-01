# The middle of the sweep is taken from the first scan alone (KI-67): the rule
Written 1 January 2027, before the program is changed. A miss stays a miss; no limit, default or check changes. `surroundings` only; it goes to `next` alone, without the series of round 2.

## The fault
Every pose is meant to lie in the middle of its sweep, where a wrong motion hardly moves it. The program takes that middle from the points of the first scan and uses it for all. A recording that begins in the middle of a sweep has a short first scan, and every pose is then put too early.

## The change
The middle is the median of the middles of up to nine scans, spread evenly from the first to the last. One short scan at either end, or a few with gaps, then change nothing. The time in `ScanPose::t` is still the one that the program uses. Not taken: a middle of its own for every scan. It would move with every gap in the points, and the curve through the poses needs all times beforehand.

## The lines
| | Line | Kind |
|---|---|---|
| **K1** | A new test: a recording whose first scan holds only the last 20 ms of its sweep, stamped with its own first point. Every pose lies within 0.5 ms of the middle of a whole sweep, and place, angles and time offset hold the limits that the test of a whole recording has. It fails before the change | synthetic |
| **K2** | Made-up recordings of `recording.py`, both turnings, 32 lines, seeds 381 and 382, first scan cut to its last 20 and its last 59 ms: with the change the result is within 1 mm, 0.02 deg and 0.2 ms of the one from the same recording uncut. Before the change: told | synthetic |
| **K3** | No harm: the same four recordings uncut, before and after: within 0.5 mm, 0.01 deg and 0.05 ms, and the same outcome | synthetic |
| **K4** | The usual way, `last_scans`: one of these recordings, before and after, the same path to the last digit | synthetic |
| **K5** | 162539 and 175947 whole, with the program of round 2 and this change put in: time offset at most 7 ms, and B1 to B4 of [JUDGE_ROUND_2.md](JUDGE_ROUND_2.md) hold, read with `judge_b.py` | real, known |

- K1 to K4 decide whether it lands. K5 decides whether KI-67 is closed: `next`'s own program cannot follow such drives (KI-65), so it is asked of the other one. It says nothing about round 2, which stays missed, or about a later judge: both recordings are known.
- Looked at before this was written: 162539 without its first scan, with the program of round 2, 3.7 ms instead of 28.4. So K5 is expected to hold there; 175947 was not tried.

**Addition, before the change and before any run:** in K1 the time of a pose is counted from the stamp of its own scan, half a sweep. The short first scan has a later stamp, so its own pose lies 40 ms after the middle of its points. That holds for this one scan only and is accepted.
