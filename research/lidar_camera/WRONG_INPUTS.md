# Stage B, second list: wrong inputs, and wrong results put in

Written 2026-12-23, before any of it ran. It adds to the list in README.md, whose files stay as they were when the first series started. Synthetic, NID alone, all points, five places, seeds 1 to 4 of "64 lines"; the wrong inputs also of "32 lines".
Limits are those of README.md (first look only): halves and other starts 0.3° / 5 cm, near and far 0.5° / 10 cm or "not known". A result is **wrong** beyond 0.5° or 10 cm.

## 3. Wrong inputs (`wrong_inputs.py`)

15 runs per recording, 120 together. The pictures and clouds are right, only what the fit is told is wrong. Start value 2° and 10 cm off, as in `checks_run.py`.

| Input | Values | Recording |
|---|---|---|
| Focal length | +1 %, −1 % | standing |
| Picture centre | x +10, −10 px; y +10, −10 px | standing |
| Time offset LiDAR to camera | +10, −10, +30, −30 ms | moving at 1 m/s forward and turning 20°/s: once **all to the left**, once **left and right in turn** |
| None (control) | 0 | moving, left and right in turn |

- Standing still, a time offset changes nothing, by construction. This is why it is tried moving.
- The scan is taken as one moment (untwisted without error); only its moment is wrong. *Calculated:* 30 ms at 20°/s is 0.6°, and 3 cm at 1 m/s.
- One more check on the moving, left-and-right recordings: **left turns against right turns** (places 1, 3, 5 against 2, 4), refused beyond 0.3° / 5 cm.
- Reported per input: the error, which checks refuse it, and how many are wrong **and** pass. The focal length and the centre are expected to pass some checks, because every part of the recording shares them (section 6 of the note).

## 4. The 72 wrong results put in (`put_in_run.py`)

4 recordings × 73 = 292 entries. Only "64 lines", because of the time it takes (decided from durations, no figure seen). Per recording: the run finds its own answer; then each of the 72 of the note's section 7 takes the answer's place. The checks work as in a real run that had ended there: other starts and near/far begin **at the put-in result**; each half and each other start
is compared **with the put-in result**. Entry 0 is the run's own answer under the same rule. If entry 0 is refused, nothing is counted for that recording. A put-in result within 0.5° and 10 cm of the known answer is taken out, and how many is reported.

Reported per recording: how many of the 72 and of the 36 pairs pass, and which check refuses which group. The note's limits (3 of 72, 1 of 36) stand beside it for comparison; they are judged on the drives, not here.
