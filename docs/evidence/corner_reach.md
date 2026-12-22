# How far the pictures reach: one hold of the board counts once (KI-15)

2026-12-22. Camera intrinsics, validator 1.3. Every number was measured on this PC: from stored results (only read) or by replaying
recordings. No hardware was used.

## The question

`radial_coverage` asks whether the pictures reach the outer part of the area of use, because beyond them the lens model is a guess. Up to
validator 1.2 it took the **second** furthest calibration picture plus one grid cell. It did not ask where the two came from: two pictures
0.1 s apart, of a board that was not moved, were enough. They see the same thing twice, with the same bend of the board, the same light and
the same error of the corner search. The second does not confirm the first.

## The rule now

- Two calibration pictures are **one hold** when their poses are alike (position, size and skew differ by 0.2 or less in sum, which is what
  the page calls "a picture like this one") **and** they were taken at most 2 s apart.
- The reach is the largest radius that two pictures reach which are not one hold. So one more picture never lowers it.
- Pictures without real times are all "at the same time": alike alone decides. Several boards in one picture are one picture, with the
  pose of the board that reaches furthest.
- The grid cell, the area of use, the limit and the class of the check are as before. `extrapolation_ratio` (advisory) uses the new reach.
- A validation records both: `supported_radius_px` (separate holds) and `supported_radius_any_two_px` (as 1.2 counted it).

The page, the check after Stop and the validator use one function (`reach_of`, `camera_model.cpp`).

## Which stored results it changes

The 145 results on this PC that passed validator 1.2, many of them repeats of the same recordings. Their stored calibration pictures were
measured again by the program's function. The old reach came out as recorded, within 0.05 px, for all 145.

| results | passed by 1.2 | reach far enough by 1.3 |
|---|---|---|
| EuRoC, benchmark | 28 | 28 |
| TUM-VI, benchmark | 33 | 33 |
| EuRoC `cam_april`, `cam_checkerboard`, comparison of 2026-12-22 | 50 | 50 |
| TUM-VI 1024, comparison of 2026-12-22 | 20 | 20 |
| rig recording of 2026-12-16, comparison of 2026-12-22 | 11 | 11 |
| synthetic | 1 | 1 |
| **rig recording of 2026-12-11, 162 pictures chosen by hand** | 2 | **0** |
| all | 145 | 143 |

The two are `run_01M9WDBR479B1TKFBTSYMX4CTY` and its variant with k3, `run_01M9YJ3X4WR08TTYWVRDEGC352`.

### The rig's intrinsics in use

`run_01M9WDBR479B1TKFBTSYMX4CTY` is the camera result in use on the owner's machine. What happens to it there:

- It **stays in use**. Its validation is sealed and is not touched, and what was calculated with it stays valid.
- The simple page says one quiet line under "Calibrated": it was checked by an older program, stays in use, and how to apply the newer checks.
- **Checked again, it fails.** Separate holds reach 908 px, plus one cell of 200 px = 1108 px; the area of use needs 1156 px. Its two
  furthest pictures (1000 and 981 px) are 0.1 s apart in one hold, and only they carried it (25 px to spare by the old rule, 47 px short by the new).
  Every other check still passes. A failed check does not take it out of use either.

This was tried in a copy of the workspace: failed as above, the old validation byte for byte the same, the result still in use with the note.
It does not say that the calibration is wrong. It says that its outermost part rests on one moment, and that nothing in the recording
confirms it. A recording that visits the corners more than once settles it.

## While collecting: two visits

The pictures the page takes are never "alike": it takes one only when its pose differs by more than 0.2 from every picture taken. So the
check alone would not stop ENOUGH on one visit to one corner, with three poses in a few seconds; this is read from the code. It is the reason
the page has a rule of its own: before it says ENOUGH, the pictures that reach far enough have to come from **two visits**, to one corner
or to two (`docs/adr/0008`). After Stop the check alone decides. The page asks for more than the check, never for less.

Recordings searched picture by picture as while collecting (the rig's AprilGrid ones every second picture), with and without the two visits:

| recording | first ENOUGH before | now | visits at that moment |
|---|---|---|---|
| EuRoC `cam_april`, camera 0 | 54.0 s | 54.0 s | 3 |
| EuRoC `cam_april`, camera 1 | 51.8 s | 51.8 s | 4 |
| EuRoC `cam_checkerboard`, camera 0 | 63.6 s | 63.6 s | 3 |
| EuRoC `cam_checkerboard`, camera 1 | 64.1 s | 64.1 s | 3 |
| rig 2026-12-11 19:16, checkerboard | never | never | |
| rig 2026-12-11 19:24, AprilGrid | never | never | |
| rig 2026-12-16, AprilGrid | never | never | |
| TUM-VI 512 px, cameras 1 to 5 | never | never | |

"Before" and "now" are judged in the same pass, over the same pictures. For `cam_april`, camera 0, a second pass gave 53.0 s for both, with
55 pictures taken instead of 56. The first ran on a busy PC (load 60 to 90), the second and six repeats, three of them on one shared core,
on a quieter one. Not explained. A guess: the decision how the board is printed runs beside the search, and lands on another picture when
the PC is busy. The other three gave the same twice.

No recording that reached ENOUGH before fails to now, and none is later. So on real recordings the two-visit rule has not yet decided anything; that
it does is shown by synthetic tests only (`CollectVerdictTest.OneVisitIsNotEnoughWhileCollecting`, `TheVisitsTheReachIsMadeOf`).

## Limits

- A hold is told by pose and time. The same pose 2 s later counts as a second look, and so does another tilt at once, though the board may
  bend in the same way in both.
- Holds are told pair by pair. Two far pictures that differ enough are two looks, also when a third one lies between them and is alike to
  both: a board moved slowly past 0.2 within 2 s counts twice. A stricter wording ("not in one hold with the very furthest") was tried first:
  it gives the same on all 145 results, but there a picture added between two far ones could lower the reach.
- The 2 s and the 0.2 are the page's own measures of "a new visit" and "a new picture". They were not fitted to accuracy.
