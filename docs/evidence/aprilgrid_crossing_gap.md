# The crossing with a gap: second try for AprilGrid corners

Research only, no code of the program. The first form [failed its test](aprilgrid_corner_proposal.md): where the small square does not touch the tag, the crossing lies in the middle of the gap. Asked for by the managing session on 2026-12-23. **Plan and limits, written 20:17 before anything of it is run; the simulated test comes before any real picture.**

**T2b FAILED (21:08, 2026-12-23): two of its four limits are missed. No gap was estimated on a real picture. The result stands at the end.**

## The idea

The crossing is fitted as before. Its place is the middle between the tag's corner and the small square's, so it lies **half the gap outwards of the tag's corner along both sides**. White bleeding moves both black corners apart alike and leaves the middle where it is.

The distance from tag to tag is known from the board's file. So the crossings themselves show the gap: across a tag they are *tag + gap* apart, across the space between two tags *space - gap*. One number *g* in mm, the same for the whole board, is fitted so that all crossings of a picture lie on the board; the run takes the middle value of its pictures. The corner that is handed on is the crossing moved inwards by g/2.

- **No distance range and no tilt is needed**, and the focal length hardly enters, as it is a ratio within one picture. That is the difference to B.
- If the tags are printed a little too small or large, g takes that up, too. That does no harm: what counts is where the crossings lie on the board.
- **So "one picture cannot tell a gap from bleeding" should not matter for the corners.** Whether a *whole run* can tell them apart is tested beside it, with today's corners: their distance from the crossing is half the gap (grows with the tag) plus the bleeding (fixed in px). A straight line over the tag's size gives both.

**The plain alternative:** the board's file states the gap, measured once with a loupe or from a close photo.

## When it cannot decide

Whole run back to today's `edges`, said in the record and the CLI; never a mix within a run. It cannot decide if: fewer than 10 pictures with at least 4 tags; tags under 40 px in the middle or under 80 % of the corners fitted (as before); g from the first and the second half of the pictures differ by more than what 0.1 px is in the middle picture; or g is under -0.1 px or over a quarter of the space between the tags.

## T2b, the simulated test

- **New pictures**, other values and seeds than T2: tag sides 45, 55, 75, 90, 130 px; blur 0.6, 1.0, 1.5, 2.0, 2.4 px; gaps 0, 0.5, 1, 1.5, 2, 3 px; bleeding 0, 0.5, 1 px; facing and tilted by 40 deg both ways. A "run" is the 12 pictures of one side, blur, gap and bleeding (4 facing, 8 tilted). g comes from the run, never from the truth.
- **And runs of mixed distance:** 24 pictures, sides 45 to 130 px, the gap fixed in *mm* at 0, 1 and 2 px for a side of 80 px, bleeding 0, 0.5 and 1 px, blur 0.6, 1.5 and 2.4 px.

| Limit | |
|---|---|
| **1. As T2, not loosened** | in no kind judged is the RMS worse than today by more than 0.02 px, both searches |
| **2. As T2** | over all judged kinds of blur 2.0, and of 2.4 px, at most half of today's RMS |
| **3. The unknown against the stated gap** | in every run that decides: the corner's place with the g found and with the true g differ by at most 0.05 px |
| **4. Falling back** | no run is used whose g is wrong by more than that; how many fall back is given. If more than a quarter of the runs with sides of 55 px and more fall back, the method is of no use and has failed as well |
| Shown, no limit for the method | mixed runs: gap and bleeding found apart, against the truth. "A run can tell them apart" if both are within 0.2 px at a side of 80 px in all runs |

A miss of 1 to 4 is a failure and is reported as one; then no real picture is looked at.

**After a pass only:** the real pictures, with the limits T4 and T5 of the proposal. The numbers on them that are known already (crossings plus a shift as unknown: 0.223 and 0.207 px, 2382 and 2390 px) come from nearly the same calculation, so they are no blind test; g is then the news: whether it is the same in mm on all recordings, and what the owner's photo shows.

**Expected:** 1 is met but for a few kinds with sharp pictures, where today's outline is at 0.05 px already; I am not sure of it. 2 and 3 are met. A gap of 3 px with little blur may fall back, as the picture is no crossing any more. A mixed run can tell gap from bleeding.

## Addition (20:27, 2026-12-23): the print, by the owner's photos, before anything of this plan is run

The owner sent three close photos of the rig's AprilGrid. The managing session looked at them and measured at seven junctions: **the small squares touch the tags at their corners, there is no white gap to be seen.** It holds a number for the gap with its uncertainty (of the order of 0.1 mm), written down at 20:22. This session has **not** been given the number or the photos. That there is no visible gap, it knows; so what follows is blind for the number only. Known, too: the guess after T2 of about 0.2 mm, from the 0.13 px left on two recordings.

**The order:**
1. The simulated test T2b with its limits.
2. Only if it passes: g on the real recordings, with its uncertainty, committed.
3. Then the managing session sends its number and the photos, and the two are compared.

**The estimate that will be committed:** g in mm for each of 170211, 165905 (the pictures of the program's solve), 170834 and 174713 (300 whole boards each, evenly over the recording); the value is the mean of the four, the uncertainty (one sigma) the larger of their scatter and the largest difference between the halves of a recording, divided by 2. The tag's size and spacing are the file's (66 mm, 0.30303).
**"The two agree"** if they differ by at most twice the root of the summed squares of both uncertainties, **and** by at most 0.3 mm. **"The same on all recordings"** if the largest and the smallest of the four are at most 0.15 mm apart.
**What it can and cannot settle:** at the usual distances 0.1 mm is about 0.13 px. So the photos cannot confirm or refute an effect of 0.13 px; they can only exclude gaps of the size that failed T2 (1 to 2 px, 0.7 to 1.5 mm). And g also takes up a tag printed a little too large or small, so a g that differs from the photo's gap may be that.

## T2b: FAILED (21:08, 2026-12-23; simulation, 6048 pictures, 477 runs, `draw_corners.cpp` and `e58_gap_test.py`)

| Limit | Not separated | Separated (as the rig) | |
|---|---|---|---|
| Kinds judged | 189 of 450 | 199 of 450 | |
| **1.** Worse than today by over 0.02 px: none | 0 | 0 | met |
| **2.** Blur 2.0 px: at most half of today's RMS | 0.956 to 0.056 px | 0.839 to 0.048 px | met |
| **2.** Blur 2.4 px, the same | 0.890 to 0.063 px | 0.847 to 0.059 px | met |
| **3.** Corner's place by the gap found against the true gap: at most 0.05 px in every run | over it in **85 of 189**; middle 0.042, largest 0.188 px | over it in **93 of 199**; middle 0.044, largest 0.171 px | **missed** |
| **4.** Back to `edges`, sides of 55 px and more: at most a quarter | **168 of 353 (48 %)** | **126 of 324 (39 %)** | **missed** |

The other 261 and 251 kinds fell back to `edges` or had hardly a board found; they are not in limits 1 to 3.

**As decided before, nothing is estimated on the rig's recordings, and no number for the gap is given.** The managing session's number and the owner's photos were not asked for.

- **What it does well, where it decides:** no kind is worse than today, and the corner error is 14 to 28 times smaller by blur. T2's fault, the middle of the gap taken for the corner, is gone.
- **Limit 3:** the gap comes out too large where the white bleeds. In the mixed runs at 80 px, for example (separated, blur 1.5 px): true gap 1, bleeding 0, 0.5: 1.04, 1.20; true gap 0, bleeding 0, 0.5, 1: 0.00, 0.06, 0.14. So the plan's "bleeding cancels" holds only roughly.
- **Limit 4:** most of what falls back does so because too few pictures of the run gave a gap (194 and 136 kinds). The fallbacks in the mixed runs are mostly those with a gap **and** bleeding, where the two black corners are far apart.
- Expected had been: 1 met but for a few kinds (it is met in all), 2 and 3 met (3 is not). "A mixed run can tell gap from bleeding" is **not** shown either: by today's corners against the crossings the gap is off by up to 0.8 px at 80 px (separated; 2.5 not separated) where a value came out, and some runs gave none.

**What stays (a proposal, nothing is started):** the limits are not moved after the fact, although an error of 0.17 px is small beside today's 0.8. A third try would need another way to handle bleeding, its own plan and new pictures. For the rig's board, whose small squares touch the tags by the owner's photos, the kinds with gap 0 are the ones that matter; to use a crossing only where a board is *stated* to have no gap would be a different, simpler proposal with a test of its own. That is for the managing session to weigh, not concluded here.
