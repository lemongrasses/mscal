# Trial: LiDAR + camera without a board (ADR-0010)

Research only, not part of the program. `scene.py` synthetic scene with a known answer, `nid.py` the cost and the search, `checks.py` the figures a run can give about itself and the 72 wrong
results put in, `series.py` how far off the start value may be, `points.py` the comparison below, `smoke.py` a short self-check.

**For [ADR-0011](../../docs/adr/0011-lidar-imu-camera-together.md):** `focal.py` looks for the camera's focal length together with the mounting (simulation S1). Its rule, closed before the run, is in `FOCAL.md`, the results in `RESULTS_FOCAL.md`: passed, synthetic only.

## Fewer points: the rule, written before it was measured (2026-12-23)

The search already starts on a coarse picture (blur 6, 2, then 0 px). New: at every stage at most N visible points **per place**, drawn evenly at random from the visible ones with a fixed seed; nothing else
about the cost changes. Coarse stages take fewer: N/4 at blur 6, N/2 at blur 2, N at blur 0.

Candidates N = 5000, 10000, 20000. **Chosen: the smallest N whose answer lies within 0.05° and 0.5 cm of the answer with all points** (a tenth and a twentieth of the limits for a right result) in every
case tried: scenes "easy" and "little alike", seeds 1 and 2, three places, start 2° and 10 cm off. The known answer plays no part in the choice. If none does, all points stay.

### Measured (synthetic, 2026-12-23 18:39 to 18:41): **all points stay**

Distance from the answer with all points. Three places, 53 to 69 s per fit with all points.

| Scene, seed | N = 20000 (11 to 16 s) | N = 10000 (4 to 7 s) | N = 5000 (2 to 3 s) |
|---|---|---|---|
| easy, 1 | 0.004° / 0.05 cm | 0.010° / 0.06 cm | 0.017° / 0.24 cm |
| easy, 2 | 0.004° / 0.16 cm | 0.008° / 0.13 cm | 0.015° / 0.31 cm |
| little alike, 1 | 0.030° / 0.10 cm | 0.046° / 0.23 cm | **0.104°** / 0.40 cm |
| little alike, 2 | **0.059°** / 0.46 cm | **0.102° / 0.70 cm** | **0.620° / 4.09 cm** |

Bold = outside 0.05° / 0.5 cm. No N passes in all four, so by the rule the series runs with all points (`most=None`). N = 20000 misses in one case by 0.009°; the rule is not changed for it.

The comparison was made before the scene got its Ouster rings (32, 64 or 128 lines, 1024 columns): it used 64 rings over 26.8° (+2 to -24.8°), 0.17° between columns and three scans per place. `points.py` and `smoke.py` keep
those spacings, but the rings now lie half above and half below, so they no longer give exactly these figures.

## The series of stage B, written before it ran (2026-12-23)

Synthetic, known answer, NID alone. All points, five standing places per recording, four different recordings (seeds 1 to 4) of every scene. Ouster-like rings: 1024 columns, vertical view 45° unless said.
"Alike" = share of the texture that LiDAR and camera see the same; the rest is the LiDAR's own.

| Scene | Lines | Alike | Scans per place | Start values |
|---|---|---|---|---|
| 32 lines / 64 lines / 128 lines | 32 / 64 / 128 | 0.5 | 1 | all eight sizes |
| 32 lines, moved up and down | 32 | 0.5 | 5, 3 cm apart, poses exact | all eight |
| 64 lines, 90 deg | 64, view 90° | 0.5 | 1 | all eight |
| 64 lines, easy / little alike | 64 | 0.7 / 0.3 | 1 | all eight |
| **To be refused:** one_plane, one_depth, far, no_texture | 64 | 0.5 | 1 | 2° and 10 cm only |

**1. Start values (`series.py`).** Sizes 1, 2, 5, 10° (turn only) and 5, 10, 20, 50 cm (shift only), 20 random directions each, five on each recording: 7 × 160 + 4 × 40 = 1280 fits. Beside them one fit per
scene and recording that starts at the known answer (44): 1324 together. Reported per scene and size:

- *right:* within 0.5° and 10 cm of the known answer (as in the note);
- *same answer:* within 0.1° and 2 cm of the fit that started at the known answer;
- median and largest error. **Reach** = the largest size up to which at least 19 of 20 are right at every size of that kind.

**2. Checks (`checks_run.py`).** All 11 scenes × 4 recordings = 44 runs, each started 2° and 10 cm off (both, random directions); two further places take no part in the fit. A run is **refused** when at least one of these holds:

| Check | Refused when |
|---|---|
| Halves (places 1-2 against 3-5) | they differ by more than 0.3° or 5 cm (section 7) |
| Four other start values, 2° and 10 cm around the answer | one of them ends more than 0.3° or 5 cm from the answer |
| Near and far (split at 10 m) | fewer than 2000 points on one side: the shift is "**not known**"; or they differ from the answer by more than 0.5° or 10 cm |
| Small changes on the two held-out places | reported, no limit yet |

These limits serve for this first look. The final ones are set after stage C and written into the note, as it says.

| Scene | Why it must be refused | Expected to see it |
|---|---|---|
| one_plane | one wall at 6 m: turn and shift cannot be told apart | near and far ("not known") |
| one_depth | many things, all at 6 m: the same | near and far ("not known") |
| far | nothing nearer than 35 m: the shift hardly moves the picture | near and far ("not known") |
| no_texture | near and far things, but all of one reflectance: nothing to compare | halves, or other start values |

A scene is refused as it must be only if **all four** recordings are refused. Which check did it is reported, also when it is not the expected one, and how large the true error was. The other seven scenes show the opposite:
runs that are right and are refused all the same. The method that follows picture points is not part of this yet.
