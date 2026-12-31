# ADR-0013: A checkerboard with two square sizes, and how it is stored

**Status:** Proposed, 2026-12-31, 18:28. To be built after the managing session's word. No code yet.
**Why:** a print is often not the same scale both ways. The rig's checkerboard is 478 x 420 mm instead of 480 x 420 ([measured](../evidence/checkerboard_measured_result.md)), and the program refuses to be told. This takes the board's own fault out of fx against fy. It does **not** mend the focal length ([KI-63](../known-issues.md)).

## In short

- **Only a task or run with such a board gets a new version (v3).** Everything else is written as today, so 0.2.0~rc1 goes on reading it.
- **The workspace file stays v1.** The page's board goes into a place of its own that rc1 does not look at. rc1 then asks which board, as on the first day.
- **rc1 refuses a v3 record with words** and leaves it alone (*tried*, below). One exception, a run that was cut off.

## What is typed, what is stored

| | |
|---|---|
| Typed | The two sides between the outermost inner corners, named by the corners along them ("along the 9 corners: 478 mm", "along the 8: 420 mm"), not "long" and "short" |
| Stored | `{"type": "checkerboard", "rows": 8, "cols": 9, "col_spacing_m": 0.05975, "row_spacing_m": 0.06}`: the distance from column to column and from row to row. **No** `square_size_m` |
| Kalibr's file | `colSpacingMeters` is `col_spacing_m`, `rowSpacingMeters` is `row_spacing_m`. No own fields |

- Equal sizes (within 1e-9 m) are always written the old way, with `square_size_m`.
- Both forms in one description: refused. So is only one of the two sizes.
- **As many rows as columns with two sizes: refused.** The corner search cannot tell which way round such a board is, and would mix the sizes up without a word.
- Not for `checkerboard_set` (several boards).

## Stored forms

| Form | Now | With a two-size board | Without |
|---|---|---|---|
| Task (`settings.target`) | `mscal.task.v2` | **v3** | v2, unchanged |
| Run (`settings.target`, `selection.resolved_target`) | `mscal.run.v2` | **v3** | v2, unchanged |
| Workspace (the page's board) | `mscal.workspace.v1` | v1; `settings.collect.target` is null, the board is in `settings.collect_board` | v1, unchanged |
| Export | `calibration_export.v3` | v3: the board is only in the provenance, and no reader looks at it | v3 |
| Dataset, validation, parameters, recordings | | hold no board description | |

- **Reading:** in `load_record` of the store, as today: task and run v1, v2 and now v3. Sealed runs are never written again.
- **Writing:** the store picks the version from the content when it saves. A task that goes back to a square board is written as v2 again.
- **The page's board:** if `collect.target` is filled, it counts. The new program always empties it when it writes `collect_board`, so a filled one was typed later, in an older program.

**Why not raise the workspace's version:** rc1 then refuses to open the whole workspace, with all its good results (*tried*), for one entry of the page.
AGENTS.md asks for a new version when a form changes. Here the workspace gets a new optional entry, and nothing in it changes its meaning. **This is the one point where I bend the rule; please say yes or no to it.**

## What rc1 does with it

Tried on a scratch copy of real records with the task and the run in use changed by hand to v3. Program: a build of 2b8044b, whose store and record code is identical to rc1's. Its command line only.

| Case | What it does |
|---|---|
| `status`, `workflow` | "has schema 'mscal.run.v3': it was written by a newer mscal ... Update mscal, or read this workspace with the version that wrote it". The step is "Outdated — records unreadable" |
| `run` of a v3 task | Refused: "no task matches" |
| Step 2 on a v3 step 1 | Refused as "missing input" (*read in the code, not reached in the trial*) |
| Records afterwards | None changed (checksums) |
| **A v3 run cut off in the middle** (crash, power) | **Not good:** it is closed as "aborted" with empty settings. It had no result, and its task keeps the board. rc1 cannot be changed any more; the new program shall leave a cut-off run alone if it is too new for it |

**The 30 mm trap:** rc1's board fields put in 30 mm when `square_size_m` is missing. They get to see a board only from a task (v3, not in the list) or from `collect.target` (null). So they never get this one. What is left: rc1 asks for the board with its start values, 6 x 9 and 30 mm, as in a new workspace (*read in the code, not tried*). rc1 gives no reason for asking; the installation guide should.

## Going back to rc1 costs

- Results with the two-size board cannot be used there. The older step 1 result has to be adopted again. (In the trial rc1 offered that. It was then stopped by pictures and recordings my copy does not hold, so it is not tried to the end.)
- The board has to be typed again, as a square one.
- Back on the new version all is there again, except that the page then shows the board typed in rc1.

## Until the page can edit it (part 2)

The page may hold such a board and collect with it. The board fields are greyed out and say "two square sizes: 478.0 x 420.0 mm between the outermost inner corners; load another board file to change it". They hand the board back untouched. The board's picture gives way to the same words, so that no square board is drawn.

## Tests of part 1

1. Square board: task, run and workspace come out byte for byte as before; v1 and v2 are read.
2. Two sizes: Kalibr file to JSON to store and back; task and run are v3; back to square gives v2.
3. Refused: both forms, one size, rows = columns, a size of 0.
4. A drawn 478 x 420 board gives the right lens; the same pictures with 480 x 420 give fx below fy by about 0.4 %.
5. The page's board survives save and load, and an older program's `collect.target` wins.
6. The board fields return a two-size board unchanged; a cut-off run of a newer version is left alone.

By hand: 200117 with 478 x 420 against the research solve, limit written down first.
