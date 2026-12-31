# ADR-0013: A checkerboard with two square sizes, and how it is stored

**Status:** Proposed, 2026-12-31. No code before the managing session's word.
**Why:** prints are often not the same scale both ways. The rig's checkerboard is 478 x 420 mm, not 480 x 420 ([measured](../evidence/checkerboard_measured_result.md)), and the program refuses to be told. This takes the board's fault out of fx against fy. It does **not** mend the focal length ([KI-63](../known-issues.md)).

## In short

- **Only a task or run with such a board gets a new version (v3).** All else is written as today, and 0.2.0~rc1 goes on reading it.
- **The workspace file stays v1;** the page's board goes into an entry of its own, which rc1 does not look at.
- **rc1 refuses a v3 record with words** and does not change it. One exception: a run that was cut off.

## Typed and stored

- **Typed:** the two sides between the outermost inner corners, named by the corners along them ("along the 9 corners: 478 mm"), not "long" and "short".
- **Stored:** `{"type": "checkerboard", "rows": 8, "cols": 9, "col_spacing_m": 0.05975, "row_spacing_m": 0.06}`, without `square_size_m`.
- **Kalibr's file:** `colSpacingMeters` is `col_spacing_m`, `rowSpacingMeters` is `row_spacing_m`.
- Equal sizes (within 1e-9 m) are always written the old way.
- **Refused:** both forms at once; one size alone; two sizes with as many rows as columns (the corner search cannot tell which way round such a board is). Not for `checkerboard_set`.

## Stored forms

| Form | With a two-size board | Without |
|---|---|---|
| Task (`settings.target`) | **`mscal.task.v3`** | v2, unchanged |
| Run (`settings.target`, `selection.resolved_target`) | **`mscal.run.v3`** | v2, unchanged |
| Workspace | v1: `settings.collect.target` is null, the board is in the new `settings.collect_board` | v1, unchanged |
| Export | v3 as now: the board is only provenance, no reader looks at it | v3 |

Datasets, validations, parameters and recordings hold no board description.

- **Read** in the store's `load_record`: task and run v1, v2, v3.
- **Version picked when saving,** by a small function in `model` that looks for the two sizes in those places (`store` may not know `targets`), and for runs before the seal's checksum. Today loading sets every record to the newest version; that has to go, or square ones would come out as v3.
- **Why not raise the workspace's version:** rc1 then refuses the whole workspace, with all its good results (*tried*), for one entry of the page. AGENTS.md asks for a new version when a form changes, so **this needs a yes or no.**

## What rc1 does with it

*Tried* on a scratch copy of real records, task and run in use changed by hand to v3, with the command line of 2b8044b (store and record code identical to rc1's):

- `status` and `workflow` say "written by a newer mscal ... Update mscal, or read this workspace with the version that wrote it". Running the task is refused. No record changed.
- **A v3 run cut off by a crash is closed as "aborted" with empty settings.** It had no result, and its task keeps the board. rc1 cannot be changed; the new program shall leave a cut-off run alone that is too new for it.

*Read in the code, not tried:*

- Step 2 refuses with "missing input" when step 1 in use is v3.
- **The 30 mm path:** rc1's board fields put in 30 mm when `square_size_m` is missing. They see a board only from a task (v3 is not listed) or from `collect.target` (null), so never this one. But rc1 then asks for the board with its start values, 6 x 9 and 30 mm, and **OK stores them, even if only a topic was changed.**
- **So the new program does not trust that entry.** If it finds both boards, it names both, asks which one is on the rig, and collects nothing until that is answered.

## Going back to rc1 costs

- Results with the two-size board cannot be used there; the older step 1 result has to be adopted again. rc1 offers that. In the trial it was stopped by pictures my copy lacks, so a full trial belongs to part 1.
- The board has to be typed again, as a square one. rc1 does not say why it asks; the installation guide should.
- Back on the new version the records are all there, and the page asks once which board counts.

## Until the page can edit it (part 2)

- The page may hold such a board and collect with it. Counts and sizes are locked and say "two square sizes: 478.0 x 420.0 mm between the outermost inner corners; load a board file to change it". The kind of board stays free, because the rig uses the AprilGrid too.
- The fields hand the board back untouched. Without that they would add `square_size_m`.
- In place of the board's picture stand the same words, so no square board is drawn.

## Tests of part 1

1. Square board: task, run and workspace byte for byte as before; v1 and v2 still read.
2. Two sizes: Kalibr file, JSON, store and back; v3; back to square gives v2.
3. Each refusal above.
4. A drawn 478 x 420 board gives the right lens; read as 480 x 420, fx comes out about 0.4 % below fy.
5. Page: save and load; both entries filled asks; the fields change nothing.
6. A cut-off run that is too new is left alone.

By hand: 200117 with 478 x 420 against the research solve, limit written first; the way back on a full scratch workspace.
