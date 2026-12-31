# ADR-0013: A checkerboard with two square sizes, and how it is stored

**Status:** Design accepted by the managing session, 2026-12-31, with four changes, which are in this text. Part 1 (all but the page's fields and the board's picture) was built the same evening, part 2 (those) after it.
**Why:** prints are often not the same scale both ways. The rig's checkerboard is 478 x 420 mm, not 480 x 420 ([measured](../evidence/checkerboard_measured_result.md)), and the program refuses to be told. This takes the board's fault out of fx against fy. It does **not** mend the focal length ([KI-63](../known-issues.md)).

## In short

- **Only a task or run with such a board gets a new version (v3).** All else is written as today, and 0.2.0~rc1 goes on reading it.
- **The workspace file does not change at all.** The page's board goes into a new record of its own beside it, `page_board.json`, which rc1 does not know and leaves alone (*tried*).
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
| Workspace (`workspace.json`) | v1, unchanged: `settings.collect.target` is null, as before a board is chosen | v1, unchanged |
| **New: the page's board** (`page_board.json`) | **`mscal.page_board.v1`**: `schema` and `target` | not written; removed if there |
| Export | v3 as now: the board is only provenance, no reader looks at it | v3 |

Datasets, validations, parameters and recordings hold no board description.

- **Read** in the store's `load_record`: task and run v1, v2, v3.
- **Version when saving: v3 only if the content holds a two-size board; otherwise exactly what today's program (29cfec7) writes for the same input.** So a v1 task that is saved again becomes v2, as today, and nothing else becomes v3. A task whose board becomes square again goes back to v2.
- A small function in `model` decides that (`store` may not know `targets`), for runs before the seal's checksum. Sealed runs are never written again.
- **The page's board is in two files, and both cannot be saved in one step.** To two sizes: first write `page_board.json`, then empty `collect.target`. Back to square: first fill `collect.target`, then remove the file. A crash in between leaves both, and the program asks (below), never neither.
- If `page_board.json` cannot be read, the page says so and asks for the board. It does not overwrite the file before that is answered.

## Room for the board's shape

Not built here. If a later version stores a bend (a few numbers, mm), it goes into the same board description, as one more named field, for the AprilGrid too. **No v4 is needed if v3 is strict from its first day: a reader of v3 refuses, with words, a board description holding a field it does not know.** So the first v3 program would refuse a bent board, not take it as flat. The same holds for `page_board.v1`. v1 and v2 stay as tolerant as they are, so a bend may only ever be written as v3.

## What rc1 does with it

*Tried* on a scratch copy of real records, task and run in use changed by hand to v3, with the command line of 2b8044b (store and record code identical to rc1's):

- **An unknown `page_board.json` beside `workspace.json`:** `status` (also `--verify`), `workflow`, the lists, `history`, `export` and `sensor add`, which saves the workspace, neither mention nor touch it.
- `status` and `workflow` say "written by a newer mscal ... Update mscal, or read this workspace with the version that wrote it". Running the task is refused. No record changed.
- **A v3 run cut off by a crash is closed as "aborted" with empty settings.** It had no result, and its task keeps the board. rc1 cannot be changed; the new program shall leave a cut-off run alone that is too new for it.

*Read in the code, not tried:*

- The page. No code of rc1 lists the workspace's own folder, only `runs`, `recordings` and the record folders in it. There is no clean-up and no check for unexpected files. Only `init` minds: it refuses a folder that is not empty, as with any file.
- Step 2 refuses with "missing input" when step 1 in use is v3.
- **The 30 mm path:** rc1's board fields put in 30 mm when `square_size_m` is missing. They see a board only from a task (v3 is not listed) or from `collect.target` (null), so never this one. But rc1 then asks for the board with its start values, 6 x 9 and 30 mm, and **OK stores them, even if only a topic was changed.**
- **So the new program does not trust that entry.** If it finds both boards, it names both, asks which one is on the rig, and collects nothing until that is answered.

## Going back to rc1 costs

- Results with the two-size board cannot be used there; the older step 1 result has to be adopted again. rc1 offers that. In the trial it was stopped by recordings my copy lacks, so a full trial belongs to part 1.
- The board has to be typed again, as a square one. rc1 does not say why it asks; the installation guide should.
- Back on the new version the records are all there, `page_board.json` too, and the page asks once which board counts.
- A two-size run that was cut off loses its settings in rc1 (above). This belongs in the installation guide's way back as well.

## Until the page can edit it (part 1 only; replaced by part 2 below)

- The page may hold such a board and collect with it. Counts and sizes are locked and say "two square sizes: 478.0 x 420.0 mm between the outermost inner corners; load a board file to change it". The kind of board stays free, because the rig uses the AprilGrid too.
- The fields hand the board back untouched. Without that they would add `square_size_m`.
- In place of the board's picture stand the same words, so no square board is drawn.

## Tests of part 1

1. **Without a two-size board, byte for byte what today's program writes:** compared with files a build of 29cfec7 wrote from the same inputs, for every kind of record that can be saved again, v1 and v2 inputs.
2. **No sealed run is ever written again:** checksum and time of the file stay the same through opening, status, validating, adopting and exporting, v1, v2 and v3.
3. Two sizes: Kalibr file, JSON, store and back; v3; back to square gives v2.
4. Each refusal above; an unknown field in a v3 board description and in `page_board.json`.
5. A drawn 478 x 420 board gives the right lens; read as 480 x 420, fx comes out about 0.4 % below fy.
6. The page's board: save and load; a stop between the two files, both ways; both boards there asks and collects nothing; `workspace.json` holds nothing new; the board fields change nothing.
7. A cut-off run that is too new is left alone.

By hand: 200117 with 478 x 420 against the research solve, limit written first; the way back on a full scratch workspace.

## Part 1 as built (2026-12-31)

Where it differs from the text above, or says more:

- The page's board and the order of the two files: `engine/page_board.hpp`. The question names both boards and has the buttons "The first" and "The second".
- A `page_board.json` that cannot be read: the page says why. The file is replaced by OK in the settings after that, and by nothing else.
- `squareSizeMeters` beside a spacing in a Kalibr file was read without a word until now. It is refused, also when the two agree.
- A record file that holds no JSON object stopped the program with an exception. It is now named as unreadable, for every kind of record.

**By hand, 200117 with 478 x 420: missed** (limit 0.3 px, written 21:07:04 before the run). The program gives 2413.8 / 2410.5, middle 917.0, 602.9, and
the research solve 2411.7 / 2408.4, middle 916.2, 599.6. Looked into afterwards: the program's own rule leaves out one more picture than in the
stored run (3464). With an outlier factor of 3.2 for 3 it stays in, and the program gives 2411.74 / 2408.44 and 916.15, 599.56, within 0.06 px of the
research solve. So the board is used as meant, and the difference is which pictures count.

**The control missed too:** 480 x 420 gives 2410.03 / 2416.53, and the result stored on the Jetson is 0.06 px away, for a limit of 0.01. The program of
29cfec7 gives the same digits as the new one on this PC, so it is not this change. The computer or the versions in between: not separated.

**By hand, the way back:** scratch workspaces with the real recording, the two-size result in use and `page_board.json`, and the command line of 2b8044b:

- It refused the new records with words, adopted the square result again and validated it. No existing record and no `page_board.json` changed.
- On a copy with a two-size run that was cut off, it closed that run as "aborted" with empty settings and without the name of its task, as in the trial above.
- The new program then read everything again and adopted the two-size result. It closes a cut-off two-size run of its own with its settings.

## Part 2 as built (2026-12-31)

No stored form changed.

- **Typing:** a square board looks as before, with one small button beside its size. It opens the two distances, "Along the 9 corners [mm]" and "Along the 8 corners [mm]".
- A distance that was typed or loaded stays when a count is corrected: it is what the ruler said. One that was not follows the square size.
- What was loaded and not touched is handed back to the last digit. Two equal sizes become one again by themselves; closing the second size does it too.
- **As many rows as columns:** said beside the fields. OK in the settings cannot be pressed, and the task page makes no task of it.
- **Drawn** in its real proportions, with the two distances as lines from the first inner corner to the last. The size of the whole print is not given, because nobody measured it.
- **Two boards stored:** both are shown as pictures, both measured between the corners, with a button under each. Neither is suggested.
- A test keeps `board_fields()` in `model` in step with what `targets::to_json` writes.
