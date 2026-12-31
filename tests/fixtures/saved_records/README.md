# Records as an older program writes them

`in/`: one record of each kind and of each version that is read, by hand. `expected/`: what the program at 29cfec7 (before a board could have two
square sizes, ADR-0013) wrote when it read and saved each of them. Made on 2026-12-31 at 20:57:02 by `SavedRecords` in
`tests/unit/test_saved_records.cpp` with `MSCAL_WRITE_SAVED_RECORDS=<folder>`, built from 7934cab with only that test added: its program code is that
of 29cfec7, the commits between are documents. **Do not make them again with a newer program:** the test says that nothing changed.

Files a test compares with must be seen in `git ls-tree`, not only on disk: this folder was first called `out/`, which `.gitignore` hides.
