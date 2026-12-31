# Records as an older program writes them

`in/`: one record of each kind and of each version that is read, by hand. `out/`: what the program at 29cfec7 (before a board could have two square
sizes, ADR-0013) wrote when it read and saved each of them; made by `SavedRecords` in `tests/unit/test_saved_records.cpp` with
`MSCAL_WRITE_SAVED_RECORDS=<folder>`, built from that commit. **Do not make them again with a newer program:** the test says that nothing changed.
