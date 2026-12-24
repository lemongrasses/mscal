# The pictures' turn as a check, version 2

Written 2026-12-24 and closed before its first run. Version 1 (TURN_CHECK.md) missed; its result stands. This is a new version, not a second limit, allowed by the managing session.

- **What changes:** only pairs of places are used whose camera turn has a calculated deviation **under 0.025 deg**. This number was **chosen after looking at seeds 21 to 40**. The one mounting turn is fitted on these pairs only.
- **Too few pairs:** fewer than 10 left (the number of version 1). Then the check says **"not known", never "no alarm"**. In the count, "not known" is wrong, with or without an error.
- The number stays the median disagreement over the pairs used; alarm if it is over the limit.
- **The limit** is made in the same way (`turn_judge.py`, unchanged), on new seeds 41 to 50, from the runs that are known; written down and hashed before seed 51 runs.
- **Judged on seeds 51 to 60, the same rule:** per LiDAR (OS1 with 32, 64, 128 lines) no alarm in at least 9 of 10 without error, and an alarm in at least 8 of 10 with 0.05 deg / 1 cm and in at least 8 of 10 with 0.1 / 4. 0.02 / 0.5 is only reported.
- Reported beside it: how many pairs are left per recording.
- If it misses: stop. A third version waits for the owner's recording.
- **It still cannot see the shift.** And on real pictures the calculated deviation may flatter: it knows only the scatter of the matches, not an error of the lens values or matches that are wrong together.
- Nothing was run with this version before closing.
