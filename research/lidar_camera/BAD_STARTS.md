# Stage B, third list: wrong results from bad start values, through the checks

Written 2026-12-24, before it ran. The note (section 7) promises this count, without a limit. Synthetic, NID alone, all points.

- **Which:** the 66 of the 1120 start-value fits on the seven scenes that should work that ended beyond 0.5° or 10 cm (59 from 10°, 6 from 50 cm, 1 from 5°). None is left out, none added.
- **How (`bad_starts.py`):** the fit's stored result is the run's answer. The checks work as in a real run that had been given this start: the **halves begin at the same bad start**, the four other starts (2° and 10 cm) and near/far begin at the
  answer, the small changes use the two held-out places.
- **Passed** = no check of README.md's list refuses it, with README.md's limits: halves against each other 0.3° / 5 cm, other starts 0.3° / 5 cm, near and far 0.5° / 10 cm or "not known".
- **Beside it, not part of "passed":** the same count when each half is also held against the answer (0.3° / 5 cm), and the small changes.
- Reported: how many of the 66 pass, by which check the others are refused, and every one that passes with its error.
