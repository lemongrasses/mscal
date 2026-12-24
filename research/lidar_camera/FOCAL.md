# S1: can a standing LiDAR settle the camera's focal length?

Written 2026-12-24 and closed before the first counted run. Synthetic only. Released by the managing session the same day.

## The rule, word for word from ADR-0011 (commit e22dd46; sha256 of this block c7efe0edfb0a07da17070b898af0c1769ffe264f9421efbc10ff07bc091578d2)

**S1. Can the LiDAR settle the focal length?** The synthetic scene of ADR-0010, the rig's camera, OS1 with 32, 64 and 128 lines, ten standing places, seeds 101 to 110, focal length given 2 % too long. Picture points version 2 with the focal length held and with it as one more unknown;
each without added LiDAR motion error and with 0.02° / 0.5 cm.
- *Passed,* for each LiDAR by itself: with the focal length unknown and no added error, at least 8 of 10 have the place along the view within 10 mm **and** the focal length within 0.3 %. (0.3 % is 7 px, and 7.5 mm at a board 2.5 m away, *calculated*.)
- With the added error the same counts are reported. Under 8 of 10 the sentence is "only if the LiDAR's motion is better than 0.02° / 0.5 cm".
- *Reported:* how far a held, wrong focal length drags the place. If by more than 10 mm, the loop must not be used to judge the focal length.
- *Missed:* the focal length stays a matter for step 1.

## What its words mean here

- **Scene:** as in RINGS.md: 1920 x 1200, true focal length 2400 px, ten places, all pairs, registration as there. Given: 2448 px.
- **The program is told only 2448 px,** also when it matches the pictures. Principal point, distortion (none) and the equal scale of both directions are right and held. So one thing is wrong, not four as on a real lens.
- **Unknown:** one number for both directions, solved with the mounting in every step of the same search, from the usual start (2 deg and 10 cm off). Nothing else in version 2 is changed. Held, it is `surface.solve` to the last digit (tested).
- **Along the view:** error of the camera's place seen from the LiDAR, along the way the camera really looks. + is forward.
- **A recording counts as met** if there is an answer, that error is at most 10 mm **and** the focal length at most 0.3 % off. No answer is a miss.
- **Added error:** level 0.02 deg / 0.5 cm of STANDING.md, one error per place.
- **Drag:** the middle size, over the ten recordings of a LiDAR without added error, of the error along the view with 2448 px held. Over 10 mm for any LiDAR: the loop must not be used to judge the focal length.
- **For information, in no verdict:** the same with the true focal length held; halves (places 1 to 5 against 6 to 10, 0.3 deg / 5 cm) and whether they refuse; the whole error; the stated deviations.
- 30 recordings, 180 rows, once. Rows are not repeated or left out. A crash is reported and only the missing rows are run.

## What I know already

- Seed 11 was used to find faults and goes into no table. It met the rule with all three LiDARs, without added error (along the view 0.1 to 2.0 mm, focal length within 0.01 %) and with it (0.1 to 1.7 mm, about 0.1 %). Held at 2448 px the place was 29 to 30 cm off along the view, and the halves refused. No setting was changed after it.
- **So I expect it to pass without added error,** and the drag to be far over 10 mm.
- The scene is easy: right principal point, no distortion, things near and far, no blur. A pass says that it is possible, not that the rig will do it.
