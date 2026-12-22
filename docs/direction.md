# Direction

What mscal should become and the rules for getting there. Every session that works on mscal reads this first. Where another document
says otherwise about the GUI, this one counts. It does not change the guardrails in `AGENTS.md`.

## What the owner said

- 2026-12-16: "I just want to run and collect data and know the data is sufficient or not to compute."
- 2026-12-18: "the simple gui should [be] the main direction of the gui I want. the graphic result is more easy to know than all text."

- 2026-12-18, to the simple-page session, about screenshots of the simple page (as that session reports it): "I think this should be what
  the gui I really want it to be. and just need a advanced improve of how to show it. but it really simple to know."
- 2026-12-22: "GUI的部分如果能夠用圖示就盡量用圖示或動畫表示，除非是數值，不然說明文字看能不能盡量替代。 或是圖案+文字豐富說明。" (Where an icon or an
  animation can say it, the GUI uses the icon or the animation. Explaining text is replaced as far as it can be, unless it is a number;
  or a picture together with text, for a fuller explanation.)

## Who does what (owner, 2026-12-18; sessions as of 2026-12-22)

| | |
|---|---|
| Owner | Decides the direction, tries the program, says what is good and bad |
| Managing session | Keeps the core design and this page, opens a session for each task, reviews and brings the work together in `main`, reports to the owner, turns what the owner found into rules. It does not build |
| A session for each task | Does the work and writes its record: code, tests, the ADR, the guide, evidence. It commits in a folder and branch of its own, which go when the work is in `main` |

Only the owner approves a merge, a push, an installation or the use of hardware. Neither session can do that for the other.

## Rules

The first two are the owner's; 3 to 8 are how the core session applies them, until the owner says otherwise.

1. **The simple page is the product.** The old pages stay behind *Advanced…*; they get fixes, not new features. The look of the
   old pages, and pictures in place of their explaining text, count as look, not as new features (owner's requests of 2026-12-22, as
   the managing session reads them).
2. **A picture first.** What can be drawn is drawn; words are the addition, not the other way round. An instruction is a small
   moving picture of the action, a reason is a drawing with the missing part marked, a state is a sign, and a number stays a number.
   Explaining text stays only where it cannot be drawn honestly, or beside the picture to say more (owner, 2026-12-22).
3. **One question for each screen:** what do I do now, is it enough, can I trust it? One short line of text answers it. Exact numbers go
   under *Details*. The words a picture replaces stay reachable, as a tooltip or under *Details*.
4. **A serious warning is always in words**, on the screen itself, with its picture beside it. No meaning by colour alone: also a sign
   or a shape.
5. **A picture shows the rule the program checks**, with the same limit. Never ready on the screen and failed in the check because of the
   drawing. What only advises looks different from what decides. While collecting, the page may ask for a little more than the
   check does, never for less, so that ENOUGH still holds after Stop; the recording and the result are judged by the limits
   themselves (2026-12-22, ADR-0008 "Steady while collecting").
6. **The engine measures, the page draws.** Positions, shares and limits come from `engine`; the page works out no verdict and no limit.
   `mscal collect` gives the same answer in text.
7. **Simple screens, unchanged safety.** Originals are never edited, sealed records stay sealed, checks and limits are not loosened for a
   nicer screen, adopting stays a step of the user's, and hardware stays off without the owner's word for that session.
8. **No other new features** until the camera and the camera + IMU steps are easy to use on the real rig. One exception
   (owner, 2026-12-18): a LiDAR + IMU step in the same style, after the screens below. LiDAR results stay candidate-only, and say so.

## Order of work

First everything is brought into `main`, then new work starts (owner, 2026-12-18). Screens 1 and 2 are built (`6f3973b`); the owner has not tried them yet.

The owner approved the drawn page on 2026-12-18 (to the simple-page session): plain words for a failed check instead of "value 0.08 violates
>= 0.2", a map of the places covered, a guide for which way to turn the rig, and the bars kept beside the result.

| | Screen | Drawn instead of written | Needs from the core |
|---|---|---|---|
| 1 | Camera, collecting | Places covered, the circle to reach, the place to go next | Those positions in `CollectVerdict`, beside the sentence |
| 2 | Result, passed and not passed | Where it is good, the error against its limit, the missing places, the pictures used | The meaning of the colours, below |
| 3 | Camera + IMU, collecting | Which way to turn, the share done, time with data missing | The direction to turn as seen on the rig |
| 4 | LiDAR + IMU, marked candidate | As 3 | Nothing decided yet |

Each is shown to the owner with screenshots as soon as it is there. Work on the next may go on meanwhile; what the owner finds goes first.
`0.2.0~rc1` is proposed after 1 to 3, not before.

**Colours on a camera result** (proposed by the core session). Only what is measured, as circles around the image centre, the way the checks count:

| Drawn as | Means | From |
|---|---|---|
| Covered | Pictures of the board reached this far | the reach of the data (`radial_coverage`) |
| Less sure | Inside the area of use, but beyond the data: the model continues by itself | between the reach and the area of use |
| Not checked | Outside the area of use | the area of use of the task |

No error for each small square: there are too few corners in one to say that honestly.

## What the owner found

Newest first. Good: keep it. Bad: what changed, and the rule it made.

| Date | Found | Good or bad | What follows |
|---|---|---|---|
| 2026-12-22 | The pages still explain much in text | Bad | Rule 2 made sharper; every explaining text is listed and drawn where it can be |
| 2026-12-18 | The drawn result: good middle, less sure edges, the error on a scale beside its limit | Good: "I think this is a good one" (on the sketch) | Screen 2 is built that way |
| 2026-12-18 | Pictures are understood faster than text | Good: the live picture. Bad: the rest in words and bars | Rules 2 and 3 |
| 2026-12-16 | The GUI with its five pages is too hard to use | Bad | Rule 1, ADR-0008 |

## Open

- How new work is branched once everything is in `main`. Who else will use the program; whether the old pages go away in time.
- Tilt is one number today. Showing it by direction would be a new measurement, not only a drawing.
