# The rule: does step 1 give the lens that Kalibr gave on the same pictures?

**Closed 2027-01-01, 05:18, before any lens was solved from these recordings.** Nothing below changes afterwards. A reference-tool comparison for [KI-63](../known-issues.md).

**The recordings:** two of the owner's, 24 April 2026, camera 1280 x 1024 (bayer_rggb8, 20 Hz), 6 x 6 AprilGrid. Recording 1: 15:00, 90.6 s, 1813 pictures. Recording 2: 15:04, 60.0 s, 1183 pictures.
Beside them Kalibr's result, by its file name from recording 1: fx, fy 1593.62, 1597.11; middle 645.24, 523.50; k1, k2, p1, p2 -0.0992, 0.1190, -0.00443, -0.00014. **It states no error, and not which pictures or which board size it used.**

**Run before:** the converter (both recordings read, no change needed); the tag search on 50 pictures, for the print; the script on made-up corners of another recording.
**I expect "agrees" for the focal length.** Both take the board as flat and even, and both have the same lens without k3.

## The three

| | What |
|---|---|
| **Kalibr** | its file, as it stands |
| **Program** | step 1 at 71f3914, default settings. Its code for step 1 is the one on `next` (4c47aed) |
| **Research** | my solve on the corners of **all** pictures with 12 or more corners, the worst fitting left out as the program does. Same corner search, so it is no second opinion on the corners |

- **The board as told:** tag 66 mm, spacing 0.3030, from the same lab's older Kalibr file; *not known* for this board. The size does not touch a focal length in pixels. The spacing does: shown beside it with 0.3.
- **The print:** both choices (border, corners separated or not) are left to the program's own decision, the default. The corners for the research solve are then searched as the run decided. Seen before, boards and corners found in 30 and 20 pictures:

  | | Corners not separated | Separated |
  |---|---|---|
  | Border 1 bit | 0 and 1 boards, 0 and 16 corners | 29 and 20 boards, 3692 and 2416 corners |
  | Border 2 bits | 29 and 18 boards, 3976 and 2380 corners | 29 and 20 boards, **4060 and 2716 corners** |

  So I expect 2 bits and separated.
- **The corner search needs a lens** and leaves out boards that fit it badly. It gets the program's lens of the same recording, not Kalibr's. How many it leaves out is said.

## An honest error

- Kalibr and the program saw the same recording. What can make them differ by chance is **which pictures** each took. So: 20 choices of 50 evenly spread pictures from all of recording 1, a lens from each.
  Their spread (standard deviation) is the error of one lens from 50 pictures.
- Which pictures Kalibr took is not known. Its share is taken as the same: the error of Kalibr against the program is 1.4 times the spread.
- Shown beside it, not used: the error from blocks of 10 s, and how far the two recordings lie apart. They say how far the *value* can be trusted.

## The answers, recording 1

| | Agrees | Differs | |
|---|---|---|---|
| Focal length (fx + fy) / 2 | within 0.2 % (3.2 px) | 0.4 % (6.4 px) or more | 0.4 % is what 10 px are on the rig |
| fx / fy | within 0.1 % | 0.2 % or more | |
| Middle, x and y each | within 3 px | 6 px or more | |
| Distortion | within 0.5 px | 1 px or more | see below |

- **Differs** also asks for more than twice the error. **Agrees** also asks for an error no larger than its limit. Everything else is **open**. (The distortion has no error of its own here.)
- **Distortion:** the same directions put through both lenses, after the best turn between them and the best common factor on the focal length, over the places where corners were seen; root mean square.
  The four numbers are not judged one by one, since they trade against each other and the middle.
- The middle can move by some px while the lens as a whole hardly changes. So it gets its own answer.
- **All together:** agrees if all do, differs if one does, otherwise open.

## What each answer means for KI-63

**Kalibr against the program, recording 1, decides.**

| | Means | Does not mean |
|---|---|---|
| **Agrees** | on this set the program's way (corner search, choice of 50 pictures, solver) adds no error that Kalibr does not have too | that the value is right. Bent board, wrong spacing, missing k3 would hit both alike. KI-63 stays open |
| **Agrees, but the research solve differs from both** | which pictures count matters, and the agreement may be luck | |
| **Differs, research with Kalibr** | the choice or the number of pictures does it, as on the rig | |
| **Differs, research with the program** | the corners or the board as told do it, or Kalibr's choice of pictures | which of them is right |
| **Differs from both** | not explained here | |
| **Open** | nothing | |

Only shown, decides nothing: recording 2 against Kalibr and against recording 1; the research solve with k3; what each lens leaves over on all pictures, also of the recording it was not made from.
**Two checks on the way:** the program's pictures solved anew by my solve have to give the program's lens within 0.1 px, or the script reads the run wrongly. If a spacing of 0.3 moves a judged value past its "agrees" limit, a "differs" cannot be laid on the program.
Step 1 runs with its default check (a held-out share of the same pictures); its verdict is reported, and the lens is compared whatever it says.

If k3 moves the focal length by 0.4 % or more, an agreement without k3 is no comfort, and I say so first.

No answer changes a calibration or a setting.
