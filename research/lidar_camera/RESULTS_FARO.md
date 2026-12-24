# NID on a dense survey scan: result

Run 2026-12-24, 11:43 to 12:08, by FARO.md (closed and hashed before the first fit: sha256 6ea902c3bddf347bdcfa9624c00ee8e63d5b897e758b936f0f5a285d0058a553; `faro.py` e329b30f48a8603f31e98c2bd0c13618084e52475a34eeae1f29abe0553a3ff1). Real recording, a comparison made by hand, one place: **no verdict on the method.** Data: Kenji Koide, Zenodo, CC BY 4.0; nothing of it is stored here.

**NID came back to the hand-made pose from 0 of 20 starts on a dense scan.** It ended 1.7 to 13.7° and 26 to 448 cm away. Started at the hand-made pose itself it also left, by 2.5° / 148 cm.

| | Value |
|---|---|
| Hand-made pose: 10 fitted points, rms | 1.4 px of the full picture (3200 x 2400) |
| 10 held-back points, rms (largest) | 2.6 px (5.3) |
| Pose from the held-back half alone, against it | 0.19° / 4.96 cm; the limit was 0.25° / 5 cm, so it only just serves |
| NID at the hand-made pose | 0.957 |
| NID where the 21 fits ended (smaller is better) | 0.926 to 0.950 |
| One fit | 4 to 14 minutes, 8 beside each other |

The NID values are not strictly comparable: each is computed on the points that are visible from its own pose.

**Closed before the first fit,** besides the two files above (sha256): `nid.py` 0d3fae608c59e8b054f5ab092eec8ce7d8e9c72c3a0325fa6ee4363e84d7f30e, `lift.py` 8a4f68044c6440ae3deb2d5124936c811c5f7b77a20a213a0bd1749ae997089e, and three that are made from the data and stay outside the repository: the picks `picks.py` 247fda919ebb3d8cbdfd70ebd1d9132fe33c1a9c5e61d1b1531f79cd8d91dd24 and `points.py` 46663ef415efa22c4361733bfd60615a98942e717f5c298c84d9b03e975f171a, the drawing `map_view.npz` 6373aebfc5deb3c2e31fb69d1d24e9470778cc08a64b1f71a823634d9d206f9f.

## A fault of ours, found after the result: the hidden-point test (KI-45)

The projection was checked because the result is so poor. It is right (the 20 points: 0.7 px rms in the small picture). But the drawing showed no ground.
`visible()` in `nid.py` drops a point when it lies clearly behind the nearest point in the cells of 8 px around it. On a surface seen at a flat angle, the points just below are much nearer, so the surface hides itself. **All our methods use this test.** Counted at the known, reference or hand-made pose, one place or scan each (`check_hidden.py`, `check_hidden2.py`):

| | All points kept | Ground kept | All other points kept |
|---|---|---|---|
| This FARO scan, 747 px | 65 % | **12 %** | 76 % |
| Synthetic, 600 px, 64 / 128 lines | 69 / 66 % | **31 / 24 %** | 82 / 80 % |
| KITTI 0005, one scan | 42 % | **29 %** | 59 % |
| KITTI 0035, one scan | 41 % | **32 %** | 52 % |
| Synthetic, the rig's camera, OS1 with 32 / 64 / 128 lines | 99 / 96 / 93 % | 98 / 90 / 80 % | 99 / 97 / 95 % |

- **What it means for this study:** NID was tested on a dense cloud without most of its ground. Whether it would come back with the ground is not known.
- **For stage C:** both methods ran on KITTI with less than half of the points in the picture. Some of the lost points are really hidden; how many is not known, and neither is whether the results would change. The verdict stays as the rule gives it.
- **For the rig:** little is lost, because the same 8 px are a much smaller angle at 2400 px.
- Nothing was changed and nothing was run again. The counts were made after the fits and are no part of the closed rule.
