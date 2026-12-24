# Koide's Ouster recording: results of the rehearsal

Run 2026-12-24, 10:00, by KOIDE_OUSTER.md. Real recording, **no reference, so no accuracy is claimed.** Degrees / centimetres. Data: "LiDAR-camera calibration dataset", Kenji Koide, zenodo.7777354, CC BY 4.0; nothing of it is stored here.

## Verdict

**Both methods: "Refused on this recording; undecided whether the places are too few or the method fails."** The verdict of stage C stays, the held-out drives stay closed, nothing goes into the product.

| | NID | Picture points | Picture points, "wide" (information only) |
|---|---|---|---|
| Answer | yes | **none,** 0 usable points | yes, 448 points |
| Bag 1 against bag 2 (0.3 / 5) | **1.26 / 8.4** | – | 2.10 / 13.2 |
| Four other starts, worst (0.3 / 5) | 0.29 / 1.1 | – | 0.01 / 0.1 |
| Near and far | **1.25 / 5.7** (0.5 / 10) | – | 438 near, 10 far (200 needed) |
| Far starts (5°, 20 cm) back at the same answer | 0 of 5 (1.5 to 5.6° off) | – | 5 of 5 |
| Hand start to the answer | 1.45 / 10.6 | – | 2.03 / 10.7 |
| One fit | 2.4 to 5.9 s | – | 0.1 to 0.4 s |

- Bold = what refuses.
- NID against "wide": 1.03 / 2.0. Reported, not counted.
- The 72 wrong results were not put in, because the own answers are refused.
- **All starts of "wide" agree, and its two bags do not.** Once more: agreement between starts does not show that a result is right.
- The start: 11 points picked by hand, off by 2 to 35 px; one left out moves it by at most 0.45 / 6.2.

## The rule file, and a correction to it (2026-12-24)

KOIDE_OUSTER.md is here as it was closed. sha256 of the first version: 6dd964e07e49ff9ffe78483dace6c386b29cf560f5421958b31014a64546e26a; with the section added before the first fit, as it is here: b578e41dd8bfd601abb6be4d654af72fae1667daaa49d5b65643cc7024958be0.

**It says that the stands of a bag are 18 and 20 cm apart. Right is 23 cm (bag 1) and 8 cm (bag 2).** The wrong figures came from a scan-to-scan track that drifted, by 8 and 28 cm. The fits did not use it as an answer, only as a start: they register the two stands directly.
That turn agrees with the pictures alone: 11.1° against 11.3°, and 12.8° against 12.8°.

## What broke

**Picture points find no surface when the rings lie far apart in the picture.** The method takes the 8 LiDAR points nearest to a pixel, within 25 px. That was set on a camera of 600 px focal length. Here the rings are about 75 px apart, so the points come from one ring, and one ring is not a surface.
This was foreseen and written into the rule before the first fit; "wide" reaches 61 px, the same angle as 25 px on the 600 px camera.

For a camera of about 2400 px, *calculated; the rig's LiDAR model is not known yet*:

| Distance between rings | 32 lines | 64 lines | 128 lines |
|---|---|---|---|
| Vertical view 45° | 60 px | 30 px | 15 px |
| Vertical view 90° | 120 px | 60 px | 30 px |

With 25 px it fails at 60 px and probably at 30 px; at 15 px it has just about the 8 points it needs. A reach that follows the ring spacing would be a new version of the method, with a list of its own.

## Also learned

- A small trial reader took both ROS 2 bags without ROS: 2.6 s for the 4 frames; the largest process used 1.5 GB. **The program's own import was not tested.**
- The record says Ouster OS1-32. The beams span about -43 to +45°, and Ouster's product pages give 90° for the OS0 and 45° for the OS1. The data speak for an OS0-32; not settled.
- Picture and scan are stamped by two clocks with an unknown offset, so the moving part was not used.
- Version 3 of the record (zenodo.7780490) has one more file, `faro.tar.gz` (46.1 MB), without a description. Not looked at: the server refused the download.

## What a standing recording of the rig must have

1. **10 or more places, really apart:** half a metre to a metre, sideways, forward and up. (Here 4 places, 23 and 8 cm.)
2. **Turned at each place** to both sides and up and down, not only about the vertical.
3. **About 5 s standing at each place** (*estimate*). Here one stand lasted less than 1 s.
4. **One clock or trigger for both sensors.** Without it, standing still takes its place, and pictures taken while moving are of no use.
5. **Near (2 to 5 m) and far (beyond 10 m) flat things with texture** in every picture.
6. **All places look at the same scene,** so that the pictures overlap.
7. **64 or 128 lines are better than 32.**
8. **Trusted intrinsics** of the camera, and a tape measure from LiDAR to camera (1 to 2 cm) as a rough check.

Items 1 and 2 follow from STANDING.md (synthetic) and this recording; half a metre to a metre is a judgement, more than 0.8 m to the side was never tried.
