# Proposal: the agreement check, each pair of pictures weighed by how well its corners fix the board (M2)

**Nothing is built and no check is changed.** Research by the camera + IMU method session, written down 2026-12-25, 13:06. It needs recordings that it has not seen, and then the owner's yes: the check is a mandatory one.

## What it is

The check "same motion seen" compares how fast the camera turns with how fast the IMU turns, and asks for 0.90. Today every pair of neighbouring pictures counts the same. With M2 a pair counts less if its corners fix the board's attitude badly, as when only a corner of the board is in the picture. The weight comes from the corners alone. What the IMU says plays no part in the weights. The limit stays 0.90. Definition and numbers: [the tests of 12-23](camera_imu_correlation_measure.md).

## What speaks for it (dataset replay of real recordings, and simulation)

- On the rig's seven recordings it reads 0.92 to 0.99 where today's check reads 0.80 to 0.97.
- It met the rule of 12-25, 00:34 on the two recordings of 12-24: 0.921 and 0.956 as they are; at most 0.70 with every registered fault put in ([numbers](rig_recordings_20261224.md)).
- On the public and simulated recordings of 12-23 it failed every one of the 122 spoilt cases that today's check fails.

## What speaks against it

- **On 12-23 it was not worth proposing by the rule of that day.** It was to help where today's check fails a good recording for a wrong picture or a board cut off, and it did so in 1 of 15 cases. The later rule asked something else, whether it bears
  small pieces of the board on the rig, and that is what it met.
- **It hides that the board was cut off.** The recordings it would let pass are the ones whose scale and gravity are wrong with today's method. Those have checks of their own, but the owner would lose the clearest sign of a bad recording.
- **It depends on the corner search.** With the small squares searched as "not separated", 203607 reads 0.893 and would not pass.
- **A clock jump of 0.1 s in the middle is not always noticed:** 204223 reads 0.908 with it and would pass, where today's check fails the recording even without the jump (0.834). So it can let something wrong pass that is stopped today.
- It does not help against one wrong pose of a whole board (KI-42).
- **It may not be needed.** With the whole board in the picture today's check reads 1.000 and 0.999 on the same two recordings. If the next recording is made as advised, there is nothing left for M2 to do.

## The rule for recordings it has not seen (written before any of them exists)

**Which recordings:** every step 2 recording that the owner makes after this was written, timed by the sensors' own stamps, with the board file as it is ("separated"), the corners the program finds, and the calibration in use that day. None is left out for its result. **Two at least**; with one the answer is "not decided".

**M2 at 0.90 is proposed to the owner if all hold:**
1. every recording that is good reads at least 0.90. "Good" is said without M2 and before it is read: the gyro attitude method's halves agree within its limits (1 deg, 20 mm, 5 ms), and its time shift is within 1 ms of the other recordings of the same day;
2. every recording, good or not, reads under 0.90 with each of these put in: the gyro of another recording; the gyro beside its time by 0.3, 1 and 3 s; a clock jump of 0.2 s in the middle; 10 % wrong poses;
3. **it brings something:** at least one good recording fails today's check and passes M2.

If 1 or 2 is missed, M2 is dropped. If only 3 is missed, today's check stays as it is and M2 rests: it was not needed. The jump of 0.1 s is reported without a condition, for both checks. `e65_measures.py` does all of it as it stands.

## What building it would touch

- `rotation_offset.cpp`: a weight for each pair in the correlation, and the uncertainty of each pose from its corners, which the gyro attitude method calculates already.
- The three camera + IMU methods, which share the check, **and the collecting page**, which counts with the same number: if only one of them changes, the page says "enough" and the check after Stop says no, or the other way round.
- The version of the checks goes up, so stored results get the note "run the task again".
- The unweighed number should stay visible beside it, so that a board that was cut off is still seen. That is a new number in the run's diagnostics; whether it needs a change of a stored format is not looked at.
