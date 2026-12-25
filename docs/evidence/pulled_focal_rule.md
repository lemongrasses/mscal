# Rule: step 1's focal length and the accelerometer's, combined (trial 1)

Closed 2026-12-25, 19:11, before any judged number was computed. Not changed afterwards. Research only, idea 1 of [ADR-0012](../adr/0012-own-camera-imu-calibration.md).
Scripts in `research/own_calib/`, sha256: trial1.py 76355accb68b…, chain.py a3a0a9e25919…, twin.py d397a9b8eaca…, own.py 9a9155415ad1…, trial1_verdict.py 258a1e050b78…

## The candidate ("honest" in the script)

- Step 2 finds a focal length of its own from the accelerometer, with tilt, delay and scale free.
- The candidate takes the mean of that one and step 1's, weighted by how far each scatters. Step 1: 0.9 %. The accelerometer: 0.35 %, its stated error, **and its lens share**.
- **Lens share:** how far the found focal length moves when step 1's middle is 10 px off (each direction) and its first distortion value 0.015 (public recordings: 0.5 px, 0.0005).
- The camera's place moves by the same weight, from "held" (step 1's focal length) to "found".
- **Strong** recording: lens share under 1 %. **Weak:** from 1 %.

**Why the lens share is needed** (development data): on the rig's weak recordings it is 1.2 to 3.9 %, where the stated error says 0.1 to 0.3 %. Without it (the form planned in the ADR, "pulled") the place was up to 91 mm off in simulation; today's way at most 39.

## Part 1: simulated, the answer is known

`trial1.py sim 1000 40` on twelve movements. Rig: r1_24, r2_24, new1, rig1a, rig2a, rig3a, aio1216, **new2**. Public: tum_ref, euroc_ref, **tum2_ref**, **euroc_imu_r**. Bold: no result of this simulation seen yet; only the twin's own accuracy check was run.
The focal length is given 1 % too short, right, and 1 % too long. Error: distance of the camera's place from the true one, against today's way.

| | Given 1 % off (RMS) | Given right (RMS) | Given right, 95 % of the sessions |
|---|---|---|---|
| Rig, strong | at most 0.7 times today's | at most 2 mm more | at most 6 mm more |
| Rig, weak | not more than today's | at most 2.5 mm more | at most 8 mm more |
| Public | at most 0.4 times today's | at most 0.5 mm more | at most 2 mm more |

- Each group needs 40 sessions. Each bold movement must also meet its group's limits alone, where it has 10 sessions in it.
- A session that does not settle counts with the result it gave. One without a result counts as missed: part 1 then misses.
- *Development, seeds 0 to 11, nine movements:* strong 0.60, +0.9, +4.7; weak 0.89, +1.0, +6.4; public 0.24, 0.0, +1.2.

## Part 2: the rig's next recording

**No truth is known there. This part can show harm, not that the place is right.**

- **Step 1:** the first recording of that day that passes the program's checks, with the program's default settings and the board used.
- **Step 2:** the first two recordings after it, each at least 60 s long, with the IMU's own stamps. Corners from the program's search.
- **A weak recording, or fewer than two: open**, not passed.

| | Holds when |
|---|---|
| The accelerometer's two focal lengths | at most 0.6 % apart (simulated strong pairs: 95 % within 0.42 %; weak ones: middle 1.24 %) |
| Each of them and step 1's | at most 1.9 % apart |
| The two places, by the candidate | at most 10 mm apart (simulated strong pairs: 95 % within 7.1 mm; pairs with a weak one: middle 9.0, 95 % 19.2) |

Two lenses on one recording are **not** a test: the formula brings them together, right or wrong.

## Verdict

**Passes when both parts hold.** Then it is "better in simulation, consistent on the rig", and I ask the manager before any program code. If part 1 misses, it ends there.

## Open whatever comes out

- All public recordings here have been used before, so simulation stands in for them. The real ones are shown without a vote.
- The simulated faults are my own choice. 1 % off lies close to the assumed scatter of 0.9 %, which favours these weights; 0.5 and 2 % are shown too, calculated by a straight line.
- One seed draws the same faults for every movement: 40 sets of faults, not 480 independent sessions.
- The weak movements were recorded with stamps taken on arrival. The simulation uses even stamps, so it does not test that fault.
