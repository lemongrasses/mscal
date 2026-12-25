#pragma once

// How the rig is turned in step 2, camera + IMU: the numbers of docs/evidence/step2_recipe.md, as docs/guide/collect.md gives them to the reader. What the program
// draws and says takes them from here and from nowhere else. They are for whoever holds the rig: no check, limit or verdict reads them.

namespace mscal::engine::recipe {

inline constexpr double kStandM = 2.5;  // from the board: for the rig's camera and a board of 50 cm. guide_place() has it for others
inline constexpr int kMinutes = 2;      // the circle and the tilt, again and again

// Turned on the spot, the camera's view draws a circle around the middle of the board: this far from the middle, on every side [deg].
inline constexpr double kCircleDeg = 6.5;
inline constexpr double kCircleForS = 10;
inline constexpr double kRoundS = 1.2;         // once round
inline constexpr double kSlowestRoundS = 1.5;  // slower than this the turning gets too weak. One axis after the other is too weak at this pace already

// Then it is tilted to both sides, and pushed forward and back meanwhile, not in step.
inline constexpr double kTiltForS = 7;
inline constexpr double kTiltDeg = 15;  // to each side
inline constexpr double kTiltS = 2.7;   // there and back
inline constexpr double kPushM = 0.20;  // from end to end
inline constexpr double kPushS = 2.0;   // there and back

}  // namespace mscal::engine::recipe
