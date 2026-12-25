#pragma once

// How the rig is turned in step 2, camera + IMU: the numbers of docs/evidence/step2_recipe.md, as docs/guide/collect.md gives them to the reader. What the program
// draws and says takes them from here and from nowhere else. They are for whoever holds the rig: no check, limit or verdict reads them.

namespace mscal::engine::recipe {

inline constexpr double kStandM = 2.5;  // from the board: for the rig's camera and a board of 50 cm. guide_place() has it for others

// Turned on the spot, the camera's view draws a circle around the middle of the board: this far from the middle, on every side [deg].
inline constexpr double kCircleDeg = 6.5;

}  // namespace mscal::engine::recipe
