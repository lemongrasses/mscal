#pragma once

// Step 1 recorded twice: how far apart the two focal lengths are (KI-63). Advice and nothing more: worked out when it is shown, stored nowhere;
// it changes no verdict and no adoption. Two that agree confirm nothing, for two recordings can share a fault.

#include <optional>
#include <string>
#include <vector>

#include "mscal/engine/engine.hpp"

namespace mscal::engine {

// Further apart than this share of the focal length: record step 1 again. Calculated, not measured: a focal length that is wrong by a share puts
// the camera of step 2 off by the same share of its distance to the board, whatever the lens (KI-59). 0.4 % is 1 cm at the 2.5 m of step 2,
// and about 10 px of the rig's 2400.
inline constexpr double kFocalApart = 0.004;

struct FocalTwice {
  enum class State {
    Near,         // not further apart than the limit; no more than that
    Far,
    OtherSize,    // the pictures of the two are not of one size: nothing is subtracted
    OtherModel,   // nor are their lens models the same
  };
  State state = State::Near;
  // Near, Far: of fx and fy the one that differs more, of this result and of the other. [px]
  double this_px = 0, other_px = 0, apart_px = 0, limit_px = 0;
  bool other_board = false;       // the two were taken with boards that are set differently
  std::string other_run_id, other_finished_at;  // as stored, UTC
  std::string title;              // "Focal length: 27.3 px apart"
  std::string advice;             // the one sentence that stands with it
  std::vector<std::string> details;  // both numbers of both, which result it is, what the limit rests on
};

// Of two camera results (Run::result). Nothing when one of them holds no focal length.
std::optional<FocalTwice> focal_twice(const Json& result, const Json& other, bool other_board = false);

// Of a camera calibration that passed, with the newest other one of the same camera that passed too and comes from another recording. Not
// simply with the one in use: that can be the very result asked about, or old, or calculated from the same recording. The same recording
// calculated again says nothing, whichever pictures were used. `validation`: of `run`, as for the page. Records are only read.
std::optional<FocalTwice> focal_twice(Engine& engine, const model::Run& run, const model::Validation& validation);

}  // namespace mscal::engine
