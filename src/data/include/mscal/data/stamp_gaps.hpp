// Samples that never arrived, told from the device's own stamps (KI-54).
//
// A camera that takes a picture every 50 ms stamps them 50 ms apart; where two stamps in a row are 100 ms apart, one
// picture is missing, whoever lost it. The transport's own count (StreamCounts::lost_transport) does not know of
// pictures that the sender gave up on.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace mscal::data {

struct MissingSamples {
  std::size_t missing = 0;     // samples
  std::size_t gaps = 0;        // places where one or more in a row are missing
  std::size_t of = 0;          // samples there should have been
  std::int64_t period_ns = 0;  // the usual step of the stamps
  double ratio() const { return of > 0 ? static_cast<double>(missing) / static_cast<double>(of) : 0; }
};

class StampGaps {
 public:
  static constexpr std::size_t kLeast = 20;      // steps, to know the usual one
  static constexpr double kEven = 0.1;           // a step is whole when it is this close to a multiple of the usual one
  static constexpr double kWhole = 0.95;         // so many of the steps must be, else the stamps cannot tell
  // Every sample that arrives, in order of arrival, also one that is not kept.
  void add(const std::optional<std::int64_t>& device_ns);
  // Of all samples, or only of the last `steps` steps (the usual step is always that of all). nullopt when the stamps
  // cannot tell: a sample without one, too few, one that is not later than the one before, or uneven ones.
  std::optional<MissingSamples> count(std::size_t steps = SIZE_MAX) const;

 private:
  std::vector<std::int64_t> steps_;
  std::optional<std::int64_t> last_;
  bool cannot_tell_ = false;
};

}  // namespace mscal::data
