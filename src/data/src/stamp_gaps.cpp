#include "mscal/data/stamp_gaps.hpp"

#include <algorithm>
#include <cmath>

namespace mscal::data {

void StampGaps::add(const std::optional<std::int64_t>& device_ns) {
  if (!device_ns || (last_ && *device_ns <= *last_)) cannot_tell_ = true;
  if (cannot_tell_) return;
  if (last_) steps_.push_back(*device_ns - *last_);
  last_ = device_ns;
}

std::optional<MissingSamples> StampGaps::count(std::size_t steps) const {
  if (cannot_tell_ || steps_.size() < kLeast) return std::nullopt;
  auto sorted = steps_;
  const auto mid = sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2);
  std::nth_element(sorted.begin(), mid, sorted.end());
  MissingSamples out;
  out.period_ns = *mid;
  const auto periods = [&](std::int64_t step) { return static_cast<double>(step) / static_cast<double>(out.period_ns); };
  const auto whole = std::count_if(steps_.begin(), steps_.end(), [&](std::int64_t s) {
    const double n = periods(s);
    return n > 0.5 && std::abs(n - std::round(n)) <= kEven;
  });
  if (static_cast<double>(whole) < kWhole * static_cast<double>(steps_.size())) return std::nullopt;
  out.of = 1;
  for (std::size_t i = steps_.size() - std::min(steps, steps_.size()); i < steps_.size(); ++i) {
    const auto n = std::max<std::int64_t>(1, std::llround(periods(steps_[i])));
    out.of += static_cast<std::size_t>(n);
    out.missing += static_cast<std::size_t>(n - 1);
    out.gaps += n > 1 ? 1 : 0;
  }
  return out;
}

}  // namespace mscal::data
