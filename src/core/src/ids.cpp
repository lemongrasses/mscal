#include "mscal/core/ids.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <random>

namespace mscal {
namespace {

constexpr std::string_view kCrockford = "0123456789ABCDEFGHJKMNPQRSTVWXYZ";

std::string ulid() {
  static std::mutex mu;
  static std::mt19937_64 rng{std::random_device{}()};

  const auto ms = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());
  std::uint64_t r_hi = 0;  // 16 random bits used
  std::uint64_t r_lo = 0;  // 64 random bits used
  {
    std::lock_guard<std::mutex> lock(mu);
    r_hi = rng() & 0xFFFFu;
    r_lo = rng();
  }

  std::string out(26, '0');
  // 48-bit timestamp -> 10 chars (50 bits, top 2 always zero).
  std::uint64_t t = ms & 0xFFFFFFFFFFFFull;
  for (int i = 9; i >= 0; --i) {
    out[static_cast<std::size_t>(i)] = kCrockford[t & 31u];
    t >>= 5;
  }
  // 80 random bits -> 16 chars.
  for (int i = 25; i >= 10; --i) {
    out[static_cast<std::size_t>(i)] = kCrockford[r_lo & 31u];
    r_lo = (r_lo >> 5) | ((r_hi & 31u) << 59);
    r_hi >>= 5;
  }
  return out;
}

}  // namespace

std::string new_id(std::string_view prefix) {
  std::string id(prefix);
  id += '_';
  id += ulid();
  return id;
}

bool is_valid_id(std::string_view id, std::string_view prefix) {
  if (id.size() != prefix.size() + 1 + 26) return false;
  if (id.substr(0, prefix.size()) != prefix || id[prefix.size()] != '_') return false;
  for (char c : id.substr(prefix.size() + 1)) {
    if (kCrockford.find(c) == std::string_view::npos) return false;
  }
  return true;
}

}  // namespace mscal
