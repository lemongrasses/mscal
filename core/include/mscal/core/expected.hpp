// Expected<T> — minimal std::expected-style result carrier.
//
// Phase 1 cannot rely on std::expected because libstdc++ may not provide it
// at the C++ standard / compiler version we support. This is a thin variant
// wrapper that exposes the surface we actually use: ok(), value(), error(),
// value_or(), and implicit conversion from T or Status.
//
// Public dependencies: standard library only.

#pragma once

#include <type_traits>
#include <utility>
#include <variant>

#include "mscal/core/error_codes.hpp"
#include "mscal/core/status.hpp"

namespace mscal {

template <typename T>
class Expected {
  static_assert(!std::is_same_v<T, Status>,
                "Expected<Status> is not allowed; use Status directly.");

 public:
  Expected(T value) : data_{std::move(value)} {}

  Expected(Status err) : data_{std::move(err)} {}

  Expected(ErrorCode code, std::string message)
      : data_{Status::fail(code, std::move(message))} {}

  bool ok() const noexcept {
    return std::holds_alternative<T>(data_);
  }
  explicit operator bool() const noexcept { return ok(); }

  T&       value()       &  { return std::get<T>(data_); }
  const T& value() const &  { return std::get<T>(data_); }
  T&&      value()       && { return std::get<T>(std::move(data_)); }

  T value_or(T fallback) const& {
    return ok() ? value() : std::move(fallback);
  }

  const Status& error() const noexcept {
    static const Status sentinel{};
    return ok() ? sentinel : std::get<Status>(data_);
  }

  ErrorCode code() const noexcept {
    return ok() ? ErrorCode::Ok : std::get<Status>(data_).code();
  }

 private:
  std::variant<T, Status> data_;
};

}  // namespace mscal
