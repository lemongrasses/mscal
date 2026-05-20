// Status — small POD-like result carrier for operations that either succeed
// with no value or fail with an ErrorCode + message.
//
// Use Status as the return type of void-success operations. Use
// Expected<T> (in mscal/core/expected.hpp) when a success carries a value.
//
// Backends MUST NOT throw across the public boundary; they return Status or
// Expected instead.

#pragma once

#include <string>
#include <utility>

#include "mscal/core/error_codes.hpp"

namespace mscal {

class Status {
 public:
  Status() noexcept = default;

  Status(ErrorCode code, std::string message)
      : code_{code}, message_{std::move(message)} {}

  // Factory shorthand. Use `Status::fail(...)` for errors and either
  // `Status{}` or `return {}` for success.
  static Status fail(ErrorCode code, std::string message) {
    return Status{code, std::move(message)};
  }

  bool ok()       const noexcept { return code_ == ErrorCode::Ok; }
  bool is_error() const noexcept { return code_ != ErrorCode::Ok; }
  explicit operator bool() const noexcept { return ok(); }

  ErrorCode          code()    const noexcept { return code_; }
  const std::string& message() const noexcept { return message_; }

 private:
  ErrorCode   code_{ErrorCode::Ok};
  std::string message_{};
};

}  // namespace mscal
