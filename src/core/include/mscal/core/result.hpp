#pragma once

#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

namespace mscal {

// A machine-readable error code (dotted, e.g. "store.locked") plus a human message.
struct Error {
  std::string code;
  std::string message;

  std::string to_string() const { return code + ": " + message; }
};

// Value-or-error return type (GCC 11 has no std::expected).
template <class T>
class [[nodiscard]] Result {
 public:
  Result(T value) : data_(std::move(value)) {}  // NOLINT(google-explicit-constructor)
  Result(Error error) : data_(std::move(error)) {}  // NOLINT(google-explicit-constructor)

  bool ok() const noexcept { return std::holds_alternative<T>(data_); }
  explicit operator bool() const noexcept { return ok(); }

  const T& value() const& {
    check();
    return std::get<T>(data_);
  }
  T& value() & {
    check();
    return std::get<T>(data_);
  }
  T&& value() && {
    check();
    return std::get<T>(std::move(data_));
  }
  const Error& error() const& { return std::get<Error>(data_); }

 private:
  void check() const {
    if (!ok()) throw std::logic_error("Result::value() on error: " + error().to_string());
  }
  std::variant<T, Error> data_;
};

struct Unit {};
using Status = Result<Unit>;

inline Status ok_status() { return Unit{}; }
inline Error make_error(std::string code, std::string message) {
  return Error{std::move(code), std::move(message)};
}

}  // namespace mscal

// Propagate an error from an expression returning Result<...>.
#define MSCAL_TRY(expr)                                   \
  do {                                                    \
    auto&& mscal_try_r_ = (expr);                         \
    if (!mscal_try_r_.ok()) return mscal_try_r_.error();  \
  } while (0)
