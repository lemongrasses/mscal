// path_utils.cpp — user-entered path expansion and normalization (M6j6).

#include "mscal/io/path_utils.hpp"

#include <cstdlib>

namespace mscal::io {
namespace {

// True when input is exactly "~" or starts with "~/" — the only two forms
// that request home expansion. "~user" and embedded "~" are left untouched.
bool wants_home_expansion(const std::string& input) {
  if (input == "~") return true;
  return input.size() >= 2 && input[0] == '~' && input[1] == '/';
}

}  // namespace

std::filesystem::path expand_user_path(const std::string& input,
                                       std::string* error_message) {
  if (error_message != nullptr) error_message->clear();

  if (!wants_home_expansion(input)) {
    return std::filesystem::path(input);
  }

  const char* home = std::getenv("HOME");
  if (home == nullptr || home[0] == '\0') {
    if (error_message != nullptr) {
      *error_message =
          "cannot expand '~': HOME environment variable is not set";
    }
    return std::filesystem::path();
  }

  if (input == "~") {
    return std::filesystem::path(home);
  }
  // "~/rest" -> HOME/rest
  return std::filesystem::path(home) / input.substr(2);
}

std::filesystem::path normalize_user_path(
    const std::string& input,
    const std::filesystem::path& base_dir,
    std::string* error_message) {
  if (error_message != nullptr) error_message->clear();

  if (input.empty()) {
    if (error_message != nullptr) *error_message = "path is empty";
    return std::filesystem::path();
  }

  std::string expand_error;
  std::filesystem::path p = expand_user_path(input, &expand_error);
  if (!expand_error.empty()) {
    if (error_message != nullptr) *error_message = expand_error;
    return std::filesystem::path();
  }

  if (p.is_relative() && !base_dir.empty()) {
    p = base_dir / p;
  }
  return p.lexically_normal();
}

}  // namespace mscal::io
