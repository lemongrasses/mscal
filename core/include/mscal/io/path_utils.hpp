// path_utils.hpp — user-entered path expansion and normalization (M6j6).
//
// Shared by the GUI workbench (and any future path-entry surface) so that a
// leading "~" is expanded to $HOME instead of creating a literal "./~"
// directory inside the working directory. No shell expansion is performed.

#pragma once

#include <filesystem>
#include <string>

namespace mscal::io {

/// Expand a leading "~" or "~/..." path prefix to $HOME.
///
/// Rules:
///   - "~"            -> $HOME
///   - "~/something"  -> $HOME/something
///   - "~user/x"      -> unchanged (named-user expansion is not supported)
///   - "folder/~name" -> unchanged ("~" elsewhere is never expanded)
///
/// Uses the HOME environment variable (Linux/macOS). When expansion is
/// requested but HOME is unset or empty, returns an empty path and, if
/// error_message is non-null, stores a clear diagnostic.
std::filesystem::path expand_user_path(const std::string& input,
                                       std::string* error_message = nullptr);

/// Expand a leading "~" (see expand_user_path), resolve a relative path
/// against base_dir, and apply lexically_normal().
///
/// The result is purely lexical: the path does not need to exist (output
/// directories are typically created later), and canonical() is never used.
/// Returns an empty path and sets error_message when tilde expansion was
/// requested but HOME is unavailable, or when input is empty.
std::filesystem::path normalize_user_path(
    const std::string& input,
    const std::filesystem::path& base_dir,
    std::string* error_message = nullptr);

}  // namespace mscal::io
