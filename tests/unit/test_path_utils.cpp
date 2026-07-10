// test_path_utils.cpp — M6j6 user path expansion / normalization tests.
//
// Guards the "./~" regression: a leading "~" typed into a GUI path field must
// expand to $HOME and never produce a literal repo-local "~" directory.

#include "mscal/io/path_utils.hpp"

#include "check_macros.hpp"

#include <cstdlib>
#include <filesystem>
#include <string>

namespace {

using mscal::io::expand_user_path;
using mscal::io::normalize_user_path;

// Save/restore HOME so tests can exercise the unset-HOME error path.
struct HomeGuard {
  std::string saved;
  bool        had = false;
  HomeGuard() {
    const char* h = std::getenv("HOME");
    if (h != nullptr) {
      saved = h;
      had   = true;
    }
  }
  ~HomeGuard() {
    if (had) {
      ::setenv("HOME", saved.c_str(), 1);
    } else {
      ::unsetenv("HOME");
    }
  }
};

void test_tilde_expands_to_home() {
  HomeGuard guard;
  ::setenv("HOME", "/home/testuser", 1);

  std::string err;
  MSCAL_CHECK_EQ(expand_user_path("~", &err).string(), "/home/testuser");
  MSCAL_CHECK(err.empty());
  MSCAL_CHECK_EQ(expand_user_path("~/mscal_test", &err).string(),
           "/home/testuser/mscal_test");
  MSCAL_CHECK(err.empty());
  MSCAL_CHECK_EQ(expand_user_path("~/a/b/c.yaml", &err).string(),
           "/home/testuser/a/b/c.yaml");
  MSCAL_CHECK(err.empty());
}

void test_embedded_tilde_not_expanded() {
  HomeGuard guard;
  ::setenv("HOME", "/home/testuser", 1);

  std::string err;
  MSCAL_CHECK_EQ(expand_user_path("folder/~name", &err).string(), "folder/~name");
  MSCAL_CHECK(err.empty());
  MSCAL_CHECK_EQ(expand_user_path("/data/~backup", &err).string(), "/data/~backup");
  MSCAL_CHECK(err.empty());
  // Named-user expansion ("~user") is intentionally unsupported.
  MSCAL_CHECK_EQ(expand_user_path("~otheruser/x", &err).string(), "~otheruser/x");
  MSCAL_CHECK(err.empty());
}

void test_home_unavailable_is_error() {
  HomeGuard guard;
  ::unsetenv("HOME");

  std::string err;
  const auto p = expand_user_path("~/mscal_test", &err);
  MSCAL_CHECK(p.empty());
  MSCAL_CHECK(!err.empty());

  std::string norm_err;
  const auto n = normalize_user_path("~/mscal_test", "/base", &norm_err);
  MSCAL_CHECK(n.empty());
  MSCAL_CHECK(!norm_err.empty());
}

void test_normalize_relative_against_base() {
  HomeGuard guard;
  ::setenv("HOME", "/home/testuser", 1);

  std::string err;
  MSCAL_CHECK_EQ(normalize_user_path("out/detect", "/work/repo", &err).string(),
           "/work/repo/out/detect");
  MSCAL_CHECK(err.empty());
  MSCAL_CHECK_EQ(normalize_user_path("./a/../b", "/work/repo", &err).string(),
           "/work/repo/b");
  MSCAL_CHECK(err.empty());
  // Absolute paths ignore base_dir.
  MSCAL_CHECK_EQ(normalize_user_path("/abs/x/./y", "/work/repo", &err).string(),
           "/abs/x/y");
  MSCAL_CHECK(err.empty());
}

void test_normalize_preserves_nonexisting_output_path() {
  HomeGuard guard;
  ::setenv("HOME", "/home/testuser", 1);

  std::string err;
  const auto p = normalize_user_path(
      "~/definitely/not/existing/output_dir", "/work/repo", &err);
  MSCAL_CHECK(err.empty());
  MSCAL_CHECK_EQ(p.string(), "/home/testuser/definitely/not/existing/output_dir");
  // Lexical only: no filesystem access, non-existing paths stay representable.
  MSCAL_CHECK(!std::filesystem::exists(p));
}

void test_no_repo_local_tilde_directory() {
  HomeGuard guard;
  ::setenv("HOME", "/home/testuser", 1);

  // The original bug: "~/mscal_test" treated as a relative path created a
  // literal "./~" directory in the repository. After normalization the
  // result must live under HOME and contain no "~" component.
  std::string err;
  const auto p = normalize_user_path("~/mscal_test", "/work/repo", &err);
  MSCAL_CHECK(err.empty());
  MSCAL_CHECK_EQ(p.string(), "/home/testuser/mscal_test");
  for (const auto& part : p) {
    MSCAL_CHECK(part.string() != "~");
  }

  // Empty input is rejected instead of producing a surprising path.
  const auto e = normalize_user_path("", "/work/repo", &err);
  MSCAL_CHECK(e.empty());
  MSCAL_CHECK(!err.empty());
}

}  // namespace

int main() {
  test_tilde_expands_to_home();
  test_embedded_tilde_not_expanded();
  test_home_unavailable_is_error();
  test_normalize_relative_against_base();
  test_normalize_preserves_nonexisting_output_path();
  test_no_repo_local_tilde_directory();
  MSCAL_TEST_REPORT("unit_path_utils");
}
