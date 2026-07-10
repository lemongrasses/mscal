// native_file_dialog.cpp — native open/save/folder dialogs (M6j6).

#include "workbench/native_file_dialog.hpp"

#include <mscal/capabilities.hpp>

#if MSCAL_WITH_NATIVE_FILE_DIALOGS

#include <filesystem>
#include <vector>

#include <nfd.h>

namespace mscal::gui::workbench {
namespace {

// Lazy one-time NFD initialization; NFD_Quit is deferred to
// shutdown_native_file_dialogs() so repeated Browse clicks reuse one backend
// connection and nothing leaks.
struct NfdBackend {
  bool initialized = false;
  bool init_failed = false;
  std::string init_error;
};

NfdBackend& backend() {
  static NfdBackend b;
  return b;
}

bool ensure_initialized() {
  auto& b = backend();
  if (b.initialized) return true;
  if (b.init_failed) return false;
  if (NFD_Init() != NFD_OKAY) {
    const char* err = NFD_GetError();
    b.init_error  = err != nullptr ? err : "NFD_Init failed";
    b.init_failed = true;
    return false;
  }
  b.initialized = true;
  return true;
}

// NFD wants an existing directory as the default location. Accept either a
// directory or a file path (use its parent); otherwise pass none.
std::string effective_default_dir(const std::string& default_path) {
  if (default_path.empty()) return {};
  std::error_code ec;
  const std::filesystem::path p(default_path);
  if (std::filesystem::is_directory(p, ec) && !ec) return default_path;
  const std::filesystem::path parent = p.parent_path();
  if (!parent.empty() && std::filesystem::is_directory(parent, ec) && !ec) {
    return parent.string();
  }
  return {};
}

std::vector<nfdu8filteritem_t> to_nfd_filters(
    std::span<const FileDialogFilter> filters) {
  std::vector<nfdu8filteritem_t> out;
  out.reserve(filters.size());
  for (const auto& f : filters) {
    out.push_back(nfdu8filteritem_t{f.display_name.c_str(),
                                    f.extensions.c_str()});
  }
  return out;
}

FileDialogResult finish_dialog(nfdresult_t rc, nfdu8char_t* out_path) {
  FileDialogResult result;
  if (rc == NFD_OKAY) {
    result.accepted = true;
    result.path     = out_path != nullptr ? out_path : "";
    if (out_path != nullptr) NFD_FreePathU8(out_path);
  } else if (rc == NFD_CANCEL) {
    result.cancelled = true;
  } else {
    const char* err = NFD_GetError();
    result.error = err != nullptr ? err : "native file dialog failed";
  }
  return result;
}

FileDialogResult backend_unavailable_result() {
  FileDialogResult result;
  result.error = "native file dialogs unavailable: " + backend().init_error;
  return result;
}

}  // namespace

bool native_file_dialogs_available() {
  return ensure_initialized();
}

FileDialogResult choose_open_file(std::span<const FileDialogFilter> filters,
                                  const std::string& default_path) {
  if (!ensure_initialized()) return backend_unavailable_result();

  const auto nfd_filters = to_nfd_filters(filters);
  const std::string def  = effective_default_dir(default_path);

  nfdu8char_t* out_path = nullptr;
  const nfdresult_t rc  = NFD_OpenDialogU8(
      &out_path, nfd_filters.empty() ? nullptr : nfd_filters.data(),
      static_cast<nfdfiltersize_t>(nfd_filters.size()),
      def.empty() ? nullptr : def.c_str());
  return finish_dialog(rc, out_path);
}

FileDialogResult choose_save_file(std::span<const FileDialogFilter> filters,
                                  const std::string& default_path,
                                  const std::string& default_name) {
  if (!ensure_initialized()) return backend_unavailable_result();

  const auto nfd_filters = to_nfd_filters(filters);
  const std::string def  = effective_default_dir(default_path);

  nfdu8char_t* out_path = nullptr;
  const nfdresult_t rc  = NFD_SaveDialogU8(
      &out_path, nfd_filters.empty() ? nullptr : nfd_filters.data(),
      static_cast<nfdfiltersize_t>(nfd_filters.size()),
      def.empty() ? nullptr : def.c_str(),
      default_name.empty() ? nullptr : default_name.c_str());
  return finish_dialog(rc, out_path);
}

FileDialogResult choose_folder(const std::string& default_path) {
  if (!ensure_initialized()) return backend_unavailable_result();

  const std::string def = effective_default_dir(default_path);

  nfdu8char_t* out_path = nullptr;
  const nfdresult_t rc  =
      NFD_PickFolderU8(&out_path, def.empty() ? nullptr : def.c_str());
  return finish_dialog(rc, out_path);
}

void shutdown_native_file_dialogs() {
  auto& b = backend();
  if (b.initialized) {
    NFD_Quit();
    b.initialized = false;
  }
}

}  // namespace mscal::gui::workbench

#else  // !MSCAL_WITH_NATIVE_FILE_DIALOGS — manual path entry fallback stub.

namespace mscal::gui::workbench {
namespace {

FileDialogResult disabled_result() {
  FileDialogResult result;
  result.error =
      "native file dialogs are not available in this build "
      "(MSCAL_WITH_NATIVE_FILE_DIALOGS=OFF); type the path manually";
  return result;
}

}  // namespace

bool native_file_dialogs_available() { return false; }

FileDialogResult choose_open_file(std::span<const FileDialogFilter> /*filters*/,
                                  const std::string& /*default_path*/) {
  return disabled_result();
}

FileDialogResult choose_save_file(std::span<const FileDialogFilter> /*filters*/,
                                  const std::string& /*default_path*/,
                                  const std::string& /*default_name*/) {
  return disabled_result();
}

FileDialogResult choose_folder(const std::string& /*default_path*/) {
  return disabled_result();
}

void shutdown_native_file_dialogs() {}

}  // namespace mscal::gui::workbench

#endif  // MSCAL_WITH_NATIVE_FILE_DIALOGS
