// BackendContext — services and identifiers passed to every backend call.
//
// Held by pipelines, populated from the application's startup wiring.
// Backends use it to look up capabilities, learn the workspace directory,
// and reach a (later) shared logger. Phase 1 keeps the logger out of the
// public API; it will be added behind a forward-declared sink in M8.

#pragma once

#include <cstdint>
#include <string>

#include "mscal/calibration/capability_registry.hpp"

namespace mscal {

struct BackendContext {
  // Capabilities is non-owning and must outlive the BackendContext.
  const CapabilityRegistry* capabilities{nullptr};

  // Absolute or workspace-relative directory the backend may write to.
  std::string workspace_dir;

  // RNG seed for any backend that does Monte-Carlo / RANSAC work.
  std::uint64_t rng_seed{0};

  // Free-form run identifier shared by all artifacts of a single run.
  std::string run_id;

  bool has_capability(std::string_view name) const noexcept {
    return capabilities != nullptr && capabilities->has(name);
  }
};

}  // namespace mscal
