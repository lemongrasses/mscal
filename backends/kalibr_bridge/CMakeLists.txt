# Wave 0a placeholder. Kalibr bridge is a Phase 4 cross-check backend and is
# explicitly NOT part of Phase 1. Subdirectory only included when
# MSCAL_WITH_KALIBR_BRIDGE=ON (default OFF).
add_library(mscal_backend_kalibr_bridge STATIC placeholder.cpp)
add_library(mscal::backend::kalibr_bridge ALIAS mscal_backend_kalibr_bridge)
target_link_libraries(mscal_backend_kalibr_bridge PUBLIC mscal::core PRIVATE mscal::options)
