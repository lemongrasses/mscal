# Wave 0a: GUI subdirectory. Only added when MSCAL_WITH_GUI=ON (gated by the
# top-level CMakeLists.txt). Real widgets / view models / renderers arrive in
# M8 / M9.
add_subdirectory(imgui_app)
add_subdirectory(view_models)
add_subdirectory(panels)
add_subdirectory(widgets)
add_subdirectory(renderers)
