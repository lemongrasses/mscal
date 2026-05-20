#-----------------------------------------------------------------------------
# apps/mscal_gui/CMakeLists.txt — mscal-gui executable (Wave 0a hello window).
#
# Only included when MSCAL_WITH_GUI=ON (gated by the top-level CMakeLists.txt).
# Wave 0a: open a single empty GLFW window with an ImGui dockspace and exit
# cleanly on close. Real panels arrive in M8 / M9.
#-----------------------------------------------------------------------------

find_package(glfw3   CONFIG REQUIRED)
find_package(imgui   CONFIG REQUIRED)
find_package(OpenGL         REQUIRED)

add_executable(mscal_gui main.cpp)
set_target_properties(mscal_gui PROPERTIES
  OUTPUT_NAME "mscal-gui"
)

target_link_libraries(mscal_gui
  PRIVATE
    mscal::core
    mscal::capabilities
    mscal::options
    glfw
    imgui::imgui
    OpenGL::GL
)
