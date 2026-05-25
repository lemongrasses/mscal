#-----------------------------------------------------------------------------
# apps/mscal_gui/CMakeLists.txt — mscal-gui executable (Wave 0a hello window).
#
# Only included when MSCAL_WITH_GUI=ON (gated by the top-level CMakeLists.txt).
# M5f: native workbench shell (mock sessions / summary). Real artifact loading
# arrives in M5g+.
#-----------------------------------------------------------------------------

find_package(glfw3   CONFIG REQUIRED)
find_package(imgui   CONFIG REQUIRED)
find_package(OpenGL         REQUIRED)

add_executable(mscal_gui main.cpp)
set_target_properties(mscal_gui PROPERTIES
  OUTPUT_NAME "mscal-gui"
)

target_include_directories(mscal_gui PRIVATE
  ${CMAKE_SOURCE_DIR}/gui
)

target_link_libraries(mscal_gui
  PRIVATE
    mscal::core
    mscal::capabilities
    mscal::options
    mscal::gui::workbench
    glfw
    imgui::imgui
    OpenGL::GL
)
