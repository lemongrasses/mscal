add_library(mscal_gui_imgui_app STATIC placeholder.cpp)
add_library(mscal::gui::imgui_app ALIAS mscal_gui_imgui_app)
target_link_libraries(mscal_gui_imgui_app PUBLIC mscal::core PRIVATE mscal::options)
