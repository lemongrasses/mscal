add_library(mscal_gui_renderers STATIC placeholder.cpp)
add_library(mscal::gui::renderers ALIAS mscal_gui_renderers)
target_link_libraries(mscal_gui_renderers PUBLIC mscal::core PRIVATE mscal::options)
