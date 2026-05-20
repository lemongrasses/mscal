add_library(mscal_gui_panels STATIC placeholder.cpp)
add_library(mscal::gui::panels ALIAS mscal_gui_panels)
target_link_libraries(mscal_gui_panels PUBLIC mscal::core PRIVATE mscal::options)
