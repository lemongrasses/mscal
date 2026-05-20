add_library(mscal_gui_widgets STATIC placeholder.cpp)
add_library(mscal::gui::widgets ALIAS mscal_gui_widgets)
target_link_libraries(mscal_gui_widgets PUBLIC mscal::core PRIVATE mscal::options)
