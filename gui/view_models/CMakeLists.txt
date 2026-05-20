add_library(mscal_gui_view_models STATIC placeholder.cpp)
add_library(mscal::gui::view_models ALIAS mscal_gui_view_models)
target_link_libraries(mscal_gui_view_models PUBLIC mscal::core PRIVATE mscal::options)
