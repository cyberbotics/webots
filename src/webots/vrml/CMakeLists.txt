add_webots_library(vrml_lib)

target_link_libraries(vrml_lib
  PUBLIC
    Qt6::Core
    Qt6::Gui
    maths_lib
    core_lib
)
