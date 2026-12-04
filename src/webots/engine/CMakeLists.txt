add_webots_library(engine_lib)

target_link_libraries(engine_lib
  PUBLIC
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    core_lib
    nodes_lib
    ode_lib
    vrml_lib
)
