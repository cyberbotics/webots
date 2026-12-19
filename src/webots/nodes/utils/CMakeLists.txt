file(GLOB SOURCES "*.cpp")
list(REMOVE_ITEM SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/WbVirtualRealityHeadset.cpp")
# WbConcreteNodeFactory.cpp registers the node factory with a static object that nothing references: it is compiled
# into the executable (see src/webots/CMakeLists.txt), otherwise the linker would drop it from this static library.
list(REMOVE_ITEM SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/WbConcreteNodeFactory.cpp")

if(WIN32)
  list(APPEND SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/WbVirtualRealityHeadset.cpp")
endif()

add_library(nodes_utils_lib STATIC ${SOURCES})

target_include_directories(nodes_utils_lib PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_SOURCE_DIR}/src/webots/nodes
  ${CMAKE_SOURCE_DIR}/src/webots/core
  ${CMAKE_SOURCE_DIR}/src/webots/vrml
  ${CMAKE_SOURCE_DIR}/src/webots/util
  ${CMAKE_SOURCE_DIR}/include
)

target_link_libraries(nodes_utils_lib
  PUBLIC
    vrml_lib
    util_lib
    core_lib
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    PkgConfig::OIS
    ode
    wren_lib
    nodes_lib
    app_lib
)

if(WIN32)
  target_link_libraries(nodes_utils_lib PUBLIC PkgConfig::OPENVR)
endif()
