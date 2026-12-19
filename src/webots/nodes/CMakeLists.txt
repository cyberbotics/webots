add_subdirectory(utils)
add_webots_library(nodes_lib)

target_include_directories(nodes_lib
  PUBLIC
    ${STB_INCLUDE_DIR}
)

target_link_libraries(nodes_lib
  PUBLIC
    core_lib
    vrml_lib
    ${CMAKE_DL_LIBS}
)
