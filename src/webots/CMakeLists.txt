# Enable PIC globally
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Enable RTTI for C++ and default symbol visibility
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-frtti> -fvisibility=default)
if(WIN32)
  add_compile_definitions(UNICODE _UNICODE)
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-gnu-unique>)
endif()

# Add cmake modules
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(FileUtils)

# Find OIS
find_package(PkgConfig REQUIRED)
pkg_check_modules(OIS REQUIRED IMPORTED_TARGET OIS)

# Add subdirectories
add_subdirectory(app)
add_subdirectory(control)
add_subdirectory(core)
add_subdirectory(editor)
add_subdirectory(engine)
add_subdirectory(gui)
add_subdirectory(maths)
add_subdirectory(nodes)
add_subdirectory(ode)
add_subdirectory(plugins)
add_subdirectory(scene_tree)
add_subdirectory(sound)
add_subdirectory(user_commands)
add_subdirectory(util)
add_subdirectory(vrml)
add_subdirectory(widgets)
add_subdirectory(wren)

# Main executable
add_executable(webots gui/main.cpp nodes/utils/WbConcreteNodeFactory.cpp)
# Export symbols from the executable (equivalent to -rdynamic on Linux) so
# dynamically loaded physics plugins can resolve dWebots* symbols at runtime.
set_target_properties(webots PROPERTIES ENABLE_EXPORTS ON)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  # as in the Makefile build, the executable is started by the bin/webots launcher, which sets up its environment
  set_target_properties(webots PROPERTIES OUTPUT_NAME webots-bin)
endif()

# Link main executable with all components
target_link_libraries(webots
  PRIVATE
    app_lib
    gui_lib
    scene_tree_lib
    editor_lib
    engine_lib
    control_lib
    plugins_lib
    nodes_utils_lib
    nodes_lib
    ode_lib
    wren_lib
    sound_lib
    user_commands_lib
    widgets_lib
    vrml_lib
    core_lib
    maths_lib
    util_lib
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    Qt6::Network
    Qt6::OpenGL
    Qt6::QmlIntegration
    ${OPENGL_LIBRARIES}
)
