# CMake build of Webots, not officially supported: the official build is the Makefile one, which is used for the
# releases and in the CI test suites. This build is contributed and maintained by Kreijstal
# (https://github.com/Kreijstal): please report problems with it to Kreijstal.
#
# It builds Webots against the libraries of the system (Linux, or MSYS2 UCRT64 on Windows; no macOS; no Java), outside
# of the source tree, and installs it in the usual <prefix>/bin, share, lib and include folders, which is what Linux
# distributions and package managers need. The controllers, plugins and libraries of the projects are still built with
# their Makefiles.

cmake_minimum_required(VERSION 3.18)
project(webots)

include(GNUInstallDirs)

option(
  WEBOTS_PACKAGE_BUILD
  "Build bundled project controllers and libraries for inclusion in a binary package"
  OFF
)

# Handle dynamic loading library
if(WIN32)
  find_package(dlfcn-win32 REQUIRED)
  set(CMAKE_DL_LIBS dlfcn-win32::dl)
endif()

message(STATUS "Install prefix: ${CMAKE_INSTALL_PREFIX}")
message(STATUS "The CMake build of Webots is not officially supported: the official build uses the Makefiles")

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find Qt6 components
find_package(Qt6 REQUIRED COMPONENTS
  Core
  Gui
  OpenGL
  Qml
  QmlIntegration
  PrintSupport
  Widgets
  Xml
  OpenGLWidgets
  WebSockets
  Test
  Network
)

file(READ "${CMAKE_SOURCE_DIR}/resources/version.txt" WEBOTS_VERSION)
string(STRIP "${WEBOTS_VERSION}" WEBOTS_VERSION)

file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/pkgconfig-install")
string(REPLACE "/" ";" WEBOTS_INSTALL_LIBDIR_PARTS "${CMAKE_INSTALL_LIBDIR}")
list(LENGTH WEBOTS_INSTALL_LIBDIR_PARTS WEBOTS_INSTALL_LIBDIR_DEPTH)
math(EXPR WEBOTS_PC_PREFIX_PARENT_COUNT "${WEBOTS_INSTALL_LIBDIR_DEPTH} + 1")
set(WEBOTS_PC_PREFIX_FROM_PCFILEDIR "")
foreach(_ RANGE 1 ${WEBOTS_PC_PREFIX_PARENT_COUNT})
  string(APPEND WEBOTS_PC_PREFIX_FROM_PCFILEDIR "/..")
endforeach()
set(WEBOTS_PC_PREFIX "\${pcfiledir}${WEBOTS_PC_PREFIX_FROM_PCFILEDIR}")
set(WEBOTS_PC_EXEC_PREFIX "\${prefix}")
set(WEBOTS_PC_LIBDIR "\${pcfiledir}/../webots")
set(WEBOTS_PC_INCLUDEDIR "\${prefix}/${CMAKE_INSTALL_INCLUDEDIR}/webots")
set(WEBOTS_PC_CONTROLLER_C_INCLUDEDIR "\${includedir}/controller/c")
set(WEBOTS_PC_CONTROLLER_CPP_INCLUDEDIR "\${includedir}/controller/cpp")
set(WEBOTS_PC_PHYSICS_OBJECT
  "\${prefix}/${CMAKE_INSTALL_DATADIR}/webots/resources/projects/plugins/physics/physics.o")
configure_file(
  "${CMAKE_SOURCE_DIR}/scripts/webots-controller.pc.in"
  "${CMAKE_BINARY_DIR}/pkgconfig-install/webots-controller.pc"
  @ONLY
)
configure_file(
  "${CMAKE_SOURCE_DIR}/scripts/webots-cpp-controller.pc.in"
  "${CMAKE_BINARY_DIR}/pkgconfig-install/webots-cpp-controller.pc"
  @ONLY
)
configure_file(
  "${CMAKE_SOURCE_DIR}/scripts/webots-ode.pc.in"
  "${CMAKE_BINARY_DIR}/pkgconfig-install/webots-ode.pc"
  @ONLY
)

# Find other required packages
find_package(OpenAL REQUIRED)
find_package(OpenGL REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(Freetype REQUIRED)
find_package(assimp REQUIRED)
if(WIN32)
  pkg_check_modules(OPENVR REQUIRED IMPORTED_TARGET openvr)
endif()

# Include external dependencies
include(src/webots/cmake/ExternalDependencies.cmake)

# Installation rules
install(DIRECTORY resources/
  DESTINATION ${CMAKE_INSTALL_DATADIR}/webots/resources
  USE_SOURCE_PERMISSIONS
  PATTERN ".gitkeep" EXCLUDE
  PATTERN "*.user" EXCLUDE
  PATTERN "*.lock" EXCLUDE
  PATTERN "build" EXCLUDE
  PATTERN "*.d" EXCLUDE
  PATTERN "*.o" EXCLUDE
)

install(DIRECTORY projects/
  DESTINATION ${CMAKE_INSTALL_DATADIR}/webots/projects
  USE_SOURCE_PERMISSIONS
  PATTERN ".gitkeep" EXCLUDE
  PATTERN "*.user" EXCLUDE
  PATTERN "*.lock" EXCLUDE
  # Keep editable sources and final controller binaries together, but do not
  # package compiler intermediates.  A relocated sample can therefore run
  # immediately and will create a fresh build directory when edited.
  PATTERN "build" EXCLUDE
  PATTERN "*.d" EXCLUDE
  PATTERN "*.o" EXCLUDE
)

install(DIRECTORY include/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/webots
)

# Build the physics plugin support object required by resources/make/sdk.mk
# (the resources/ install excludes stale *.o files from the source tree).
set(WEBOTS_PHYSICS_OBJECT_DIR "${CMAKE_BINARY_DIR}/resources/projects/plugins/physics")
set(WEBOTS_PHYSICS_OBJECT "${WEBOTS_PHYSICS_OBJECT_DIR}/physics.o")
set(WEBOTS_PHYSICS_OBJECT_FLAGS -c -O3)
if(NOT WIN32)
  list(APPEND WEBOTS_PHYSICS_OBJECT_FLAGS -fPIC)
endif()
add_custom_command(
  OUTPUT "${WEBOTS_PHYSICS_OBJECT}"
  COMMAND ${CMAKE_COMMAND} -E make_directory "${WEBOTS_PHYSICS_OBJECT_DIR}"
  COMMAND ${CMAKE_C_COMPILER} ${WEBOTS_PHYSICS_OBJECT_FLAGS}
    "${CMAKE_SOURCE_DIR}/resources/projects/plugins/physics/physics.c"
    "-I${CMAKE_SOURCE_DIR}/include"
    "-I${CMAKE_SOURCE_DIR}/include/ode"
    -o "${WEBOTS_PHYSICS_OBJECT}"
  DEPENDS
    "${CMAKE_SOURCE_DIR}/resources/projects/plugins/physics/physics.c"
    "${CMAKE_SOURCE_DIR}/include/plugins/physics.h"
  COMMENT "Building physics plugin support object"
)
add_custom_target(webots_physics_plugin_object ALL DEPENDS "${WEBOTS_PHYSICS_OBJECT}")
install(FILES "${WEBOTS_PHYSICS_OBJECT}"
  DESTINATION ${CMAKE_INSTALL_DATADIR}/webots/resources/projects/plugins/physics
)

# Add subdirectories
add_subdirectory(src)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  file(RELATIVE_PATH WEBOTS_BIN_TO_LIB_DIR
    "${CMAKE_INSTALL_FULL_BINDIR}" "${CMAKE_INSTALL_FULL_LIBDIR}/webots")
  set_property(TARGET webots APPEND PROPERTY INSTALL_RPATH "$ORIGIN/${WEBOTS_BIN_TO_LIB_DIR}")
  set_property(TARGET CppController APPEND PROPERTY INSTALL_RPATH "$ORIGIN")
endif()

# Let the simulator find its resources and the controller SDK in the install directories (see WbStandardPaths.cpp)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" OR WIN32)
  if(WIN32)
    set(WEBOTS_CONTROLLER_LIB_INSTALL_RELDIR "${CMAKE_INSTALL_BINDIR}")
  else()
    set(WEBOTS_CONTROLLER_LIB_INSTALL_RELDIR "${CMAKE_INSTALL_LIBDIR}/webots")
  endif()
  set(WEBOTS_CONTROLLER_LIB_INSTALL_DIR "${CMAKE_INSTALL_PREFIX}/${WEBOTS_CONTROLLER_LIB_INSTALL_RELDIR}")
  file(RELATIVE_PATH WEBOTS_PACKAGE_HOME_DIR
    "${CMAKE_INSTALL_FULL_BINDIR}" "${CMAKE_INSTALL_FULL_DATADIR}/webots")
  file(RELATIVE_PATH WEBOTS_PACKAGE_CONTROLLER_LIB_DIR
    "${CMAKE_INSTALL_FULL_DATADIR}/webots" "${WEBOTS_CONTROLLER_LIB_INSTALL_DIR}")
  target_compile_definitions(core_lib PRIVATE
    WEBOTS_PACKAGE_HOME_DIR="${WEBOTS_PACKAGE_HOME_DIR}"
    WEBOTS_PACKAGE_CONTROLLER_LIB_DIR="${WEBOTS_PACKAGE_CONTROLLER_LIB_DIR}")
endif()

# Install main executable
install(TARGETS webots
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  BUNDLE DESTINATION .
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  # The launcher of the Makefile build, src/webots/launcher/webots-linux.sh, adapted to the install directories
  file(READ "${CMAKE_SOURCE_DIR}/src/webots/launcher/webots-linux.sh" WEBOTS_LAUNCHER)
  foreach(_replacement
      "\"$webots_home/bin/webots-bin\"|\"$webots_home/webots-bin\""
      "\"$webots_home/lib/webots\"|\"$webots_home/${WEBOTS_BIN_TO_LIB_DIR}\""
      "\"$webots_home\"/resources/icons|\"$webots_home\"/${WEBOTS_PACKAGE_HOME_DIR}/resources/icons")
    string(REPLACE "|" ";" _pair "${_replacement}")
    list(GET _pair 0 _from)
    list(GET _pair 1 _to)
    string(FIND "${WEBOTS_LAUNCHER}" "${_from}" _found)
    if(_found EQUAL -1)
      message(FATAL_ERROR "${_from} not found in src/webots/launcher/webots-linux.sh")
    endif()
    string(REPLACE "${_from}" "${_to}" WEBOTS_LAUNCHER "${WEBOTS_LAUNCHER}")
  endforeach()
  file(WRITE "${CMAKE_BINARY_DIR}/launcher/webots" "${WEBOTS_LAUNCHER}")
  install(PROGRAMS "${CMAKE_BINARY_DIR}/launcher/webots" DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# Install libraries
install(TARGETS Controller CppController
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/webots
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/webots
)

# The Python modules, in the python folder next to the controller libraries, where Webots points PYTHONPATH and where
# the modules look for the libraries
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" OR WIN32)
  install(DIRECTORY lib/controller/python/
    DESTINATION ${WEBOTS_CONTROLLER_LIB_INSTALL_RELDIR}/python
    FILES_MATCHING PATTERN "*.py"
  )
endif()

set(WEBOTS_SAMPLE_CONTROLLER_ENV
  WEBOTS_HOME=${CMAKE_SOURCE_DIR}
  WEBOTS_CONTROLLER_LIB_PATH=${CMAKE_BINARY_DIR}/controller_libs
  WEBOTS_LIB_PATH=${CMAKE_BINARY_DIR}/src/ode
  WEBOTS_CONTROLLER_C_LIB=${CMAKE_BINARY_DIR}/src/controller/c/libController.so
  WEBOTS_CONTROLLER_CPP_LIB=${CMAKE_BINARY_DIR}/src/controller/cpp/libCppController.so
  WEBOTS_DISABLE_JAVA=1
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  # the generic robot window plugin finds its library in the install directories
  file(RELATIVE_PATH WEBOTS_GENERIC_WINDOW_RPATH_REL
    "${CMAKE_INSTALL_FULL_DATADIR}/webots/resources/projects/plugins/robot_windows/generic"
    "${CMAKE_INSTALL_FULL_LIBDIR}/webots")
  list(APPEND WEBOTS_SAMPLE_CONTROLLER_ENV
    WEBOTS_GENERIC_WINDOW_RPATH_REL=${WEBOTS_GENERIC_WINDOW_RPATH_REL}
  )
endif()
if(WEBOTS_PACKAGE_BUILD)
  # rebuild the controllers and plugins of the source tree from scratch, so that no stale binary gets installed
  list(APPEND WEBOTS_SAMPLE_CONTROLLER_ENV WEBOTS_CLEAN_DISTRIBUTABLE_TARGETS=1)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    list(APPEND WEBOTS_SAMPLE_CONTROLLER_ENV WEBOTS_PACKAGE_BUILD=1)
  endif()
endif()

if(WIN32)
  find_program(WEBOTS_BASH_EXECUTABLE bash REQUIRED)
  set(WEBOTS_MSYS_PREFIX "/ucrt64")
  if(DEFINED ENV{MSYSTEM_PREFIX} AND NOT "$ENV{MSYSTEM_PREFIX}" STREQUAL "")
    set(WEBOTS_MSYS_PREFIX "$ENV{MSYSTEM_PREFIX}")
  endif()
  list(REMOVE_ITEM WEBOTS_SAMPLE_CONTROLLER_ENV
    WEBOTS_CONTROLLER_C_LIB=${CMAKE_BINARY_DIR}/src/controller/c/libController.so
    WEBOTS_CONTROLLER_CPP_LIB=${CMAKE_BINARY_DIR}/src/controller/cpp/libCppController.so
  )
  list(APPEND WEBOTS_SAMPLE_CONTROLLER_ENV
    WEBOTS_CONTROLLER_C_LIB=${CMAKE_BINARY_DIR}/src/controller/c/libController.dll.a
    WEBOTS_CONTROLLER_CPP_LIB=${CMAKE_BINARY_DIR}/src/controller/cpp/libCppController.dll.a
    WEBOTS_CONTROLLER_C_RUNTIME=${CMAKE_BINARY_DIR}/src/controller/c/Controller.dll
    WEBOTS_CONTROLLER_CPP_RUNTIME=${CMAKE_BINARY_DIR}/src/controller/cpp/CppController.dll
    "PKG_CONFIG_PATH=${WEBOTS_MSYS_PREFIX}/lib/pkgconfig:${WEBOTS_MSYS_PREFIX}/share/pkgconfig"
    WEBOTS_QT_VERSION=6
    WEBOTS_QT_INCLUDE_DIR=${WEBOTS_MSYS_PREFIX}/include/qt6
    WEBOTS_QT_LIB_DIR=${WEBOTS_MSYS_PREFIX}/lib
    "WEBOTS_QT_LIBRARIES=-lQt6Core -lQt6Gui -lQt6Widgets"
    "WEBOTS_QT_CORE_LIBRARIES=-lQt6Core"
    WEBOTS_QT_MOC=${WEBOTS_MSYS_PREFIX}/share/qt6/bin/moc.exe
  )
  if(WEBOTS_PACKAGE_BUILD)
    list(APPEND WEBOTS_SAMPLE_CONTROLLER_ENV WEBOTS_SKIP_CROSS_COMPILATION=1)
  endif()
  set(WEBOTS_BUILD_CONTROLLERS_TOOLCHAIN
    MSYSTEM=UCRT64
    PATH=${WEBOTS_MSYS_PREFIX}/bin:/usr/bin
    CC=gcc
    CXX=g++
  )
  set(WEBOTS_BUILD_CONTROLLERS_COMMAND ${WEBOTS_BASH_EXECUTABLE} ${CMAKE_SOURCE_DIR}/scripts/build_controllers.sh)
else()
  get_target_property(WEBOTS_QT6_CORE_INCLUDE_DIRS Qt6::Core INTERFACE_INCLUDE_DIRECTORIES)
  set(WEBOTS_QT6_INCLUDE_DIR "")
  if(WEBOTS_QT6_CORE_INCLUDE_DIRS)
    foreach(_dir IN LISTS WEBOTS_QT6_CORE_INCLUDE_DIRS)
      if(IS_DIRECTORY "${_dir}/QtCore")
        set(WEBOTS_QT6_INCLUDE_DIR "${_dir}")
        break()
      endif()
    endforeach()
  endif()
  list(APPEND WEBOTS_SAMPLE_CONTROLLER_ENV
    WEBOTS_QT_VERSION=6
    WEBOTS_QT_LIB_DIR=$<TARGET_FILE_DIR:Qt6::Core>
    WEBOTS_QT_MOC=$<TARGET_FILE:Qt6::moc>
  )
  if(WEBOTS_QT6_INCLUDE_DIR)
    list(APPEND WEBOTS_SAMPLE_CONTROLLER_ENV
      WEBOTS_QT_INCLUDE_DIR=${WEBOTS_QT6_INCLUDE_DIR}
    )
  endif()
  set(WEBOTS_BUILD_CONTROLLERS_TOOLCHAIN)
  set(WEBOTS_BUILD_CONTROLLERS_COMMAND ${CMAKE_SOURCE_DIR}/scripts/build_controllers.sh)
endif()

add_custom_target(webots_controller_sdk
  DEPENDS Controller CppController ode webots_physics_plugin_object
  COMMENT "Building Webots controller SDK libraries"
)

# The libraries that Webots needs at run time and that the Makefiles build: the generic robot window, and the vehicle
# libraries used by the car and driver controllers
add_custom_target(webots_runtime_libraries ALL
  COMMAND ${CMAKE_COMMAND} -E env
    ${WEBOTS_SAMPLE_CONTROLLER_ENV}
    ${WEBOTS_BUILD_CONTROLLERS_TOOLCHAIN}
    WEBOTS_CONTROLLERS_STRICT=1
    ${WEBOTS_BUILD_CONTROLLERS_COMMAND}
      resources/projects/libraries/generic_robot_window
      resources/projects/plugins/robot_windows/generic
      projects/default/libraries/vehicle
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  COMMENT "Building the generic robot window and the vehicle libraries"
)
add_dependencies(webots_runtime_libraries webots_controller_sdk)

# resources/proto-list.xml lists the PROTO files of the projects folder, as in the Makefile build
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_custom_target(webots_proto_list ALL
  COMMAND ${CMAKE_COMMAND} -E env WEBOTS_HOME=${CMAKE_SOURCE_DIR}
    ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/scripts/packaging/generate_proto_list.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  COMMENT "Generating resources/proto-list.xml"
)

add_custom_target(webots_sample_controllers
  COMMAND ${CMAKE_COMMAND} -E env
    ${WEBOTS_SAMPLE_CONTROLLER_ENV}
    ${WEBOTS_BUILD_CONTROLLERS_TOOLCHAIN}
    ${WEBOTS_BUILD_CONTROLLERS_COMMAND}
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  COMMENT "Building Makefile-based controllers in projects and resources"
)
add_dependencies(webots_sample_controllers webots_controller_sdk)

set(WEBOTS_SAMPLE_CONTROLLERS_STRICT_ALL)
if(WEBOTS_PACKAGE_BUILD)
  set(WEBOTS_SAMPLE_CONTROLLERS_STRICT_ALL ALL)
endif()

add_custom_target(webots_sample_controllers_strict ${WEBOTS_SAMPLE_CONTROLLERS_STRICT_ALL}
  COMMAND ${CMAKE_COMMAND} -E env
    ${WEBOTS_SAMPLE_CONTROLLER_ENV}
    ${WEBOTS_BUILD_CONTROLLERS_TOOLCHAIN}
    WEBOTS_CONTROLLERS_STRICT=1
    ${WEBOTS_BUILD_CONTROLLERS_COMMAND}
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  COMMENT "Building Makefile-based controllers in projects and resources with strict failure handling"
)
add_dependencies(webots_sample_controllers_strict webots_controller_sdk)

if(WEBOTS_PACKAGE_BUILD)
  message(STATUS "Package build: bundled project controllers and libraries will be built")
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  install(FILES
    "${CMAKE_BINARY_DIR}/controller_libs/libcar.so"
    "${CMAKE_BINARY_DIR}/controller_libs/libdriver.so"
    "${CMAKE_BINARY_DIR}/controller_libs/libCppCar.so"
    "${CMAKE_BINARY_DIR}/controller_libs/libCppDriver.so"
    "${CMAKE_BINARY_DIR}/controller_libs/libgeneric_robot_window.so"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/webots
  )
elseif(WIN32)
  install(FILES
    "${CMAKE_BINARY_DIR}/controller_libs/car.dll"
    "${CMAKE_BINARY_DIR}/controller_libs/driver.dll"
    "${CMAKE_BINARY_DIR}/controller_libs/CppCar.dll"
    "${CMAKE_BINARY_DIR}/controller_libs/CppDriver.dll"
    "${CMAKE_BINARY_DIR}/controller_libs/generic_robot_window.dll"
    DESTINATION ${CMAKE_INSTALL_BINDIR}
  )
  install(FILES
    "${CMAKE_BINARY_DIR}/controller_libs/car.lib"
    "${CMAKE_BINARY_DIR}/controller_libs/driver.lib"
    "${CMAKE_BINARY_DIR}/controller_libs/CppCar.lib"
    "${CMAKE_BINARY_DIR}/controller_libs/CppDriver.lib"
    "${CMAKE_BINARY_DIR}/controller_libs/generic_robot_window.lib"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/webots
  )
endif()

install(FILES
  "${CMAKE_BINARY_DIR}/pkgconfig-install/webots-controller.pc"
  "${CMAKE_BINARY_DIR}/pkgconfig-install/webots-cpp-controller.pc"
  "${CMAKE_BINARY_DIR}/pkgconfig-install/webots-ode.pc"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/pkgconfig
)

# Webots run from the build folder: build/dev is laid out like an installation, with links to the projects, resources,
# header files and Python modules of the source folder and copies of the binaries, so that Webots and the Makefiles find
# everything from a single root, as in an installation (see WbStandardPaths.cpp and resources/make/flags.mk). The
# webots-dev script runs Webots or a command from there.
if((CMAKE_SYSTEM_NAME STREQUAL "Linux" OR WIN32) AND NOT IS_ABSOLUTE "${CMAKE_INSTALL_BINDIR}"
   AND NOT IS_ABSOLUTE "${CMAKE_INSTALL_LIBDIR}" AND NOT IS_ABSOLUTE "${CMAKE_INSTALL_DATADIR}"
   AND NOT IS_ABSOLUTE "${CMAKE_INSTALL_INCLUDEDIR}")
  set(WEBOTS_DEV_PREFIX "${CMAKE_BINARY_DIR}/dev")
  set(WEBOTS_DEV_BIN_DIR "${WEBOTS_DEV_PREFIX}/${CMAKE_INSTALL_BINDIR}")
  set(WEBOTS_DEV_LIB_DIR "${WEBOTS_DEV_PREFIX}/${CMAKE_INSTALL_LIBDIR}/webots")
  set(WEBOTS_DEV_CONTROLLER_LIB_DIR "${WEBOTS_DEV_PREFIX}/${WEBOTS_CONTROLLER_LIB_INSTALL_RELDIR}")
  set(WEBOTS_DEV_HOME "${WEBOTS_DEV_PREFIX}/${CMAKE_INSTALL_DATADIR}/webots")
  file(MAKE_DIRECTORY "${WEBOTS_DEV_BIN_DIR}" "${WEBOTS_DEV_LIB_DIR}" "${WEBOTS_DEV_HOME}"
    "${WEBOTS_DEV_PREFIX}/${CMAKE_INSTALL_INCLUDEDIR}")

  # directory links: symbolic links, or junctions on Windows, which need no privilege
  function(webots_dev_link target link)
    if(EXISTS "${link}" OR IS_SYMLINK "${link}")
      return()
    endif()
    if(WIN32)
      file(TO_NATIVE_PATH "${link}" _link)
      file(TO_NATIVE_PATH "${target}" _target)
      execute_process(COMMAND cmd /c mklink /J "${_link}" "${_target}" OUTPUT_QUIET RESULT_VARIABLE _result)
      if(NOT _result EQUAL 0)
        message(WARNING "Could not link ${link} to ${target}")
      endif()
    else()
      file(CREATE_LINK "${target}" "${link}" SYMBOLIC)
    endif()
  endfunction()
  webots_dev_link("${CMAKE_SOURCE_DIR}/projects" "${WEBOTS_DEV_HOME}/projects")
  # the resources folder holds the PicoTTS languages too: links to its folders and copies of its files
  file(MAKE_DIRECTORY "${WEBOTS_DEV_HOME}/resources")
  file(GLOB WEBOTS_DEV_RESOURCES CONFIGURE_DEPENDS LIST_DIRECTORIES true "${CMAKE_SOURCE_DIR}/resources/*")
  set(WEBOTS_DEV_RESOURCE_FILES "${CMAKE_SOURCE_DIR}/resources/proto-list.xml")
  foreach(_resource IN LISTS WEBOTS_DEV_RESOURCES)
    get_filename_component(_name "${_resource}" NAME)
    if(IS_DIRECTORY "${_resource}")
      webots_dev_link("${_resource}" "${WEBOTS_DEV_HOME}/resources/${_name}")
    elseif(NOT _name STREQUAL "proto-list.xml")
      list(APPEND WEBOTS_DEV_RESOURCE_FILES "${_resource}")
    endif()
  endforeach()
  if(DEFINED PICOTTS_PREFIX)
    file(MAKE_DIRECTORY "${WEBOTS_DEV_HOME}/resources/pico")
    webots_dev_link("${PICOTTS_PREFIX}/share/pico/lang" "${WEBOTS_DEV_HOME}/resources/pico/lang")
  endif()
  webots_dev_link("${CMAKE_SOURCE_DIR}/include" "${WEBOTS_DEV_PREFIX}/${CMAKE_INSTALL_INCLUDEDIR}/webots")
  webots_dev_link("${CMAKE_SOURCE_DIR}/lib/controller/python" "${WEBOTS_DEV_CONTROLLER_LIB_DIR}/python")

  # the pkg-config files of an installation, but with the physics plugin object of the build folder, as the resources
  # folder is the one of the source folder
  set(WEBOTS_PC_PHYSICS_OBJECT "${WEBOTS_PHYSICS_OBJECT}")
  foreach(_package webots-controller webots-cpp-controller webots-ode)
    configure_file("${CMAKE_SOURCE_DIR}/scripts/${_package}.pc.in"
      "${WEBOTS_DEV_PREFIX}/${CMAKE_INSTALL_LIBDIR}/pkgconfig/${_package}.pc" @ONLY)
  endforeach()

  if(WIN32)
    set(WEBOTS_DEV_PATH_ENVIRONMENT_VARIABLE "PATH")
    set(WEBOTS_DEV_QT_QPA_PLATFORM "")
    set(WEBOTS_DEV_EXECUTABLE "${WEBOTS_DEV_BIN_DIR}/webots.exe")
    set(WEBOTS_DEV_COPIES
      COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:webots> $<TARGET_FILE:Controller>
        $<TARGET_FILE:CppController> $<TARGET_FILE:ode>
        "${CMAKE_BINARY_DIR}/controller_libs/car.dll" "${CMAKE_BINARY_DIR}/controller_libs/driver.dll"
        "${CMAKE_BINARY_DIR}/controller_libs/CppCar.dll" "${CMAKE_BINARY_DIR}/controller_libs/CppDriver.dll"
        "${CMAKE_BINARY_DIR}/controller_libs/generic_robot_window.dll" "${WEBOTS_DEV_BIN_DIR}"
      COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_LINKER_FILE:Controller>
        $<TARGET_LINKER_FILE:CppController> $<TARGET_LINKER_FILE:ode>
        "${CMAKE_BINARY_DIR}/controller_libs/car.lib" "${CMAKE_BINARY_DIR}/controller_libs/driver.lib"
        "${CMAKE_BINARY_DIR}/controller_libs/CppCar.lib" "${CMAKE_BINARY_DIR}/controller_libs/CppDriver.lib"
        "${CMAKE_BINARY_DIR}/controller_libs/generic_robot_window.lib" "${WEBOTS_DEV_LIB_DIR}"
    )
    if(DEFINED PICOTTS_PREFIX)
      list(APPEND WEBOTS_DEV_COPIES
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${PICOTTS_LIBRARY}" "${WEBOTS_DEV_BIN_DIR}")
    endif()
    file(TO_NATIVE_PATH "${WEBOTS_DEV_BIN_DIR}" WEBOTS_DEV_CMD_PATH)
    configure_file("${CMAKE_SOURCE_DIR}/scripts/webots-dev.cmd.in" "${CMAKE_BINARY_DIR}/webots-dev.cmd" @ONLY)
  else()
    set(WEBOTS_DEV_PATH_ENVIRONMENT_VARIABLE "LD_LIBRARY_PATH")
    set(WEBOTS_DEV_QT_QPA_PLATFORM "xcb")
    set(WEBOTS_DEV_EXECUTABLE "${WEBOTS_DEV_BIN_DIR}/webots")
    execute_process(COMMAND chmod +x "${CMAKE_BINARY_DIR}/launcher/webots")
    set(WEBOTS_DEV_COPIES
      COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:webots> "${CMAKE_BINARY_DIR}/launcher/webots"
        "${WEBOTS_DEV_BIN_DIR}"
      COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:Controller> $<TARGET_FILE:CppController>
        $<TARGET_FILE:ode> "${CMAKE_BINARY_DIR}/controller_libs/libcar.so"
        "${CMAKE_BINARY_DIR}/controller_libs/libdriver.so" "${CMAKE_BINARY_DIR}/controller_libs/libCppCar.so"
        "${CMAKE_BINARY_DIR}/controller_libs/libCppDriver.so"
        "${CMAKE_BINARY_DIR}/controller_libs/libgeneric_robot_window.so" "${WEBOTS_DEV_LIB_DIR}"
    )
  endif()
  add_custom_target(webots_dev ALL
    ${WEBOTS_DEV_COPIES}
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${WEBOTS_DEV_RESOURCE_FILES} "${WEBOTS_DEV_HOME}/resources"
    COMMENT "Updating the Webots of the build folder in ${WEBOTS_DEV_PREFIX}"
  )
  add_dependencies(webots_dev webots webots_runtime_libraries webots_physics_plugin_object webots_proto_list)

  configure_file("${CMAKE_SOURCE_DIR}/scripts/webots-dev-env.sh.in" "${CMAKE_BINARY_DIR}/webots-dev-env.sh" @ONLY)
  configure_file("${CMAKE_SOURCE_DIR}/scripts/webots-dev.in" "${CMAKE_BINARY_DIR}/webots-dev" @ONLY)
  if(NOT WIN32)
    execute_process(COMMAND chmod +x "${CMAKE_BINARY_DIR}/webots-dev")
  endif()
endif()
