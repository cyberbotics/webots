# Helper function to create a Webots internal static library with standard settings
function(add_webots_library LIB_NAME)
  file(GLOB ALL_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")

  # Exclude executable entry point from library targets
  list(FILTER ALL_SOURCES EXCLUDE REGEX "/main\\.cpp$")

  # Filter out platform-specific files
  if(NOT WIN32)
    list(FILTER ALL_SOURCES EXCLUDE REGEX "WbVirtualRealityHeadset\\.cpp$")
    list(FILTER ALL_SOURCES EXCLUDE REGEX "WbMicrosoftTextToSpeech\\.cpp$")
    list(FILTER ALL_SOURCES EXCLUDE REGEX "WbWindowsRegistry\\.cpp$")
  endif()
  if(WIN32)
    list(FILTER ALL_SOURCES EXCLUDE REGEX "WbPosixMemoryMappedFile\\.cpp$")
  endif()

  add_library(${LIB_NAME} ${ALL_SOURCES})
  target_include_directories(${LIB_NAME} PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/include/ode
    ${CMAKE_SOURCE_DIR}/include/controller/c
    ${CMAKE_SOURCE_DIR}/src/webots/app
    ${CMAKE_SOURCE_DIR}/src/webots/control
    ${CMAKE_SOURCE_DIR}/src/webots/core
    ${CMAKE_SOURCE_DIR}/src/webots/editor
    ${CMAKE_SOURCE_DIR}/src/webots/engine
    ${CMAKE_SOURCE_DIR}/src/webots/external/compilation_timestamp
    ${CMAKE_SOURCE_DIR}/src/webots/external/siphash
    ${CMAKE_SOURCE_DIR}/src/webots/maths
    ${CMAKE_SOURCE_DIR}/src/webots/nodes
    ${CMAKE_SOURCE_DIR}/src/webots/nodes/utils
    ${CMAKE_SOURCE_DIR}/src/webots/ode
    ${CMAKE_SOURCE_DIR}/src/webots/plugins
    ${CMAKE_SOURCE_DIR}/src/webots/scene_tree
    ${CMAKE_SOURCE_DIR}/src/webots/sound
    ${CMAKE_SOURCE_DIR}/src/webots/user_commands
    ${CMAKE_SOURCE_DIR}/src/webots/util
    ${CMAKE_SOURCE_DIR}/src/webots/vrml
    ${CMAKE_SOURCE_DIR}/src/webots/widgets
    ${CMAKE_SOURCE_DIR}/src/webots/wren
    ${PICOTTS_INCLUDE_DIR}
    ${STB_INCLUDE_DIR}
    ${FREETYPE_INCLUDE_DIRS}
  )
  target_link_libraries(${LIB_NAME}
    PUBLIC
      Qt6::Core
      Qt6::Network
      Qt6::QmlIntegration
      Qt6::Gui
      Qt6::Widgets
      Qt6::OpenGL
  )
endfunction()
