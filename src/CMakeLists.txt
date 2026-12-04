# Add glad library
add_library(glad glad/glad.c)
target_include_directories(glad PUBLIC ${CMAKE_SOURCE_DIR}/include)
set_property(TARGET glad PROPERTY POSITION_INDEPENDENT_CODE ON)

# --- Handle stb_image.h ---

# find_path() trusts cached values without checking whether they still exist.
# Drop a stale value so switching machines or removing the system package does
# not produce a successful configuration followed by a compiler failure.
if(DEFINED STB_INCLUDE_DIR AND NOT EXISTS "${STB_INCLUDE_DIR}/stb_image.h")
  unset(STB_INCLUDE_DIR CACHE)
  unset(STB_INCLUDE_DIR)
endif()

# Check for system installation of stb
find_path(STB_INCLUDE_DIR
  NAMES stb_image.h
  PATH_SUFFIXES stb
  PATHS
    /usr/include
    /usr/local/include
    $ENV{MSYSTEM_PREFIX}/include
    $ENV{MSYSTEM_PREFIX}/local/include
)

# If not found on the system, use the bundled stb submodule
if(NOT STB_INCLUDE_DIR)
  if(NOT EXISTS "${CMAKE_SOURCE_DIR}/src/stb/stb_image.h" AND EXISTS "${CMAKE_SOURCE_DIR}/.git")
    message(STATUS "System installation of stb not found. Initializing stb submodule.")
    find_package(Git REQUIRED)
    execute_process(
      COMMAND ${GIT_EXECUTABLE} submodule update --init --recursive src/stb
      WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
      RESULT_VARIABLE STB_SUBMODULE_RESULT
    )
    if(NOT STB_SUBMODULE_RESULT EQUAL 0)
      message(FATAL_ERROR "Failed to initialize the stb submodule")
    endif()
  endif()

  if(EXISTS "${CMAKE_SOURCE_DIR}/src/stb/stb_image.h")
    set(STB_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/src/stb" CACHE PATH "Path to stb include directory" FORCE)
  endif()
endif()

if(NOT EXISTS "${STB_INCLUDE_DIR}/stb_image.h")
  message(FATAL_ERROR "STB_INCLUDE_DIR does not contain stb_image.h: '${STB_INCLUDE_DIR}' - please install stb or initialize src/stb")
endif()

message(STATUS "STB_INCLUDE_DIR: ${STB_INCLUDE_DIR}")

add_subdirectory(ode)
add_subdirectory(wren)
add_subdirectory(webots)
add_subdirectory(controller)
