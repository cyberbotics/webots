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

# Use the system stb, or else the src/stb submodule
find_path(STB_INCLUDE_DIR
  NAMES stb_image.h
  PATH_SUFFIXES stb
)
if(NOT STB_INCLUDE_DIR AND EXISTS "${CMAKE_SOURCE_DIR}/src/stb/stb_image.h")
  set(STB_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/src/stb" CACHE PATH "Path to stb include directory" FORCE)
endif()
if(NOT STB_INCLUDE_DIR)
  message(FATAL_ERROR "stb was not found: install it (e.g. libstb-dev), or run 'git submodule update --init src/stb'")
endif()

message(STATUS "STB_INCLUDE_DIR: ${STB_INCLUDE_DIR}")

add_subdirectory(ode)
add_subdirectory(wren)
add_subdirectory(webots)
add_subdirectory(controller)
