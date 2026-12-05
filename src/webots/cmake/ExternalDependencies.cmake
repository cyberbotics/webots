include(ExternalProject)

set(WEBOTS_PICOTTS_SOURCE_DIR "" CACHE PATH "Path to an existing local PicoTTS source tree for offline builds")
set(WEBOTS_PICOTTS_GIT_REPOSITORY "https://github.com/Kreijstal/picotts.git" CACHE STRING "Git repository for PicoTTS")
set(WEBOTS_PICOTTS_GIT_TAG "d42a96fe93629202147b6e40e93133766b2229d8" CACHE STRING "Pinned Git commit or tag for PicoTTS")

# Check for a preinstalled PicoTTS library providing all headers required by WbPicoTextToSpeech.cpp
find_path(PICOTTS_SYSTEM_INCLUDE_DIR
  NAMES picoapi.h
  PATH_SUFFIXES pico libpico
)
find_library(PICOTTS_SYSTEM_LIBRARY
  NAMES pico ttspico
)
set(PICOTTS_USE_SYSTEM OFF)
if(PICOTTS_SYSTEM_INCLUDE_DIR AND PICOTTS_SYSTEM_LIBRARY
   AND EXISTS "${PICOTTS_SYSTEM_INCLUDE_DIR}/picoapid.h"
   AND EXISTS "${PICOTTS_SYSTEM_INCLUDE_DIR}/picoos.h")
  set(PICOTTS_USE_SYSTEM ON)
endif()

if(PICOTTS_USE_SYSTEM)
  message(STATUS "Using system PicoTTS: ${PICOTTS_SYSTEM_LIBRARY}")
  set(PICOTTS_INCLUDE_DIR "${PICOTTS_SYSTEM_INCLUDE_DIR}")
  add_library(pico::pico UNKNOWN IMPORTED GLOBAL)
  set_target_properties(pico::pico PROPERTIES
    IMPORTED_LOCATION "${PICOTTS_SYSTEM_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${PICOTTS_INCLUDE_DIR}"
  )
  add_custom_target(picotts)
else()
  # Determine library suffix based on platform
  if(WIN32)
    set(PICO_LIB_NAME "libpico.dll")
    set(PICO_IMPLIB_NAME "libpico.dll.a")
  elseif(APPLE)
    set(PICO_LIB_NAME "libpico.dylib")
  else()
    set(PICO_LIB_NAME "libpico.so")
  endif()

  # Set paths
  set(PICOTTS_PREFIX ${CMAKE_BINARY_DIR}/external/picotts)
  set(PICOTTS_LIBRARY ${PICOTTS_PREFIX}/lib/${PICO_LIB_NAME})
  set(PICOTTS_INCLUDE_DIR ${PICOTTS_PREFIX}/include)

  if(WIN32)
    set(PICOTTS_IMPLIB ${PICOTTS_PREFIX}/lib/${PICO_IMPLIB_NAME})
  endif()

  # Create necessary directories
  file(MAKE_DIRECTORY ${PICOTTS_INCLUDE_DIR})

  if(WEBOTS_PICOTTS_SOURCE_DIR)
    set(PICOTTS_SOURCE_ARGS SOURCE_DIR "${WEBOTS_PICOTTS_SOURCE_DIR}")
  else()
    set(PICOTTS_SOURCE_ARGS
      GIT_REPOSITORY "${WEBOTS_PICOTTS_GIT_REPOSITORY}"
      GIT_TAG "${WEBOTS_PICOTTS_GIT_TAG}"
    )
  endif()

  # PicoTTS
  ExternalProject_Add(
    picotts_external
    ${PICOTTS_SOURCE_ARGS}
    PREFIX ${PICOTTS_PREFIX}
    SOURCE_SUBDIR pico
    CMAKE_ARGS
      -DCMAKE_INSTALL_PREFIX=${PICOTTS_PREFIX}
      -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
      -DCMAKE_C_COMPILER=${CMAKE_C_COMPILER}
      -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
    BUILD_BYPRODUCTS
      ${PICOTTS_LIBRARY}
      ${PICOTTS_IMPLIB}
    INSTALL_COMMAND
      ${CMAKE_COMMAND} -E copy_directory <SOURCE_DIR>/pico/lib ${PICOTTS_INCLUDE_DIR}
    COMMAND
      ${CMAKE_COMMAND} -E copy_directory <SOURCE_DIR>/pico/compat ${PICOTTS_INCLUDE_DIR}
    COMMAND
      ${CMAKE_MAKE_PROGRAM} install
  )

  # Create the imported library target
  add_library(pico::pico SHARED IMPORTED GLOBAL)

  if(WIN32)
    set_target_properties(pico::pico PROPERTIES
      IMPORTED_LOCATION "${PICOTTS_LIBRARY}"
      IMPORTED_IMPLIB "${PICOTTS_IMPLIB}"
      INTERFACE_INCLUDE_DIRECTORIES "${PICOTTS_INCLUDE_DIR}"
    )
  else()
    set_target_properties(pico::pico PROPERTIES
      IMPORTED_LOCATION "${PICOTTS_LIBRARY}"
      INTERFACE_INCLUDE_DIRECTORIES "${PICOTTS_INCLUDE_DIR}"
    )
  endif()

  add_custom_target(picotts ALL DEPENDS picotts_external)
  add_dependencies(pico::pico picotts)

  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # Keep both the SONAME link and the file it points to in the private libdir.
    install(DIRECTORY "${PICOTTS_PREFIX}/lib/"
      DESTINATION "${CMAKE_INSTALL_LIBDIR}/webots"
      COMPONENT runtime
      FILES_MATCHING PATTERN "libpico.so*"
    )
  else()
    install(FILES "${PICOTTS_LIBRARY}"
      DESTINATION "${CMAKE_INSTALL_BINDIR}"
      COMPONENT runtime
    )
  endif()
  install(DIRECTORY "${PICOTTS_PREFIX}/share/pico/lang/"
    DESTINATION "${CMAKE_INSTALL_DATADIR}/webots/resources/pico/lang"
    COMPONENT runtime
  )
endif()
