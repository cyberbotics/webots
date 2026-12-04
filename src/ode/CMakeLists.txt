# ODE (Open Dynamics Engine) CMake configuration

find_package(Threads REQUIRED)

add_library(ode SHARED)

# Find all cpp files recursively in ode/src and its subdirectories
file(GLOB_RECURSE ODE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/ode/src/*.cpp"
)

# Find all c files recursively in ode/src and its subdirectories
file(GLOB_RECURSE ODE_C_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/ode/src/*.c"
)

# Find all OPCODE collision detection library sources
file(GLOB_RECURSE OPCODE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/OPCODE/*.cpp"
)

# Add libccd collision detection library sources
target_sources(ode PRIVATE
    libccd/src/alloc.c
    libccd/src/ccd.c
    libccd/src/mpr.c
    libccd/src/polytope.c
    libccd/src/support.c
    libccd/src/vec3.c
    ${ODE_SOURCES}
    ${ODE_C_SOURCES}
    ${OPCODE_SOURCES}
)

# Set include directories
target_include_directories(ode
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/include/ode>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/webots>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/webots/ode>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/ode/src
        ${CMAKE_CURRENT_SOURCE_DIR}/ode/src/fluid_dynamics
        ${CMAKE_CURRENT_SOURCE_DIR}/OPCODE
        ${CMAKE_CURRENT_SOURCE_DIR}/OPCODE/Ice
        ${CMAKE_CURRENT_SOURCE_DIR}/libccd/src
        ${CMAKE_CURRENT_SOURCE_DIR}/libccd/src/custom
)

# Match src/ode/Makefile definitions (multithreaded ODE + Release dNODEBUG)
target_compile_definitions(ode
    PRIVATE
        dTRIMESH_ENABLED
        dTRIMESH_OPCODE
        ODE_MT
        ODE_LIB
        ODE_THREADMODE_PTHREAD
        $<$<CONFIG:Release>:dNODEBUG>
)

target_link_libraries(ode
    PRIVATE
        Threads::Threads
)

set_target_properties(ode PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    WINDOWS_EXPORT_ALL_SYMBOLS ON
)

if(WIN32)
    set_target_properties(ode PROPERTIES PREFIX "")
    if(MINGW)
        set_target_properties(ode PROPERTIES IMPORT_PREFIX "lib")
    endif()
endif()

# Install rules
install(TARGETS ode
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/webots
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/webots
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
