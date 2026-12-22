cmake_minimum_required(VERSION 3.16)
project(opendaq_mujoco_device VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(MUJOCO_DEVICE_ENABLE_VIEWER "Build the optional GLFW/OpenGL viewer into the module" ON)
option(MUJOCO_DEVICE_FETCH_GLFW "Fetch and build GLFW if find_package(glfw3) fails" ON)
option(MUJOCO_DEVICE_BUILD_EXAMPLES "Build the example server application" ON)

# Module and example binaries side by side, so the example finds the module next to itself
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

# openDAQ SDK: pass -DopenDAQ_DIR=<install>/lib/cmake/opendaq or add the install prefix to CMAKE_PREFIX_PATH
find_package(openDAQ REQUIRED)
message(STATUS "openDAQ ${openDAQ_VERSION}, modules dir: ${OPENDAQ_MODULES_DIR}")

# MSVC: the Debug and Release C++ runtimes must not be mixed, so build this project in the
# same configuration as the openDAQ SDK (RelWithDebInfo/MinSizeRel count as Release).
if (MSVC)
    get_target_property(OPENDAQ_SDK_CONFIGS daq::opendaq IMPORTED_CONFIGURATIONS)
    set(OPENDAQ_SDK_HAS_DEBUG OFF)
    set(OPENDAQ_SDK_HAS_RELEASE OFF)
    foreach (cfg IN LISTS OPENDAQ_SDK_CONFIGS)
        if (cfg STREQUAL "DEBUG")
            set(OPENDAQ_SDK_HAS_DEBUG ON)
        else()
            set(OPENDAQ_SDK_HAS_RELEASE ON)
        endif()
    endforeach()
    message(STATUS "openDAQ SDK configurations: ${OPENDAQ_SDK_CONFIGS}")

    if (CMAKE_CONFIGURATION_TYPES)
        if (NOT OPENDAQ_SDK_HAS_DEBUG)
            message(STATUS "The openDAQ SDK has no Debug build: build with --config Release (or RelWithDebInfo)")
        elseif (NOT OPENDAQ_SDK_HAS_RELEASE)
            message(STATUS "The openDAQ SDK has only a Debug build: build with --config Debug")
        endif()
    elseif (CMAKE_BUILD_TYPE)
        string(TOUPPER "${CMAKE_BUILD_TYPE}" BUILD_TYPE_UPPER)
        if ((BUILD_TYPE_UPPER STREQUAL "DEBUG" AND NOT OPENDAQ_SDK_HAS_DEBUG) OR
            (NOT BUILD_TYPE_UPPER STREQUAL "DEBUG" AND NOT OPENDAQ_SDK_HAS_RELEASE))
            message(WARNING "CMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}, but the openDAQ SDK provides ${OPENDAQ_SDK_CONFIGS}. "
                            "MSVC Debug and Release runtimes do not mix: use a matching build type.")
        endif()
    endif()
endif()

# MuJoCo prebuilt release: pass -Dmujoco_DIR=<mujoco>/lib/cmake/mujoco or add <mujoco> to CMAKE_PREFIX_PATH
find_package(mujoco REQUIRED)
message(STATUS "MuJoCo ${mujoco_VERSION}")

if (MUJOCO_DEVICE_ENABLE_VIEWER)
    find_package(glfw3 3.3 QUIET)
    if (NOT glfw3_FOUND)
        if (NOT MUJOCO_DEVICE_FETCH_GLFW)
            message(FATAL_ERROR "GLFW not found; install it, set MUJOCO_DEVICE_FETCH_GLFW=ON or MUJOCO_DEVICE_ENABLE_VIEWER=OFF")
        endif()
        message(STATUS "GLFW not found, fetching it")
        include(FetchContent)
        set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
        set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
        set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
        FetchContent_Declare(glfw
            GIT_REPOSITORY https://github.com/glfw/glfw.git
            GIT_TAG 3.4
            GIT_SHALLOW ON
        )
        set(BUILD_SHARED_LIBS_SAVED ${BUILD_SHARED_LIBS})
        set(BUILD_SHARED_LIBS OFF)
        FetchContent_MakeAvailable(glfw)
        set(BUILD_SHARED_LIBS ${BUILD_SHARED_LIBS_SAVED})
    endif()
endif()

# Compiler settings matching openDAQ's own MSVC/Windows setup
function(mujoco_device_target_defaults target)
    if (MSVC)
        # /bigobj: openDAQ headers produce very large objects; C4250: "inherits via dominance",
        # raised all over openDAQ's implementation classes (openDAQ disables it too)
        target_compile_options(${target} PRIVATE /utf-8 /bigobj /wd4250)
        # A plain MSVC Release link uses /OPT:REF, which drops code the openDAQ headers rely on:
        # addDevice then fails with a bare "Invalid parameter" from the device's property object
        # constructor. openDAQ links its own binaries with /DEBUG, which implies /OPT:NOREF,NOICF.
        target_link_options(${target} PRIVATE /OPT:NOREF /OPT:NOICF)
    endif()
    if (WIN32)
        target_compile_definitions(${target} PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
    endif()
endfunction()

# Windows has no RPATH: copy the DLLs a target depends on (openDAQ, MuJoCo) next to it
function(mujoco_device_copy_runtime_dlls target)
    if (NOT WIN32)
        return()
    endif()
    if (CMAKE_VERSION VERSION_LESS 3.21)
        message(WARNING "CMake ${CMAKE_VERSION} < 3.21: DLLs of ${target} are not copied; "
                        "add the openDAQ and MuJoCo bin folders to PATH instead")
        return()
    endif()
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_RUNTIME_DLLS:${target}> $<TARGET_FILE_DIR:${target}>
        COMMAND_EXPAND_LISTS
        COMMENT "Copying runtime DLLs of ${target}"
    )
endfunction()

add_subdirectory(mujoco_device_module)

if (MUJOCO_DEVICE_BUILD_EXAMPLES)
    add_subdirectory(examples/mujoco_server)
endif()
