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

add_subdirectory(mujoco_device_module)

if (MUJOCO_DEVICE_BUILD_EXAMPLES)
    add_subdirectory(examples/mujoco_server)
endif()
