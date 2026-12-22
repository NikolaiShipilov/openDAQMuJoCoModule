set(LIB_NAME mujoco_device_module)

configure_file(include/mujoco_device_module/version.h.in
               ${CMAKE_CURRENT_BINARY_DIR}/include/mujoco_device_module/version.h)

add_library(${LIB_NAME} SHARED
    include/mujoco_device_module/common.h
    include/mujoco_device_module/module_dll.h
    include/mujoco_device_module/mujoco_device_module_impl.h
    include/mujoco_device_module/mujoco_device_impl.h
    include/mujoco_device_module/mujoco_viewer.h
    include/mujoco_device_module/model_properties.h
    src/module_dll.cpp
    src/mujoco_device_module_impl.cpp
    src/mujoco_device_impl.cpp
    src/mujoco_viewer.cpp
    src/model_properties.cpp
)

target_include_directories(${LIB_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_BINARY_DIR}/include
)

target_link_libraries(${LIB_NAME} PRIVATE daq::opendaq mujoco::mujoco)

# What opendaq_set_module_properties() does in-tree: the ".module.so"/".module.dll" suffix is how the
# openDAQ module manager recognizes module libraries in its module paths.
set_target_properties(${LIB_NAME} PROPERTIES
    SUFFIX "${OPENDAQ_MODULE_SUFFIX}"
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
)
target_compile_definitions(${LIB_NAME} PRIVATE
    BUILDING_SHARED_LIBRARY
    OPENDAQ_TRACK_SHARED_LIB_OBJECT_COUNT
    OPENDAQ_MODULE_EXPORTS
    MUJOCO_DEVICE_DEFAULT_MODEL_DIR="${PROJECT_SOURCE_DIR}/models"
)

if (MUJOCO_DEVICE_ENABLE_VIEWER)
    target_link_libraries(${LIB_NAME} PRIVATE glfw)
    target_compile_definitions(${LIB_NAME} PRIVATE MUJOCO_DEVICE_WITH_VIEWER)
endif()

mujoco_device_target_defaults(${LIB_NAME})
# On Windows: mujoco.dll (and openDAQ's DLLs) next to the module, where the loader finds them
mujoco_device_copy_runtime_dlls(${LIB_NAME})
