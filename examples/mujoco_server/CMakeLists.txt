add_executable(mujoco_server main.cpp)
target_link_libraries(mujoco_server PRIVATE daq::opendaq)
target_compile_definitions(mujoco_server PRIVATE
    OPENDAQ_MODULES_DIR="${OPENDAQ_MODULES_DIR}"
)
add_dependencies(mujoco_server mujoco_device_module)
mujoco_device_target_defaults(mujoco_server)
mujoco_device_copy_runtime_dlls(mujoco_server)
