#pragma once
#include <coretypes/common.h>
#include <string>

#define BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE BEGIN_NAMESPACE_OPENDAQ_MODULE(mujoco_device_module)
#define END_NAMESPACE_MUJOCO_DEVICE_MODULE END_NAMESPACE_OPENDAQ_MODULE

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

// Module id; also the key for module options (context.getModuleOptions)
static const std::string MUJOCO_MODULE_ID = "MuJoCoDevice";
// Device type id == connection string prefix: "daqmujoco://<model name or path>"
static const std::string MUJOCO_DEVICE_TYPE_ID = "daqmujoco";
static const std::string MUJOCO_CONNECTION_PREFIX = "daqmujoco://";

END_NAMESPACE_MUJOCO_DEVICE_MODULE
