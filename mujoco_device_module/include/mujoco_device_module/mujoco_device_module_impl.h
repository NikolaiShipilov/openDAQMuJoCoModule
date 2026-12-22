#pragma once
#include <mujoco_device_module/common.h>
#include <opendaq/module_impl.h>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

class MuJoCoDeviceModule final : public Module
{
public:
    explicit MuJoCoDeviceModule(ContextPtr context);

    ListPtr<IDeviceInfo> onGetAvailableDevices() override;
    DictPtr<IString, IDeviceType> onGetAvailableDeviceTypes() override;
    DevicePtr onCreateDevice(const StringPtr& connectionString, const ComponentPtr& parent, const PropertyObjectPtr& config) override;

private:
    std::string modelDirectory() const;
    std::string resolveModelPath(const std::string& connectionString, const PropertyObjectPtr& config) const;
};

END_NAMESPACE_MUJOCO_DEVICE_MODULE
