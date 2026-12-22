#include <coretypes/version_info_factory.h>
#include <opendaq/custom_log.h>
#include <mujoco_device_module/mujoco_device_impl.h>
#include <mujoco_device_module/mujoco_device_module_impl.h>
#include <mujoco_device_module/version.h>

#include <cstdlib>
#include <filesystem>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

namespace fs = std::filesystem;

MuJoCoDeviceModule::MuJoCoDeviceModule(ContextPtr context)
    : Module("MuJoCoDeviceModule",
             daq::VersionInfo(MUJOCO_DEVICE_MODULE_MAJOR_VERSION, MUJOCO_DEVICE_MODULE_MINOR_VERSION, MUJOCO_DEVICE_MODULE_PATCH_VERSION),
             std::move(context),
             MUJOCO_MODULE_ID)
{
}

// Where "daqmujoco://<name>" looks for "<name>.xml", in order of precedence:
//   1. module option "ModelDirectory" (from the instance's module options / config file)
//   2. environment variable MUJOCO_MODEL_DIR
//   3. the models/ directory of this project (baked in at build time)
std::string MuJoCoDeviceModule::modelDirectory() const
{
    const auto options = this->context.getModuleOptions(MUJOCO_MODULE_ID);
    if (options.assigned())
    {
        const StringPtr dir = options.getOrDefault("ModelDirectory", "");
        if (dir.assigned() && dir.getLength())
            return dir.toStdString();
    }

    if (const char* env = std::getenv("MUJOCO_MODEL_DIR"); env && *env)
        return env;

    return MUJOCO_DEVICE_DEFAULT_MODEL_DIR;
}

std::string MuJoCoDeviceModule::resolveModelPath(const std::string& connectionString, const PropertyObjectPtr& config) const
{
    if (config.assigned() && config.hasProperty("ModelPath"))
    {
        const StringPtr path = config.getPropertyValue("ModelPath");
        if (path.getLength())
            return path.toStdString();
    }

    if (connectionString.rfind(MUJOCO_CONNECTION_PREFIX, 0) != 0)
        DAQ_THROW_EXCEPTION(InvalidParameterException, "Invalid connection string \"{}\", expected \"{}<model>\"", connectionString, MUJOCO_CONNECTION_PREFIX);

    const std::string spec = connectionString.substr(MUJOCO_CONNECTION_PREFIX.size());
    if (spec.empty())
        DAQ_THROW_EXCEPTION(InvalidParameterException, "Invalid connection string \"{}\", no model given", connectionString);

    // daqmujoco:///abs/path/model.xml, daqmujoco://relative/model.xml
    const fs::path asPath(spec);
    if (asPath.has_extension() || spec.find('/') != std::string::npos)
    {
        if (fs::exists(asPath))
            return asPath.string();
        const auto inModelDir = fs::path(modelDirectory()) / asPath;
        if (fs::exists(inModelDir))
            return inModelDir.string();
        DAQ_THROW_EXCEPTION(NotFoundException, "MuJoCo model \"{}\" not found", spec);
    }

    // daqmujoco://rotor -> <model dir>/rotor.xml
    const auto path = fs::path(modelDirectory()) / (spec + ".xml");
    if (!fs::exists(path))
        DAQ_THROW_EXCEPTION(NotFoundException, "MuJoCo model \"{}\" not found (looked for {})", spec, path.string());
    return path.string();
}

ListPtr<IDeviceInfo> MuJoCoDeviceModule::onGetAvailableDevices()
{
    auto availableDevices = List<IDeviceInfo>();
    const auto type = MuJoCoDeviceImpl::CreateType(moduleInfo);

    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(modelDirectory(), ec))
    {
        if (!entry.is_regular_file() || entry.path().extension() != ".xml")
            continue;
        const auto name = entry.path().stem().string();
        availableDevices.pushBack(MuJoCoDeviceImpl::CreateDeviceInfo(type, MUJOCO_CONNECTION_PREFIX + name, name));
    }

    return availableDevices;
}

DictPtr<IString, IDeviceType> MuJoCoDeviceModule::onGetAvailableDeviceTypes()
{
    auto result = Dict<IString, IDeviceType>();
    const auto deviceType = MuJoCoDeviceImpl::CreateType(moduleInfo);
    result.set(deviceType.getId(), deviceType);
    return result;
}

DevicePtr MuJoCoDeviceModule::onCreateDevice(const StringPtr& connectionString,
                                             const ComponentPtr& parent,
                                             const PropertyObjectPtr& config)
{
    const std::string modelPath = resolveModelPath(connectionString.toStdString(), config);
    const std::string modelName = fs::path(modelPath).stem().string();

    StringPtr localId = "mujoco_" + modelName;
    StringPtr name = "MuJoCo " + modelName;

    if (config.assigned())
    {
        if (config.hasProperty("LocalId"))
        {
            const StringPtr id = config.getPropertyValue("LocalId");
            if (id.getLength())
                localId = id;
        }
        if (config.hasProperty("Name"))
        {
            const StringPtr n = config.getPropertyValue("Name");
            if (n.getLength())
                name = n;
        }
    }

    return createWithImplementation<IDevice, MuJoCoDeviceImpl>(
        moduleInfo, connectionString, modelPath, config, context, parent, localId, name);
}

END_NAMESPACE_MUJOCO_DEVICE_MODULE
