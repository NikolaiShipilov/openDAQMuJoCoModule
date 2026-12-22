#include <mujoco_device_module/mujoco_device_impl.h>
#include <mujoco_device_module/mujoco_viewer.h>

#include <coreobjects/unit_factory.h>
#include <opendaq/component_type_private.h>
#include <opendaq/custom_log.h>
#include <opendaq/data_descriptor_factory.h>
#include <opendaq/data_rule_factory.h>
#include <opendaq/device_domain_factory.h>
#include <opendaq/device_info_factory.h>
#include <opendaq/device_type_factory.h>
#include <opendaq/packet_factory.h>
#include <opendaq/thread_name.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <random>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

namespace
{
constexpr const char* UnixEpoch = "1970-01-01T00:00:00Z";
constexpr double RpmToRadPerSec = 2.0 * M_PI / 60.0;

UnitPtr sensorUnit(const mjModel* m, int sensorId)
{
    const auto jointIsSlide = [&]
    {
        const int joint = m->sensor_objid[sensorId];
        return joint >= 0 && m->jnt_type[joint] == mjJNT_SLIDE;
    };

    switch (m->sensor_type[sensorId])
    {
        case mjSENS_ACCELEROMETER:
            return Unit("m/s^2", -1, "meters per second squared", "acceleration");
        case mjSENS_VELOCIMETER:
            return Unit("m/s", -1, "meters per second", "velocity");
        case mjSENS_GYRO:
            return Unit("rad/s", -1, "radians per second", "angular velocity");
        case mjSENS_FORCE:
            return Unit("N", -1, "newtons", "force");
        case mjSENS_TORQUE:
            return Unit("N*m", -1, "newton meters", "torque");
        case mjSENS_JOINTPOS:
            return jointIsSlide() ? Unit("m", -1, "meters", "position") : Unit("rad", -1, "radians", "angle");
        case mjSENS_JOINTVEL:
            return jointIsSlide() ? Unit("m/s", -1, "meters per second", "velocity")
                                  : Unit("rad/s", -1, "radians per second", "angular velocity");
        case mjSENS_FRAMEPOS:
            return Unit("m", -1, "meters", "position");
        default:
            return nullptr;
    }
}

std::string componentName(const std::string& sensorName, int dim, int component)
{
    if (dim == 1)
        return sensorName;
    if (dim == 3)
        return sensorName + "_" + "xyz"[component];
    return sensorName + "_" + std::to_string(component);
}

// Ticks (of 1/sampleRate s) since the Unix epoch, without overflowing int64
int64_t ticksSinceEpoch(std::chrono::system_clock::time_point tp, Int sampleRate)
{
    const int64_t us = std::chrono::duration_cast<std::chrono::microseconds>(tp.time_since_epoch()).count();
    return (us / 1'000'000) * sampleRate + (us % 1'000'000) * sampleRate / 1'000'000;
}

PropertyObjectPtr createDefaultConfig()
{
    auto config = PropertyObject();
    config.addProperty(StringProperty("ModelPath", ""));
    config.addProperty(IntPropertyBuilder("SampleRate", 1000).setUnit(Unit("Hz")).setMinValue(10).setMaxValue(20000).build());
    config.addProperty(BoolProperty("ViewerEnabled", False));
    config.addProperty(StringProperty("LocalId", ""));
    config.addProperty(StringProperty("Name", ""));
    return config;
}
}  // namespace

MuJoCoDeviceImpl::MuJoCoDeviceImpl(const ModuleInfoPtr& moduleInfo,
                                   const StringPtr& connectionString,
                                   const std::string& modelPath,
                                   const PropertyObjectPtr& config,
                                   const ContextPtr& ctx,
                                   const ComponentPtr& parent,
                                   const StringPtr& localId,
                                   const StringPtr& name)
    : GenericDevice<>(ctx, parent, localId, nullptr, name)
    , loggerComponent(ctx.getLogger().getOrAddComponent(MUJOCO_MODULE_ID))
    , type(CreateType(moduleInfo))
    , connectionString(connectionString)
    , deviceStartTime(std::chrono::system_clock::now())
{
    this->setDeviceDomain(DeviceDomain(Ratio(1, 1'000'000), UnixEpoch, Unit("s", -1, "seconds", "time")));

    initProperties(config);
    loadModel(modelPath);
    objPtr.setPropertyValue("ModelPath", String(this->modelPath));  // callback sees an unchanged path

    timeSignal = createAndAddSignal("Time", nullptr, false);
    createSignals();
    configureTimeSignal(requestedSampleRate);

    startSimulation();

    if (objPtr.getPropertyValue("ViewerEnabled"))
        setViewerEnabled(true);
}

MuJoCoDeviceImpl::~MuJoCoDeviceImpl()
{
    viewer.reset();
    stopSimulation();
}

DeviceTypePtr MuJoCoDeviceImpl::CreateType(const ModuleInfoPtr& moduleInfo)
{
    auto deviceType = DeviceTypeBuilder()
                          .setDeviceKind(DeviceKind::Adapter)
                          .setId(MUJOCO_DEVICE_TYPE_ID)
                          .setName("MuJoCo virtual device")
                          .setDescription("Digital twin: streams the sensors of a MuJoCo (MJCF) simulation")
                          .setConnectionStringPrefix(MUJOCO_DEVICE_TYPE_ID)
                          .setDefaultConfig(createDefaultConfig())
                          .build();
    checkErrorInfo(deviceType.asPtr<IComponentTypePrivate>(true)->setModuleInfo(moduleInfo));
    return deviceType;
}

DeviceInfoPtr MuJoCoDeviceImpl::CreateDeviceInfo(const DeviceTypePtr& type, const std::string& connectionString, const std::string& modelName)
{
    auto devInfo = DeviceInfoWithChanegableFields({"userName", "location"});
    devInfo.setName("MuJoCo " + modelName);
    devInfo.setConnectionString(connectionString);
    devInfo.setManufacturer("openDAQ demo");
    devInfo.setModel("MuJoCo digital twin");
    devInfo.setSerialNumber("mujoco-" + modelName);
    devInfo.setDeviceType(type);
    return devInfo;
}

DeviceInfoPtr MuJoCoDeviceImpl::onGetInfo()
{
    return CreateDeviceInfo(type, connectionString.toStdString(), modelName);
}

uint64_t MuJoCoDeviceImpl::onGetTicksSinceOrigin()
{
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

void MuJoCoDeviceImpl::initProperties(const PropertyObjectPtr& config)
{
    Int sampleRate = 1000;
    bool viewerEnabled = false;
    if (config.assigned())
    {
        if (config.hasProperty("SampleRate"))
            sampleRate = config.getPropertyValue("SampleRate");
        if (config.hasProperty("ViewerEnabled"))
            viewerEnabled = config.getPropertyValue("ViewerEnabled");
    }

    requestedSampleRate = sampleRate;
    rotorSpeedRpm = 1500.0;
    imbalanceMassGrams = 5.0;
    noiseLevel = 0.02;

    objPtr.addProperty(StringPropertyBuilder("ModelPath", "").setDescription("MJCF model file of the simulation").build());
    objPtr.getOnPropertyValueWrite("ModelPath") += [this](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
    {
        const StringPtr path = args.getValue();
        if (path.toStdString() == modelPath)
            return;
        try
        {
            onModelPathChanged(path);
        }
        catch (const std::exception& e)
        {
            LOG_E("Failed to load model \"{}\": {}; keeping \"{}\"", path, e.what(), modelPath);
            args.setValue(String(modelPath));
        }
    };

    objPtr.addProperty(IntPropertyBuilder("SampleRate", sampleRate)
                           .setUnit(Unit("Hz"))
                           .setMinValue(10)
                           .setMaxValue(20000)
                           .setDescription("Simulation and sampling rate; sets the model timestep to 1/SampleRate")
                           .build());
    objPtr.getOnPropertyValueWrite("SampleRate") += [this](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
    {
        std::scoped_lock lock(simMutex);
        requestedSampleRate = args.getValue();
        simCv.notify_all();
    };

    objPtr.addProperty(FloatPropertyBuilder("RotorSpeed", rotorSpeedRpm)
                           .setUnit(Unit("rpm"))
                           .setMinValue(0.0)
                           .setMaxValue(10000.0)
                           .setDescription("Target speed of the rotor drive (actuator \"motor\" control)")
                           .build());
    objPtr.getOnPropertyValueWrite("RotorSpeed") += [this](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
    {
        std::scoped_lock lock(simMutex);
        rotorSpeedRpm = args.getValue();
        applyParametersLocked();
    };

    objPtr.addProperty(FloatPropertyBuilder("ImbalanceMass", imbalanceMassGrams)
                           .setUnit(Unit("g"))
                           .setMinValue(0.0)
                           .setMaxValue(100.0)
                           .setDescription("Mass of the unbalance on the rotor (body \"imbalance\")")
                           .build());
    objPtr.getOnPropertyValueWrite("ImbalanceMass") += [this](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
    {
        std::scoped_lock lock(simMutex);
        imbalanceMassGrams = args.getValue();
        applyParametersLocked();
    };

    objPtr.addProperty(FloatPropertyBuilder("NoiseLevel", noiseLevel)
                           .setMinValue(0.0)
                           .setMaxValue(100.0)
                           .setDescription("Standard deviation of the Gaussian noise added to every sensor value, in sensor units")
                           .build());
    objPtr.getOnPropertyValueWrite("NoiseLevel") += [this](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
    {
        std::scoped_lock lock(simMutex);
        noiseLevel = args.getValue();
    };

    objPtr.addProperty(BoolPropertyBuilder("ViewerEnabled", viewerEnabled)
                           .setDescription("Open a 3D viewer window of the simulation (needs a display)")
                           .build());
    objPtr.getOnPropertyValueWrite("ViewerEnabled") += [this](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
    {
        setViewerEnabled(args.getValue());
    };
}

void MuJoCoDeviceImpl::loadModel(const std::string& path)
{
    char error[1024] = "";
    std::unique_ptr<mjModel, ModelDeleter> newModel(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
    if (!newModel)
        DAQ_THROW_EXCEPTION(InvalidParameterException, "Cannot load MuJoCo model \"{}\": {}", path, error);
    if (newModel->nsensor == 0)
        DAQ_THROW_EXCEPTION(InvalidParameterException, "MuJoCo model \"{}\" has no sensors", path);

    std::unique_ptr<mjData, DataDeleter> newData(mj_makeData(newModel.get()));

    std::scoped_lock lock(simMutex);
    model = std::move(newModel);
    data = std::move(newData);
    modelPath = path;
    modelName = std::filesystem::path(path).stem().string();

    model->opt.timestep = 1.0 / static_cast<double>(requestedSampleRate);

    rotorActuatorId = mj_name2id(model.get(), mjOBJ_ACTUATOR, "motor");
    if (rotorActuatorId < 0 && model->nu > 0)
        rotorActuatorId = 0;
    imbalanceBodyId = mj_name2id(model.get(), mjOBJ_BODY, "imbalance");

    applyParametersLocked();
    mj_forward(model.get(), data.get());

    LOG_I("Loaded MuJoCo {} model \"{}\" ({}): {} sensors, {} values, actuator {}, imbalance body {}",
          mj_versionString(), modelName, path, model->nsensor, model->nsensordata, rotorActuatorId, imbalanceBodyId);
}

void MuJoCoDeviceImpl::applyParametersLocked()
{
    if (!model)
        return;
    if (rotorActuatorId >= 0)
        data->ctrl[rotorActuatorId] = rotorSpeedRpm * RpmToRadPerSec;
    if (imbalanceBodyId >= 0)
        model->body_mass[imbalanceBodyId] = imbalanceMassGrams / 1000.0;
}

void MuJoCoDeviceImpl::createSignals()
{
    const mjModel* m = model.get();
    for (int i = 0; i < static_cast<int>(m->nsensor); ++i)
    {
        const char* rawName = mj_id2name(m, mjOBJ_SENSOR, i);
        const std::string sensorName = rawName ? rawName : "sensor" + std::to_string(i);
        const int dim = m->sensor_dim[i];
        const auto unit = sensorUnit(m, i);

        for (int c = 0; c < dim; ++c)
        {
            const auto name = componentName(sensorName, dim, c);
            auto builder = DataDescriptorBuilder().setSampleType(SampleType::Float64).setName(name);
            if (unit.assigned())
                builder.setUnit(unit);
            const auto descriptor = builder.build();

            auto signal = createAndAddSignal(name, descriptor);
            signal.setDomainSignal(timeSignal);
            sensorSignals.push_back({signal, descriptor, m->sensor_adr[i] + c});
        }
    }

    LOG_I("Created {} value signals", sensorSignals.size());
}

void MuJoCoDeviceImpl::removeSensorSignals()
{
    for (const auto& s : sensorSignals)
        removeSignal(s.signal);
    sensorSignals.clear();
}

void MuJoCoDeviceImpl::configureTimeSignal(Int sampleRate)
{
    timeDescriptor = DataDescriptorBuilder()
                         .setSampleType(SampleType::Int64)
                         .setUnit(Unit("s", -1, "seconds", "time"))
                         .setTickResolution(Ratio(1, sampleRate))
                         .setRule(LinearDataRule(1, 0))
                         .setOrigin(UnixEpoch)
                         .setName("Time")
                         .build();
    timeSignal.setDescriptor(timeDescriptor);
}

void MuJoCoDeviceImpl::startSimulation()
{
    {
        std::scoped_lock lock(simMutex);
        stopSim = false;
    }
    simThread = std::thread(&MuJoCoDeviceImpl::simulationLoop, this);
}

void MuJoCoDeviceImpl::stopSimulation()
{
    {
        std::scoped_lock lock(simMutex);
        stopSim = true;
    }
    simCv.notify_all();
    if (simThread.joinable())
        simThread.join();
}

void MuJoCoDeviceImpl::simulationLoop()
{
    daqNameThread("MuJoCoSim");

    using clock = std::chrono::steady_clock;

    std::mt19937_64 rng{std::random_device{}()};
    std::normal_distribution<double> gauss(0.0, 1.0);

    const size_t signalCount = sensorSignals.size();
    std::vector<double> block(signalCount * BlockSize);

    Int activeRate = 0;
    uint64_t produced = 0;   // samples produced since the last (re)start of the time base
    int64_t startTick = 0;   // domain value of sample 0, in ticks since the Unix epoch
    clock::time_point wallStart;

    std::unique_lock lock(simMutex);
    while (!stopSim)
    {
        if (requestedSampleRate != activeRate)
        {
            activeRate = requestedSampleRate;
            model->opt.timestep = 1.0 / static_cast<double>(activeRate);

            lock.unlock();
            configureTimeSignal(activeRate);
            LOG_I("Sample rate {} Hz", activeRate);
            lock.lock();

            wallStart = clock::now();
            startTick = ticksSinceEpoch(std::chrono::system_clock::now(), activeRate);
            produced = 0;
            continue;
        }

        // Wait until the wall clock has caught up with the end of the next block
        const auto blockEnd = wallStart + std::chrono::duration_cast<clock::duration>(
                                              std::chrono::duration<double>(static_cast<double>(produced + BlockSize) / activeRate));
        if (simCv.wait_until(lock, blockEnd, [&] { return stopSim || requestedSampleRate != activeRate; }))
            continue;

        if (clock::now() - blockEnd > std::chrono::seconds(1))
        {
            // Fell behind real time (e.g. machine stalled): restart the time base, leaving a gap
            LOG_W("Simulation fell behind real time; resynchronizing");
            wallStart = clock::now();
            startTick = ticksSinceEpoch(std::chrono::system_clock::now(), activeRate);
            produced = 0;
            continue;
        }

        const double noise = noiseLevel;
        for (size_t i = 0; i < BlockSize; ++i)
        {
            mj_step(model.get(), data.get());
            for (size_t s = 0; s < signalCount; ++s)
            {
                double value = data->sensordata[sensorSignals[s].sensorDataAddress];
                if (noise > 0.0)
                    value += noise * gauss(rng);
                block[s * BlockSize + i] = value;
            }
        }

        // Publish outside the MuJoCo lock
        lock.unlock();

        const auto domainPacket = DataPacket(timeDescriptor, BlockSize, startTick + static_cast<int64_t>(produced));
        for (size_t s = 0; s < signalCount; ++s)
        {
            auto packet = DataPacketWithDomain(domainPacket, sensorSignals[s].descriptor, BlockSize);
            std::memcpy(packet.getRawData(), &block[s * BlockSize], BlockSize * sizeof(double));
            sensorSignals[s].signal.sendPacket(std::move(packet));
        }
        timeSignal.sendPacket(domainPacket);
        produced += BlockSize;

        lock.lock();
    }
}

void MuJoCoDeviceImpl::setViewerEnabled(bool enabled)
{
    if (!enabled)
    {
        viewer.reset();
        return;
    }

    if (viewer && viewer->isRunning())
        return;

    viewer.reset();
    viewer = std::make_unique<MuJoCoViewer>(model.get(), data.get(), simMutex, "openDAQ MuJoCo - " + modelName, loggerComponent);
}

void MuJoCoDeviceImpl::onModelPathChanged(const std::string& path)
{
    const bool viewerWasOpen = viewer && viewer->isRunning();
    viewer.reset();
    stopSimulation();

    try
    {
        loadModel(path);
    }
    catch (...)
    {
        // Old model is still loaded; resume it
        startSimulation();
        if (viewerWasOpen)
            setViewerEnabled(true);
        throw;
    }

    removeSensorSignals();
    createSignals();
    startSimulation();
    if (viewerWasOpen)
        setViewerEnabled(true);
}

END_NAMESPACE_MUJOCO_DEVICE_MODULE
