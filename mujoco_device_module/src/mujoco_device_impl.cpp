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
#include <opendaq/range_factory.h>
#include <opendaq/thread_name.h>

#include <cmath>
#include <cstring>
#include <filesystem>
#include <random>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

namespace
{
constexpr const char* UnixEpoch = "1970-01-01T00:00:00Z";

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
        case mjSENS_TOUCH:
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
    config.addProperty(IntPropertyBuilder("SampleRate", 0)
                           .setUnit(Unit("Hz"))
                           .setMinValue(0)
                           .setMaxValue(20000)
                           .setDescription("0: use the model's timestep")
                           .build());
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

    Int configSampleRate = 0;
    if (config.assigned() && config.hasProperty("SampleRate"))
        configSampleRate = config.getPropertyValue("SampleRate");

    loadModel(modelPath, configSampleRate);
    initProperties(config);
    objPtr.setPropertyValue("ModelPath", String(this->modelPath));  // callback sees an unchanged path
    addModelProperties();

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
    bool viewerEnabled = false;
    if (config.assigned() && config.hasProperty("ViewerEnabled"))
        viewerEnabled = config.getPropertyValue("ViewerEnabled");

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

    objPtr.addProperty(IntPropertyBuilder("SampleRate", requestedSampleRate)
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

    objPtr.addProperty(FloatPropertyBuilder("NoiseScale", noiseScale)
                           .setMinValue(0.0)
                           .setMaxValue(100.0)
                           .setDescription("Multiplies the noise= standard deviation of each MJCF sensor (0 = no noise)")
                           .build());
    objPtr.getOnPropertyValueWrite("NoiseScale") += [this](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
    {
        std::scoped_lock lock(simMutex);
        noiseScale = args.getValue();
    };

    objPtr.addProperty(BoolPropertyBuilder("ViewerEnabled", viewerEnabled)
                           .setDescription("Open a 3D viewer window of the simulation (needs a display)")
                           .build());
    objPtr.getOnPropertyValueWrite("ViewerEnabled") += [this](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
    {
        setViewerEnabled(args.getValue());
    };
}

void MuJoCoDeviceImpl::loadModel(const std::string& path, Int sampleRate)
{
    char error[1024] = "";
    std::unique_ptr<mjModel, ModelDeleter> newModel(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
    if (!newModel)
        DAQ_THROW_EXCEPTION(InvalidParameterException, "Cannot load MuJoCo model \"{}\": {}", path, error);
    if (newModel->nsensor == 0)
        DAQ_THROW_EXCEPTION(InvalidParameterException, "MuJoCo model \"{}\" has no sensors", path);

    std::vector<ModelProperty> newProperties;
    try
    {
        newProperties = parseModelProperties(newModel.get());
        for (int i = 0; i < static_cast<int>(newModel->nsensor); ++i)
        {
            sensorComponents(newModel.get(), i);  // validate daq:components: and daq:signal: now rather than mid-reload
            sensorScaling(newModel.get(), i);
        }
    }
    catch (const std::exception& e)
    {
        DAQ_THROW_EXCEPTION(InvalidParameterException, "MuJoCo model \"{}\": {}", path, e.what());
    }

    std::unique_ptr<mjData, DataDeleter> newData(mj_makeData(newModel.get()));

    std::scoped_lock lock(simMutex);
    model = std::move(newModel);
    data = std::move(newData);
    modelProperties = std::move(newProperties);
    ++modelGeneration;
    modelPath = path;
    modelName = std::filesystem::path(path).stem().string();

    if (sampleRate <= 0)
        sampleRate = std::max<Int>(1, std::lround(1.0 / model->opt.timestep));
    requestedSampleRate = sampleRate;
    model->opt.timestep = 1.0 / static_cast<double>(requestedSampleRate);

    applyModelPropertiesLocked();
    mj_forward(model.get(), data.get());

    LOG_I("Loaded MuJoCo {} model \"{}\" ({}): {} sensors, {} values, {} properties, {} Hz",
          mj_versionString(), modelName, path, model->nsensor, model->nsensordata, modelProperties.size(), requestedSampleRate);
}

void MuJoCoDeviceImpl::applyModelPropertiesLocked()
{
    for (const auto& p : modelProperties)
        applyModelProperty(model.get(), data.get(), modelProperties, p);
}

ModelProperty* MuJoCoDeviceImpl::modelPropertyLocked(size_t index, uint64_t generation)
{
    if (generation != modelGeneration || index >= modelProperties.size())
        return nullptr;
    return &modelProperties[index];
}

void MuJoCoDeviceImpl::addModelProperties()
{
    std::vector<ModelProperty> declared;
    uint64_t generation;
    {
        std::scoped_lock lock(simMutex);
        declared = modelProperties;
        generation = modelGeneration;
    }

    for (size_t index = 0; index < declared.size(); ++index)
    {
        const auto& p = declared[index];
        const std::string name = p.name;
        if (objPtr.hasProperty(name))
        {
            LOG_W("Model property \"{}\" clashes with a device property; skipped", name);
            continue;
        }

        if (p.type == ModelProperty::Type::Trigger)
        {
            objPtr.addProperty(BoolPropertyBuilder(name, False).setDescription(p.description).build());
            objPtr.getOnPropertyValueWrite(name) += [this, index, generation](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
            {
                if (!static_cast<bool>(args.getValue()))
                    return;
                {
                    std::scoped_lock lock(simMutex);
                    if (auto* mp = modelPropertyLocked(index, generation))
                        mp->pending = true;
                }
                args.setValue(False);  // a trigger always reads back False
            };
            modelPropertyNames.push_back(name);

            const std::string intervalName = p.intervalPropertyName();
            objPtr.addProperty(FloatPropertyBuilder(intervalName, p.defaultInterval)
                                   .setUnit(Unit("s"))
                                   .setMinValue(0.0)
                                   .setMaxValue(3600.0)
                                   .setDescription("Repeat " + name + " every this many seconds (0 = off)")
                                   .build());
            objPtr.getOnPropertyValueWrite(intervalName) += [this, index, generation](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
            {
                std::scoped_lock lock(simMutex);
                if (auto* mp = modelPropertyLocked(index, generation))
                {
                    mp->interval = args.getValue();
                    mp->nextAutoTime = data->time + mp->interval;
                }
            };
            modelPropertyNames.push_back(intervalName);
            continue;
        }

        auto builder = FloatPropertyBuilder(name, p.defaultValue).setDescription(p.description);
        if (!p.unit.empty())
            builder.setUnit(Unit(p.unit));
        if (p.hasMin)
            builder.setMinValue(p.minValue);
        if (p.hasMax)
            builder.setMaxValue(p.maxValue);
        objPtr.addProperty(builder.build());
        objPtr.getOnPropertyValueWrite(name) += [this, index, generation](PropertyObjectPtr&, PropertyValueEventArgsPtr& args)
        {
            std::scoped_lock lock(simMutex);
            if (auto* mp = modelPropertyLocked(index, generation))
            {
                mp->value = args.getValue();
                applyModelProperty(model.get(), data.get(), modelProperties, *mp);
            }
        };
        modelPropertyNames.push_back(name);
    }
}

void MuJoCoDeviceImpl::removeModelProperties()
{
    for (const auto& name : modelPropertyNames)
        objPtr.removeProperty(name);
    modelPropertyNames.clear();
}

void MuJoCoDeviceImpl::createSignals()
{
    const mjModel* m = model.get();
    for (int i = 0; i < static_cast<int>(m->nsensor); ++i)
    {
        const char* rawName = mj_id2name(m, mjOBJ_SENSOR, i);
        const std::string sensorName = rawName ? rawName : "sensor" + std::to_string(i);
        const int dim = m->sensor_dim[i];
        const auto scaling = sensorScaling(m, i);
        const auto unit = scaling.unit.empty() ? sensorUnit(m, i) : UnitPtr(Unit(scaling.unit));

        // Value range from the MJCF sensor cutoff: MuJoCo clamps the sensor to it, like a
        // transducer saturating at the end of its measuring range. Real-valued sensors give
        // [-cutoff, cutoff], positive ones (touch) [0, cutoff]; then the daq:signal scaling.
        RangePtr range;
        const double cutoff = m->sensor_cutoff[i];
        const int datatype = m->sensor_datatype[i];
        if (cutoff > 0.0 && (datatype == mjDATATYPE_REAL || datatype == mjDATATYPE_POSITIVE))
        {
            double low = scaling.offset + scaling.scale * (datatype == mjDATATYPE_POSITIVE ? 0.0 : -cutoff);
            double high = scaling.offset + scaling.scale * cutoff;
            if (low > high)
                std::swap(low, high);
            range = Range(low, high);
        }

        for (const int c : sensorComponents(m, i))
        {
            const auto name = componentName(sensorName, dim, c);
            auto builder = DataDescriptorBuilder().setSampleType(SampleType::Float64).setName(name);
            if (unit.assigned())
                builder.setUnit(unit);
            if (range.assigned())
                builder.setValueRange(range);
            const auto descriptor = builder.build();

            auto signal = createAndAddSignal(name, descriptor);
            signal.setDomainSignal(timeSignal);
            sensorSignals.push_back({signal, descriptor, m->sensor_adr[i] + c, m->sensor_noise[i], scaling.scale, scaling.offset});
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

        const double scale = noiseScale;
        for (size_t i = 0; i < BlockSize; ++i)
        {
            for (auto& p : modelProperties)
                if (p.type == ModelProperty::Type::Trigger)
                    stepTrigger(model.get(), data.get(), p);

            mj_step(model.get(), data.get());
            for (size_t s = 0; s < signalCount; ++s)
            {
                const auto& sig = sensorSignals[s];
                double value = data->sensordata[sig.sensorDataAddress];
                if (sig.noiseSigma > 0.0 && scale > 0.0)
                    value += sig.noiseSigma * scale * gauss(rng);
                block[s * BlockSize + i] = sig.offset + sig.scale * value;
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
        loadModel(path, 0);  // the new model's own timestep sets the rate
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
    removeModelProperties();
    addModelProperties();
    objPtr.setPropertyValue("SampleRate", requestedSampleRate);
    startSimulation();
    if (viewerWasOpen)
        setViewerEnabled(true);
}

END_NAMESPACE_MUJOCO_DEVICE_MODULE
