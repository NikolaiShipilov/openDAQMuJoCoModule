#pragma once
#include <mujoco_device_module/common.h>
#include <mujoco_device_module/model_properties.h>
#include <opendaq/device_impl.h>
#include <opendaq/logger_component_ptr.h>
#include <opendaq/signal_config_ptr.h>

#include <mujoco/mujoco.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

class MuJoCoViewer;

/*
 * A "virtual device" backed by a MuJoCo simulation.
 *
 * Every scalar component of every MJCF <sensor> becomes a Float64 value signal; all
 * of them share one Int64 linear-rule "Time" domain signal ticking at 1/SampleRate.
 * Model-specific properties (actuator inputs, masses, stiffnesses, triggers) are
 * declared by the model itself, see model_properties.h.
 * A simulation thread steps the model at timestep = 1/SampleRate, paced to the wall
 * clock, and sends packets of BlockSize samples.
 *
 * Locking: simMutex guards mjModel/mjData and the requested simulation parameters.
 * The simulation thread never calls into openDAQ while holding it, and property
 * callbacks (which run under the device's own lock) only take simMutex briefly,
 * so the two locks are never held in opposite order.
 */
class MuJoCoDeviceImpl final : public Device
{
public:
    explicit MuJoCoDeviceImpl(const ModuleInfoPtr& moduleInfo,
                              const StringPtr& connectionString,
                              const std::string& modelPath,
                              const PropertyObjectPtr& config,
                              const ContextPtr& ctx,
                              const ComponentPtr& parent,
                              const StringPtr& localId,
                              const StringPtr& name = nullptr);
    ~MuJoCoDeviceImpl() override;

    static DeviceTypePtr CreateType(const ModuleInfoPtr& moduleInfo);
    static DeviceInfoPtr CreateDeviceInfo(const DeviceTypePtr& type, const std::string& connectionString, const std::string& modelName);

    // IDevice
    DeviceInfoPtr onGetInfo() override;
    uint64_t onGetTicksSinceOrigin() override;

private:
    static constexpr size_t BlockSize = 100;  // samples per packet

    struct ModelDeleter { void operator()(mjModel* m) const { mj_deleteModel(m); } };
    struct DataDeleter { void operator()(mjData* d) const { mj_deleteData(d); } };

    struct SensorSignal
    {
        SignalConfigPtr signal;
        DataDescriptorPtr descriptor;
        int sensorDataAddress;
        double noiseSigma;  // MJCF sensor noise=, scaled by NoiseScale
        double scale;       // daq:signal: streamed = offset + scale * (sensor value + noise)
        double offset;
    };

    void initProperties(const PropertyObjectPtr& config);
    void loadModel(const std::string& path, Int sampleRate);  // sampleRate 0: from the model's timestep
    void createSignals();
    void removeSensorSignals();
    void addModelProperties();
    void removeModelProperties();
    void configureTimeSignal(Int sampleRate);
    void applyModelPropertiesLocked();  // simMutex must be held
    // Property callbacks capture (index, generation), never strings: openDAQ's delegate stores
    // closures in place and moves them by copying bytes, which breaks a captured std::string.
    ModelProperty* modelPropertyLocked(size_t index, uint64_t generation);

    void startSimulation();
    void stopSimulation();
    void simulationLoop();

    void setViewerEnabled(bool enabled);

    void onModelPathChanged(const std::string& path);

    LoggerComponentPtr loggerComponent;
    DeviceTypePtr type;
    StringPtr connectionString;
    std::string modelPath;
    std::string modelName;

    // MuJoCo state (guarded by simMutex while the simulation thread runs)
    std::mutex simMutex;
    std::condition_variable simCv;
    std::unique_ptr<mjModel, ModelDeleter> model;
    std::unique_ptr<mjData, DataDeleter> data;
    std::vector<ModelProperty> modelProperties;
    uint64_t modelGeneration = 0;  // bumped on every model load; stale callbacks are ignored

    // Requested parameters, written by property callbacks under simMutex
    Int requestedSampleRate = 1000;
    double noiseScale = 1.0;
    bool stopSim = false;

    // Names of the openDAQ properties created from modelProperties (removed on model reload)
    std::vector<std::string> modelPropertyNames;

    std::thread simThread;

    // openDAQ signals; only touched by the simulation thread while it runs
    SignalConfigPtr timeSignal;
    DataDescriptorPtr timeDescriptor;
    std::vector<SensorSignal> sensorSignals;

    std::chrono::system_clock::time_point deviceStartTime;

    std::unique_ptr<MuJoCoViewer> viewer;
};

END_NAMESPACE_MUJOCO_DEVICE_MODULE
