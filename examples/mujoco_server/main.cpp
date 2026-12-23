// Example server: loads the MuJoCo device module, adds the rotor digital twin and
// exposes it over openDAQ native streaming (daq.nd://) and OPC UA (daq.opcua://).
//
//   mujoco_server [--model <name|path>] [--rate <Hz>] [--set <Property>=<value>]... [--viewer]
//
//   e.g. mujoco_server --model beam --set StrikeInterval=2 --set TipContactTime=3
//        mujoco_server --model rotor --set RotorSpeed=2400
//
// Runs until Ctrl-C.

#include <opendaq/opendaq.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace daq;

static std::atomic<bool> stopRequested{false};

static int run(int argc, char* argv[])
{
    std::string model = "rotor";
    Int rate = 0;  // 0: the model's own timestep
    std::vector<std::pair<std::string, std::string>> settings;
    bool viewer = false;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const bool hasValue = i + 1 < argc;
        if (arg == "--model" && hasValue)
            model = argv[++i];
        else if (arg == "--rate" && hasValue)
            rate = std::stoll(argv[++i]);
        else if (arg == "--set" && hasValue && std::string(argv[i + 1]).find('=') != std::string::npos)
        {
            const std::string kv = argv[++i];
            settings.emplace_back(kv.substr(0, kv.find('=')), kv.substr(kv.find('=') + 1));
        }
        else if (arg == "--viewer")
            viewer = true;
        else
        {
            std::cout << "usage: " << argv[0]
                      << " [--model <name|path>] [--rate <Hz>] [--set <Property>=<value>]... [--viewer]\n";
            return arg == "--help" || arg == "-h" ? 0 : 1;
        }
    }

    const InstancePtr instance = InstanceBuilder()
                                     // The executable's own directory (where the MuJoCo module is built)
                                     // is always searched; add the SDK's modules for the servers.
                                     .addModulePath(OPENDAQ_MODULES_DIR)
                                     .setDefaultRootDeviceLocalId("mujoco_server")
                                     .build();

    const auto device = instance.addDevice("daqmujoco://" + model);
    if (rate > 0)
        device.setPropertyValue("SampleRate", rate);
    for (const auto& [name, value] : settings)
    {
        // Typed by the property: numbers for Int/Float, true/false for Bool
        const auto type = device.getProperty(name).getValueType();
        if (type == ctBool)
            device.setPropertyValue(name, value == "1" || value == "true" || value == "True");
        else if (type == ctInt)
            device.setPropertyValue(name, std::stoll(value));
        else if (type == ctFloat)
            device.setPropertyValue(name, std::stod(value));
        else
            device.setPropertyValue(name, value);
    }
    device.setPropertyValue("ViewerEnabled", viewer);

    std::cout << "Device: " << device.getName() << " (" << device.getInfo().getConnectionString() << ")\n";
    for (const auto& prop : device.getVisibleProperties())
        std::cout << "  property " << prop.getName() << " = " << device.getPropertyValue(prop.getName()) << "\n";
    for (const auto& signal : device.getSignals(search::Any()))
    {
        const auto descriptor = signal.getDescriptor();
        const auto unit = descriptor.assigned() ? descriptor.getUnit() : nullptr;
        std::cout << "  signal   " << signal.getGlobalId()
                  << (unit.assigned() ? " [" + unit.getSymbol().toStdString() + "]" : std::string{}) << "\n";
    }

    instance.addServer("OpenDAQNativeStreaming", nullptr);
    instance.addServer("OpenDAQOPCUA", nullptr);

    std::cout << "Serving: native streaming daq.nd://<host>  and  OPC UA daq.opcua://<host>   (Ctrl-C to stop)" << std::endl;

    std::signal(SIGINT, [](int) { stopRequested = true; });
    std::signal(SIGTERM, [](int) { stopRequested = true; });
    while (!stopRequested)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    std::cout << "Stopping" << std::endl;
    return 0;
}

int main(int argc, char* argv[])
{
    try
    {
        return run(argc, argv);
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
