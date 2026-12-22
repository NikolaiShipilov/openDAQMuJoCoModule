// Example server: loads the MuJoCo device module, adds the rotor digital twin and
// exposes it over openDAQ native streaming (daq.nd://) and OPC UA (daq.opcua://).
//
//   mujoco_server [--model <name|path>] [--rate <Hz>] [--speed <rpm>] [--imbalance <g>] [--viewer]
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

using namespace daq;

static std::atomic<bool> stopRequested{false};

int main(int argc, char* argv[])
{
    std::string model = "rotor";
    Int rate = 1000;
    double speed = 1500.0;
    double imbalance = 5.0;
    bool viewer = false;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const bool hasValue = i + 1 < argc;
        if (arg == "--model" && hasValue)
            model = argv[++i];
        else if (arg == "--rate" && hasValue)
            rate = std::stoll(argv[++i]);
        else if (arg == "--speed" && hasValue)
            speed = std::stod(argv[++i]);
        else if (arg == "--imbalance" && hasValue)
            imbalance = std::stod(argv[++i]);
        else if (arg == "--viewer")
            viewer = true;
        else
        {
            std::cout << "usage: " << argv[0]
                      << " [--model <name|path>] [--rate <Hz>] [--speed <rpm>] [--imbalance <g>] [--viewer]\n";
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
    device.setPropertyValue("SampleRate", rate);
    device.setPropertyValue("RotorSpeed", speed);
    device.setPropertyValue("ImbalanceMass", imbalance);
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
