#pragma once
#include <mujoco_device_module/common.h>
#include <opendaq/logger_component_ptr.h>

#include <mujoco/mujoco.h>

#include <atomic>
#include <mutex>
#include <string>
#include <thread>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

/*
 * Optional 3D view of a running simulation (GLFW + MuJoCo's OpenGL renderer, after
 * MuJoCo's sample/basic.cc). Runs its own thread at ~60 fps; the scene is copied out
 * of mjData under the simulation mutex, rendering happens outside it. Destroying the
 * viewer closes the window. Without a display (or when built without
 * MUJOCO_DEVICE_ENABLE_VIEWER) it logs a warning and does nothing.
 */
class MuJoCoViewer
{
public:
    MuJoCoViewer(const mjModel* model, mjData* data, std::mutex& simMutex, std::string title, LoggerComponentPtr loggerComponent);
    ~MuJoCoViewer();

    MuJoCoViewer(const MuJoCoViewer&) = delete;
    MuJoCoViewer& operator=(const MuJoCoViewer&) = delete;

    // False once the window was closed by the user or could not be opened
    bool isRunning() const;

private:
    void run();

    const mjModel* model;
    mjData* data;
    std::mutex& simMutex;
    std::string title;
    LoggerComponentPtr loggerComponent;

    std::atomic<bool> stop{false};
    std::atomic<bool> running{false};
    std::thread thread;

    // camera interaction state, used only by the viewer thread
    mjvCamera cam{};
    bool buttonLeft = false;
    bool buttonMiddle = false;
    bool buttonRight = false;
    double lastX = 0;
    double lastY = 0;
};

END_NAMESPACE_MUJOCO_DEVICE_MODULE
