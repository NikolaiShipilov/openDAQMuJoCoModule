#include <mujoco_device_module/mujoco_viewer.h>
#include <opendaq/custom_log.h>
#include <opendaq/thread_name.h>

#ifdef MUJOCO_DEVICE_WITH_VIEWER
#include <GLFW/glfw3.h>
#endif

#include <chrono>
#include <cstdio>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

MuJoCoViewer::MuJoCoViewer(const mjModel* model, mjData* data, std::mutex& simMutex, std::string title, LoggerComponentPtr loggerComponent)
    : model(model)
    , data(data)
    , simMutex(simMutex)
    , title(std::move(title))
    , loggerComponent(std::move(loggerComponent))
{
#ifdef MUJOCO_DEVICE_WITH_VIEWER
    running = true;
    thread = std::thread(&MuJoCoViewer::run, this);
#else
    LOG_W("Viewer requested, but the module was built without MUJOCO_DEVICE_ENABLE_VIEWER");
#endif
}

MuJoCoViewer::~MuJoCoViewer()
{
    stop = true;
    if (thread.joinable())
        thread.join();
}

bool MuJoCoViewer::isRunning() const
{
    return running;
}

#ifdef MUJOCO_DEVICE_WITH_VIEWER

namespace
{
// glfwInit once per process. GLFW is never terminated: glfwTerminate crashes with some
// Linux NVidia drivers (see MuJoCo's basic.cc), and other devices may still render.
bool initGlfw()
{
    static std::once_flag once;
    static bool ok = false;
    std::call_once(once, [] { ok = glfwInit() == GLFW_TRUE; });
    return ok;
}

MuJoCoViewer* self(GLFWwindow* window)
{
    return static_cast<MuJoCoViewer*>(glfwGetWindowUserPointer(window));
}
}  // namespace

void MuJoCoViewer::run()
{
    daqNameThread("MuJoCoViewer");

    if (!initGlfw())
    {
        LOG_W("Viewer: could not initialize GLFW (no display?); running headless");
        running = false;
        return;
    }

    // Each viewer gets its own window/context; window creation is serialized because
    // GLFW is not thread-safe and several devices may open viewers.
    static std::mutex glfwMutex;
    GLFWwindow* window;
    {
        std::scoped_lock lock(glfwMutex);
        window = glfwCreateWindow(1200, 900, title.c_str(), nullptr, nullptr);
    }
    if (!window)
    {
        LOG_W("Viewer: could not create a window; running headless");
        running = false;
        return;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    mjvOption opt;
    mjvScene scn;
    mjrContext con;
    mjv_defaultFreeCamera(model, &cam);
    cam.distance *= 0.8;
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);
    mjr_defaultContext(&con);
    mjv_makeScene(model, &scn, 2000);
    mjr_makeContext(model, &con, mjFONTSCALE_150);

    glfwSetWindowUserPointer(window, this);

    glfwSetMouseButtonCallback(window, [](GLFWwindow* w, int, int, int)
    {
        auto* v = self(w);
        v->buttonLeft = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        v->buttonMiddle = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
        v->buttonRight = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
        glfwGetCursorPos(w, &v->lastX, &v->lastY);
    });

    glfwSetCursorPosCallback(window, [](GLFWwindow* w, double x, double y)
    {
        auto* v = self(w);
        if (!v->buttonLeft && !v->buttonMiddle && !v->buttonRight)
            return;

        const double dx = x - v->lastX;
        const double dy = y - v->lastY;
        v->lastX = x;
        v->lastY = y;

        int width, height;
        glfwGetWindowSize(w, &width, &height);
        const bool shift = glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(w, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;

        mjtMouse action;
        if (v->buttonRight)
            action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
        else if (v->buttonLeft)
            action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
        else
            action = mjMOUSE_ZOOM;

        mjv_moveCamera(v->model, action, dx / height, dy / height, &v->cam);
    });

    glfwSetScrollCallback(window, [](GLFWwindow* w, double, double yoffset)
    {
        auto* v = self(w);
        mjv_moveCamera(v->model, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &v->cam);
    });

    LOG_I("Viewer opened");

    using clock = std::chrono::steady_clock;
    const auto framePeriod = std::chrono::microseconds(1'000'000 / 60);
    auto nextFrame = clock::now();

    while (!stop && !glfwWindowShouldClose(window))
    {
        double simTime;
        {
            std::scoped_lock lock(simMutex);
            mjv_updateScene(model, data, &opt, nullptr, &cam, mjCAT_ALL, &scn);
            simTime = data->time;
        }

        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
        mjr_render(viewport, &scn, &con);

        char info[64];
        std::snprintf(info, sizeof(info), "%.2f s", simTime);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, "Sim time", info, &con);

        glfwSwapBuffers(window);
        glfwPollEvents();

        // cap at ~60 fps even if v-sync is not honoured (e.g. remote X)
        nextFrame += framePeriod;
        const auto now = clock::now();
        if (nextFrame > now)
            std::this_thread::sleep_until(nextFrame);
        else
            nextFrame = now;
    }

    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    {
        std::scoped_lock lock(glfwMutex);
        glfwDestroyWindow(window);
    }

    LOG_I("Viewer closed");
    running = false;
}

#else

void MuJoCoViewer::run()
{
}

#endif

END_NAMESPACE_MUJOCO_DEVICE_MODULE
