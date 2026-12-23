# openDAQ MuJoCo device module

An openDAQ device module that runs a [MuJoCo](https://mujoco.org) simulation as a
virtual device. Any openDAQ client (native streaming, OPC UA, DewesoftX and similar)
sees an ordinary device with sensor signals and settable properties, but the data
comes from a digital twin.

Demo models:

- **`models/beam.xml`: impact-hammer modal test of a cantilever beam** (5 kHz).
  - A 1 m steel beam carries 5 accelerometers. A physical hammer hits it through a
    real contact, and a force sensor sits on the hammer tip.
  - Bending modes are at 6.0, 38, 108, 219, 374 and ~590 Hz.
  - Tip hardness (`TipContactTime`) sets the pulse width and so the excitation
    bandwidth: a soft tip only excites the low modes.
  - `Damage` softens the beam at 0.2 m and shifts the modes down.
  - `StrikeLocation` changes how strongly each mode is excited: at a node a mode
    disappears.
  - `Strike` fires one hit; `StrikeInterval` repeats hits automatically, for FRF averaging.
- **`models/duck.xml`: squeeze test of a rubber duck** (10 kHz).
  - A press with a rubber-tipped plunger squeezes the duck's back.
  - The duck is modelled as an **air spring**: a closed volume of air that is compressed
    and can leak out through an orifice (the whistle in the middle of the bottom).
    In lumped form:
    - the trapped air is a spring, k = γ·p₀·A²/V (A = 20 cm² effective area, V = 150 mL);
    - the whistle hole is a damper in series with it (flow resistance ~ 1/d⁴);
    - the rubber shell is a spring in parallel with both.

    ```
    base ──[whistle: damper]── air plug ──[trapped air: spring]── top shell
      └────────────────────[rubber: spring + damping]───────────────┘
    ```
    `pressure` comes from the air-spring compression, `airflow` from the leak rate.
    MuJoCo has no air, so these are slide joints and a tendon; the duck's shape is
    only for the viewer.
  - Signals: finger force, compression, airflow through the whistle, internal pressure,
    head accelerometer and base force.
  - A fast squeeze (`SqueezeTime`) or a small hole (`WhistleSize`) gives a high pressure
    peak; a slow squeeze lets the air leak out at low pressure. On release the rubber
    springs back and sucks the air back in (negative pressure and flow).
  - `Squeeze` presses once and `SqueezeInterval` repeats it. `SqueezeDepth`,
    `SqueezeDuration` and `RubberStiffness` change the test.
- **`models/rotor.xml`: rotor test rig** (1 kHz).
  - A housing sits on an elastic mount, with resonance around 40 Hz (~2400 rpm).
  - A rotor turns on a hinge joint, driven by a velocity actuator.
  - A small offset mass creates unbalance. The 1x vibration peak follows
    `RotorSpeed` and grows with `ImbalanceMass`.

The device code knows nothing about either model. Each model declares its own openDAQ
properties (see [Model-declared properties](#model-declared-properties)), so a new
twin is just a new MJCF file.

## Layout

```
mujoco_device_module/   the openDAQ module (daqmujoco://), structured like openDAQ's ref_device_module
  src/module_dll.cpp             DEFINE_MODULE_EXPORTS(MuJoCoDeviceModule)
  src/mujoco_device_module_impl  Module: available devices/types, onCreateDevice
  src/mujoco_device_impl         Device: model loading, properties, signals, simulation thread
  src/model_properties           parses the daq: declarations in the MJCF <custom> section
  src/mujoco_viewer              optional GLFW/OpenGL viewer thread (after MuJoCo's sample/basic.cc)
models/beam.xml, duck.xml, rotor.xml  demo MJCF models
examples/mujoco_server  server app: adds a model's device, serves it over native streaming + OPC UA
```

## Device

Connection strings:

| String                         | Model                                     |
|--------------------------------|-------------------------------------------|
| `daqmujoco://rotor`            | `<model dir>/rotor.xml`                   |
| `daqmujoco:///abs/path/m.xml`  | the given file                            |

The model directory is the first one set from this list: the module option
`ModelDirectory`, then the environment variable `MUJOCO_MODEL_DIR`, then this
project's `models/` folder (fixed at build time). `getAvailableDevices()` lists every
`*.xml` file in that directory.

Built-in properties (all can be changed while the device is streaming):

| Property        | Default                | Effect                                                              |
|-----------------|------------------------|---------------------------------------------------------------------|
| `ModelPath`     | from connection string | Loads another MJCF file; signals, model properties and rate are rebuilt |
| `SampleRate`    | 1/timestep of the MJCF | Sets `mjModel.opt.timestep = 1/SampleRate` (one sample per step)    |
| `NoiseScale`    | 1                      | Multiplies each sensor's MJCF `noise=` (Gaussian std. dev.)         |
| `ViewerEnabled` | false                  | Opens or closes the 3D viewer window                                |

The model adds its own properties on top of these, for example `RotorSpeed` for the
rotor or `Strike` for the beam.

You can also pass `ModelPath`, `SampleRate` (0 = use the model's rate) and
`ViewerEnabled` in the device type's default config when adding the device.

### Model-declared properties

A model declares openDAQ properties in its MJCF `<custom>` section:

```xml
<custom>
  <text name="daq:property:RotorSpeed"
        data="target=ctrl:motor; unit=rpm; scale=0.1047; default=1500; min=0; max=10000"/>
  <text name="daq:property:Damage"
        data="target=joint_stiffness:j2; relative=1; offset=1; scale=-0.01; unit=%; max=90"/>
  <text name="daq:property:Strike"
        data="type=trigger; target=ctrl:hammer_drive; value=-50; duration=0.003; interval=4"/>
  <text name="daq:components:acc1" data="z"/>
  <text name="daq:signal:airflow" data="unit=L/s; scale=-2"/>
</custom>
```

| Key                   | Meaning                                                                       |
|-----------------------|-------------------------------------------------------------------------------|
| `target`              | `ctrl:<actuator>`, `body_mass:<body>`, `joint_stiffness:<joint>`, `joint_damping:<joint>`, `tendon_stiffness:<tendon>`, `geom_timeconst:<geom>`, `actuator_timeconst:<actuator>` (actuator needs `timeconst=`), `trigger_value:<trigger>`, `trigger_duration:<trigger>` |
| `scale`, `offset`     | Model value = `offset + scale * property value`                               |
| `power`               | Model value = `offset + scale * property value^power` (default 1)             |
| `relative=1`          | Model value = MJCF value × (`offset + scale * …`). For `trigger_*` targets: the trigger's declared `value` / `duration` |
| `unit`, `description`, `default`, `min`, `max` | Shown on the openDAQ property                        |
| `type=trigger`        | Bool property: writing True applies `value` to the actuator for `duration` seconds, then reads back False. It also adds a `<Name>Interval` property (seconds, 0 = off; default `interval`) that repeats the pulse automatically. |

`trigger_value` and `trigger_duration` let a value property change another (trigger)
property's pulse: for the duck, `SqueezeDepth` and `SqueezeDuration` set the `Squeeze` pulse.

`daq:components:<sensor>` limits which components of a sensor are streamed: `x`/`y`/`z`
for 3-D sensors, otherwise indices.

`daq:signal:<sensor>` converts a sensor's value for streaming: streamed value =
`offset + scale * (sensor value + noise)`, with `unit` replacing the unit derived from the
sensor type. Keys: `unit`, `scale`, `offset`. The duck uses it to turn joint movements
into L/s and Pa.

If a model declares no properties at all, every actuator becomes a property named after
it, limited to its `ctrlrange`.

Signals:
- One `Float64` value signal per scalar sensor component (or per selected component),
  generated by walking `nsensor`, `sensor_dim` and `sensor_adr`. Names come from
  `mj_id2name`: 3-D sensors become `<name>_x/_y/_z`, other multi-dimensional sensors
  `<name>_<i>`. Units follow the sensor type. Noise is the sensor's MJCF `noise=`
  times `NoiseScale`.
- The signal's value range comes from the sensor's MJCF `cutoff=`, its measuring range:
  MuJoCo clamps the sensor there, like a transducer that saturates. Real-valued sensors
  get ±cutoff, touch sensors 0…cutoff, converted by `daq:signal` scaling. Sensors
  without `cutoff` have no range. (The added noise can go slightly past the range.)
- One shared `Time` domain signal (`Int64`, linear rule, tick resolution
  `1/SampleRate`, Unix epoch origin), so timestamps are wall-clock absolute.
- For `beam.xml`: `acc1_z` … `acc5_z` [m/s²] and `hammer_force` [N].
- For `duck.xml`: `squeeze_force` [N], `compression` [mm], `airflow` [L/s], `pressure` [Pa],
  `head_acc_x/z` [m/s²] and `base_force` [N].
- For `rotor.xml`: `accel_x/y/z` [m/s²], `bearing_force_x/y/z` [N] and
  `tacho` [rad/s].

How it runs:
- The simulation thread calls `mj_step` once per sample. It sends packets of 100
  samples, timed so that each block is released when the wall clock reaches the end
  of that block. If it falls more than 1 s behind, it restarts the time base and
  leaves a gap in the data.
- One mutex guards `mjModel`/`mjData`. Property callbacks and the viewer take it only
  briefly. Packets are sent outside it.
- The module runs headless by default. With `ViewerEnabled` it opens a window, or logs
  a warning if there is no display. On Linux/X11, GLFW is used from the viewer thread,
  not the main thread. That works with X11 but GLFW does not officially support it.

## Build

Requirements:
- CMake 3.21 or newer (on Windows it copies the runtime DLLs next to the binaries).
- An installed openDAQ SDK (`openDAQConfig.cmake`). Build the module against the same
  SDK version that the server and any client application load.
- A prebuilt MuJoCo release with its CMake config. Tested with 4.2.0.
- GLFW. If `find_package(glfw3)` fails, GLFW 3.4 is fetched and built as a static
  library. On Linux that uses the X11 backend, which needs the
  X11/Xrandr/Xinerama/Xcursor/XInput dev headers. Build with
  `-DMUJOCO_DEVICE_ENABLE_VIEWER=OFF` to leave the viewer out.

### Linux

#### 1. openDAQ SDK from a local checkout

```bash
D=$PWD/.deps
cmake -S <openDAQ checkout> -B $D/opendaq-build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=$D/opendaq-install \
  -DOPENDAQ_ENABLE_TESTS=OFF \
  -DOPENDAQ_ENABLE_NATIVE_STREAMING=ON -DOPENDAQ_ENABLE_OPCUA=ON \
  -DDAQMODULES_OPENDAQ_SERVER_MODULE=ON -DDAQMODULES_OPENDAQ_CLIENT_MODULE=ON
cmake --build $D/opendaq-build && cmake --install $D/opendaq-build
```

(Add `-DCMAKE_C_COMPILER=… -DCMAKE_CXX_COMPILER=…` if the default compiler is older
than the one openDAQ needs. On this machine that is gcc 10.2 in `~/gcc-10.2.0-install`.)

#### 2. MuJoCo

```bash
mkdir -p .deps/mujoco && tar -xzf mujoco-4.2.0-linux-x86_64.tar.gz -C .deps/mujoco
```

#### 3. This project

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$PWD/.deps/opendaq-install;$PWD/.deps/mujoco/mujoco-4.2.0"
cmake --build build
```

The output goes to `build/bin/`: `mujoco_device_module.module.so` and `mujoco_server`.

### Windows (Visual Studio 2022)

Run these in a PowerShell from the project folder. You need
Visual Studio 2022 with the "Desktop development with C++" workload, CMake 3.21+ and Git.

#### 1. openDAQ SDK from a local checkout

```powershell
$D = "$PWD\.deps"
cmake -S <openDAQ checkout> -B $D\opendaq-build -G "Visual Studio 17 2022" -A x64 `
  -DCMAKE_INSTALL_PREFIX="$D\opendaq-install" `
  -DOPENDAQ_ENABLE_TESTS=OFF `
  -DOPENDAQ_ENABLE_NATIVE_STREAMING=ON -DOPENDAQ_ENABLE_OPCUA=ON `
  -DDAQMODULES_OPENDAQ_SERVER_MODULE=ON -DDAQMODULES_OPENDAQ_CLIENT_MODULE=ON
cmake --build $D\opendaq-build --config Release
cmake --install $D\opendaq-build --config Release
```

An official openDAQ binary SDK for Windows also works: point `CMAKE_PREFIX_PATH` at it.

#### 2. MuJoCo

Download `mujoco-4.2.0-windows-x86_64.zip` from the MuJoCo releases page. The zip has no
top-level folder, so extract it into a named one:

```powershell
Expand-Archive mujoco-4.2.0-windows-x86_64.zip -DestinationPath .deps\mujoco\mujoco-4.2.0
```

#### 3. This project

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 `
  -DCMAKE_PREFIX_PATH="$PWD\.deps\opendaq-install;$PWD\.deps\mujoco\mujoco-4.2.0"
cmake --build build --config Release
```

The output goes to `build\bin\Release\`:
- `mujoco_device_module.module.dll` and `mujoco_server.exe`
- copies of the openDAQ DLLs and `mujoco.dll`. Windows has no RPATH, so a post-build step
  puts each target's DLLs next to it.

Things to watch on Windows:
- **Match the configuration.** Build this project in the same configuration as the
  openDAQ SDK: `--config Release` (or RelWithDebInfo) for a Release SDK, `--config Debug`
  for a Debug SDK. MSVC's Debug and Release C++ runtimes don't mix; the mismatch crashes
  or fails to load at runtime. Visual Studio opens in Debug by default. The CMake
  configure step prints which configurations the SDK provides.
- **Firewall.** The first run of `mujoco_server.exe` triggers a Windows Firewall prompt.
  Allow it if clients on other machines should connect (ports 7420 native streaming,
  4840 OPC UA).
- **Viewer.** GLFW uses its Win32 backend; no extra packages are needed.

## Run

On Windows use `.\build\bin\Release\mujoco_server.exe` with the same arguments.

```bash
./build/bin/mujoco_server --model beam --viewer                 # modal test, a hit every 4 s
./build/bin/mujoco_server --model beam --set StrikeInterval=0   # manual: set Strike = True
./build/bin/mujoco_server --model beam --set TipContactTime=3   # soft tip
./build/bin/mujoco_server --model duck --viewer                 # rubber duck, squeezed every 2 s
./build/bin/mujoco_server --model duck --set SqueezeTime=5      # fast squeezes
./build/bin/mujoco_server                                       # rotor (default model), 1 kHz
./build/bin/mujoco_server --viewer --set RotorSpeed=2400        # rotor at mount resonance
./build/bin/mujoco_server --model /path/to/other.xml --rate 2000
```

`--set <Property>=<value>` sets any device property, including model-declared ones.

The server loads modules from the openDAQ install (`OPENDAQ_MODULES_DIR`, `bin/modules`
on Windows) and from its own directory. It adds the device under its root and starts the native streaming and
OPC UA servers. Connect with any openDAQ client, for example `daq.nd://127.0.0.1` or
`daq.opcua://127.0.0.1`.

- **Beam:** record `hammer_force` with `acc1_z` … `acc5_z` and compute FRFs, then change
  `TipContactTime`, `StrikeLocation` or `Damage`.
- **Duck:** plot `pressure` and `airflow` with `squeeze_force`, then change `SqueezeTime`,
  `WhistleSize` or `RubberStiffness`.
- **Rotor:** change `RotorSpeed` / `ImbalanceMass` and look at the spectrum of `accel_z`
  or `bearing_force_z`.

To use the module in another openDAQ application, add `build/bin` to the instance's
module paths and call `instance.addDevice("daqmujoco://rotor")`.
