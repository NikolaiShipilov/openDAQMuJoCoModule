#pragma once
#include <mujoco_device_module/common.h>

#include <mujoco/mujoco.h>

#include <string>
#include <vector>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

/*
 * Device properties declared by the model itself, in the MJCF <custom> section:
 *
 *   <text name="daq:property:<Name>" data="key=value; key=value; ..."/>
 *
 * Keys:
 *   type         value (default) | trigger
 *   target       ctrl:<actuator> | body_mass:<body> | joint_stiffness:<joint> |
 *                joint_damping:<joint> | geom_timeconst:<geom>
 *   scale, offset      model value = offset + scale * property value          (default 1, 0)
 *   relative=1         model value = <value in the MJCF> * (offset + scale * property value)
 *   unit, description, default, min, max
 *   trigger only (target must be ctrl:):
 *     value      ctrl value during the pulse
 *     duration   pulse length in seconds
 *     interval   default of the extra "<Name>Interval" property: repeat every N s, 0 = off
 *
 * A trigger becomes a Bool property: writing True fires one pulse and the property
 * reads False again.
 *
 * If a model declares no properties, every actuator becomes a property named after it
 * (its ctrl, limited to its ctrlrange).
 *
 * Also read from <custom>:
 *   <text name="daq:components:<sensor>" data="z"/>   stream only these components of a
 *                                                     sensor (x/y/z for 3-D, or indices)
 */
struct ModelProperty
{
    enum class Type { Value, Trigger };
    enum class Target { Ctrl, BodyMass, JointStiffness, JointDamping, GeomTimeconst };

    std::string name;
    std::string unit;
    std::string description;
    Type type = Type::Value;
    Target target = Target::Ctrl;
    int id = -1;             // actuator / body / joint / geom id
    double scale = 1.0;
    double offset = 0.0;
    bool relative = false;
    double base = 0.0;       // the target's value in the MJCF (for relative)
    double defaultValue = 0.0;
    bool hasMin = false, hasMax = false;
    double minValue = 0.0, maxValue = 0.0;

    // trigger
    double pulseValue = 0.0;
    double pulseDuration = 0.0;
    double defaultInterval = 0.0;

    // runtime state, guarded by the device's simulation mutex
    double value = 0.0;
    double interval = 0.0;
    double nextAutoTime = 0.0;
    int pulseStepsLeft = 0;
    bool pending = false;

    std::string intervalPropertyName() const { return name + "Interval"; }
};

// Parses the property declarations (or the actuator fallback). Throws std::runtime_error
// on a malformed declaration or unknown target.
std::vector<ModelProperty> parseModelProperties(const mjModel* m);

// Writes a Value property's current value into the model.
void applyModelProperty(mjModel* m, mjData* d, const ModelProperty& p);

// Advances a Trigger property by one simulation step (auto-repeat, pulse on/off).
void stepTrigger(const mjModel* m, mjData* d, ModelProperty& p);

// Component indices of a sensor to stream: all of them unless daq:components:<sensor> says otherwise.
std::vector<int> sensorComponents(const mjModel* m, int sensorId);

END_NAMESPACE_MUJOCO_DEVICE_MODULE
