#include <mujoco_device_module/model_properties.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>

BEGIN_NAMESPACE_MUJOCO_DEVICE_MODULE

namespace
{
const std::string PropertyPrefix = "daq:property:";
const std::string ComponentsPrefix = "daq:components:";
const std::string SignalPrefix = "daq:signal:";

std::string trim(const std::string& s)
{
    const auto begin = s.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos)
        return {};
    const auto end = s.find_last_not_of(" \t\r\n");
    return s.substr(begin, end - begin + 1);
}

std::map<std::string, std::string> parseKeyValues(const std::string& text, const std::string& where)
{
    std::map<std::string, std::string> result;
    std::stringstream ss(text);
    std::string item;
    while (std::getline(ss, item, ';'))
    {
        item = trim(item);
        if (item.empty())
            continue;
        const auto eq = item.find('=');
        if (eq == std::string::npos)
            throw std::runtime_error(where + ": expected key=value, got \"" + item + "\"");
        result[trim(item.substr(0, eq))] = trim(item.substr(eq + 1));
    }
    return result;
}

double toNumber(const std::string& s, const std::string& key, const std::string& where)
{
    try
    {
        size_t used = 0;
        const double v = std::stod(s, &used);
        if (used != s.size())
            throw std::invalid_argument(s);
        return v;
    }
    catch (const std::exception&)
    {
        throw std::runtime_error(where + ": " + key + "=\"" + s + "\" is not a number");
    }
}

const char* textData(const mjModel* m, int i)
{
    return m->text_data + m->text_adr[i];
}

void resolveTarget(const mjModel* m, ModelProperty& p, const std::string& target, const std::string& where)
{
    const auto colon = target.find(':');
    if (colon == std::string::npos)
        throw std::runtime_error(where + ": target \"" + target + "\" must be <kind>:<name>");
    const std::string kind = target.substr(0, colon);
    const std::string objName = target.substr(colon + 1);

    struct Kind { ModelProperty::Target target; mjtObj obj; };
    static const std::map<std::string, Kind> kinds = {
        {"ctrl", {ModelProperty::Target::Ctrl, mjOBJ_ACTUATOR}},
        {"body_mass", {ModelProperty::Target::BodyMass, mjOBJ_BODY}},
        {"joint_stiffness", {ModelProperty::Target::JointStiffness, mjOBJ_JOINT}},
        {"joint_damping", {ModelProperty::Target::JointDamping, mjOBJ_JOINT}},
        {"tendon_stiffness", {ModelProperty::Target::TendonStiffness, mjOBJ_TENDON}},
        {"geom_timeconst", {ModelProperty::Target::GeomTimeconst, mjOBJ_GEOM}},
        {"actuator_timeconst", {ModelProperty::Target::ActuatorTimeconst, mjOBJ_ACTUATOR}},
    };

    // trigger_value / trigger_duration name another property: resolved once all are parsed
    if (kind == "trigger_value" || kind == "trigger_duration")
    {
        p.target = kind == "trigger_value" ? ModelProperty::Target::TriggerValue : ModelProperty::Target::TriggerDuration;
        p.targetName = objName;
        return;
    }

    const auto it = kinds.find(kind);
    if (it == kinds.end())
        throw std::runtime_error(where + ": unknown target kind \"" + kind + "\"");

    p.target = it->second.target;
    p.id = mj_name2id(m, it->second.obj, objName.c_str());
    if (p.id < 0)
        throw std::runtime_error(where + ": no " + kind.substr(0, kind.find('_')) + " named \"" + objName + "\" in the model");

    switch (p.target)
    {
        case ModelProperty::Target::Ctrl:           p.base = 0.0; break;
        case ModelProperty::Target::BodyMass:       p.base = m->body_mass[p.id]; break;
        case ModelProperty::Target::JointStiffness: p.base = m->jnt_stiffness[p.id]; break;
        case ModelProperty::Target::JointDamping:   p.base = m->dof_damping[m->jnt_dofadr[p.id]]; break;
        case ModelProperty::Target::TendonStiffness: p.base = m->tendon_stiffness[p.id]; break;
        case ModelProperty::Target::GeomTimeconst:  p.base = m->geom_solref[p.id * mjNREF]; break;
        case ModelProperty::Target::ActuatorTimeconst:
            if (m->actuator_dyntype[p.id] != mjDYN_FILTER && m->actuator_dyntype[p.id] != mjDYN_FILTEREXACT)
                throw std::runtime_error(where + ": actuator \"" + objName + "\" has no timeconst (filter dynamics)");
            p.base = m->actuator_dynprm[p.id * mjNDYN];
            break;
        default: break;
    }
}

ModelProperty parseDeclaration(const mjModel* m, const std::string& name, const std::string& text)
{
    const std::string where = "daq:property:" + name;
    const auto kv = parseKeyValues(text, where);
    const auto get = [&](const std::string& key) -> const std::string*
    {
        const auto it = kv.find(key);
        return it == kv.end() ? nullptr : &it->second;
    };
    const auto number = [&](const std::string& key, double fallback)
    {
        const auto* s = get(key);
        return s ? toNumber(*s, key, where) : fallback;
    };

    ModelProperty p;
    p.name = name;

    if (const auto* type = get("type"); type && *type != "value")
    {
        if (*type != "trigger")
            throw std::runtime_error(where + ": unknown type \"" + *type + "\"");
        p.type = ModelProperty::Type::Trigger;
    }

    const auto* target = get("target");
    if (!target)
        throw std::runtime_error(where + ": missing target");
    resolveTarget(m, p, *target, where);

    if (const auto* s = get("unit"))
        p.unit = *s;
    if (const auto* s = get("description"))
        p.description = *s;

    if (p.type == ModelProperty::Type::Trigger)
    {
        if (p.target != ModelProperty::Target::Ctrl)
            throw std::runtime_error(where + ": a trigger must target ctrl:<actuator>");
        p.pulseValue = number("value", 0.0);
        p.pulseDuration = number("duration", 0.0);
        p.defaultInterval = number("interval", 0.0);
        if (p.pulseDuration <= 0.0)
            throw std::runtime_error(where + ": a trigger needs duration > 0");
        p.interval = p.defaultInterval;
        p.nextAutoTime = p.interval;
        return p;
    }

    p.scale = number("scale", 1.0);
    p.offset = number("offset", 0.0);
    p.power = number("power", 1.0);
    if (const auto* s = get("relative"))
        p.relative = *s == "1" || *s == "true";
    if (get("min"))
    {
        p.hasMin = true;
        p.minValue = number("min", 0.0);
    }
    if (get("max"))
    {
        p.hasMax = true;
        p.maxValue = number("max", 0.0);
    }
    p.defaultValue = number("default", 0.0);
    p.value = p.defaultValue;
    return p;
}
}  // namespace

std::vector<ModelProperty> parseModelProperties(const mjModel* m)
{
    std::vector<ModelProperty> result;
    for (int i = 0; i < static_cast<int>(m->ntext); ++i)
    {
        const char* rawName = mj_id2name(m, mjOBJ_TEXT, i);
        const std::string name = rawName ? rawName : "";
        if (name.rfind(PropertyPrefix, 0) == 0)
            result.push_back(parseDeclaration(m, name.substr(PropertyPrefix.size()), textData(m, i)));
    }

    for (auto& p : result)
    {
        if (p.target != ModelProperty::Target::TriggerValue && p.target != ModelProperty::Target::TriggerDuration)
            continue;
        const auto it = std::find_if(result.begin(), result.end(), [&](const ModelProperty& t)
                                     { return t.name == p.targetName && t.type == ModelProperty::Type::Trigger; });
        if (it == result.end())
            throw std::runtime_error("daq:property:" + p.name + ": no trigger property named \"" + p.targetName + "\"");
        if (p.type != ModelProperty::Type::Value)
            throw std::runtime_error("daq:property:" + p.name + ": only a value property can target a trigger");
        p.id = static_cast<int>(it - result.begin());
        p.base = p.target == ModelProperty::Target::TriggerValue ? it->pulseValue : it->pulseDuration;
    }

    if (!result.empty())
        return result;

    // Fallback: expose every actuator's control
    for (int i = 0; i < static_cast<int>(m->nu); ++i)
    {
        const char* rawName = mj_id2name(m, mjOBJ_ACTUATOR, i);
        ModelProperty p;
        p.name = rawName ? rawName : "actuator" + std::to_string(i);
        p.target = ModelProperty::Target::Ctrl;
        p.id = i;
        p.description = "Control input of actuator \"" + p.name + "\"";
        if (m->actuator_ctrllimited[i])
        {
            p.hasMin = p.hasMax = true;
            p.minValue = m->actuator_ctrlrange[2 * i];
            p.maxValue = m->actuator_ctrlrange[2 * i + 1];
            p.defaultValue = std::clamp(0.0, p.minValue, p.maxValue);
        }
        p.value = p.defaultValue;
        result.push_back(p);
    }
    return result;
}

void applyModelProperty(mjModel* m, mjData* d, std::vector<ModelProperty>& all, const ModelProperty& p)
{
    if (p.type != ModelProperty::Type::Value)
        return;

    const double x = p.power == 1.0 ? p.value : std::pow(p.value, p.power);
    const double linear = p.offset + p.scale * x;
    const double v = p.relative ? p.base * linear : linear;
    if (!std::isfinite(v))
        return;  // e.g. 0^-4: keep the previous model value
    switch (p.target)
    {
        case ModelProperty::Target::Ctrl:           d->ctrl[p.id] = v; break;
        case ModelProperty::Target::BodyMass:       m->body_mass[p.id] = v; break;
        case ModelProperty::Target::JointStiffness: m->jnt_stiffness[p.id] = v; break;
        case ModelProperty::Target::JointDamping:   m->dof_damping[m->jnt_dofadr[p.id]] = v; break;
        case ModelProperty::Target::TendonStiffness: m->tendon_stiffness[p.id] = v; break;
        case ModelProperty::Target::GeomTimeconst:  m->geom_solref[p.id * mjNREF] = v; break;
        case ModelProperty::Target::ActuatorTimeconst: m->actuator_dynprm[p.id * mjNDYN] = std::max(v, m->opt.timestep); break;
        case ModelProperty::Target::TriggerValue:   all[p.id].pulseValue = v; break;
        case ModelProperty::Target::TriggerDuration: all[p.id].pulseDuration = std::max(0.0, v); break;
    }
}

void stepTrigger(const mjModel* m, mjData* d, ModelProperty& p)
{
    if (p.interval > 0.0 && d->time >= p.nextAutoTime)
    {
        p.pending = true;
        p.nextAutoTime = d->time + p.interval;
    }
    if (p.pending)
    {
        p.pending = false;
        p.pulseStepsLeft = std::max(1, static_cast<int>(std::lround(p.pulseDuration / m->opt.timestep)));
    }
    if (p.pulseStepsLeft > 0)
    {
        d->ctrl[p.id] = p.pulseValue;
        --p.pulseStepsLeft;
    }
    else
    {
        d->ctrl[p.id] = 0.0;
    }
}

std::vector<int> sensorComponents(const mjModel* m, int sensorId)
{
    const int dim = m->sensor_dim[sensorId];
    const char* sensorName = mj_id2name(m, mjOBJ_SENSOR, sensorId);

    if (sensorName)
    {
        const std::string key = ComponentsPrefix + sensorName;
        const int textId = mj_name2id(m, mjOBJ_TEXT, key.c_str());
        if (textId >= 0)
        {
            std::vector<int> components;
            for (const char c : std::string(textData(m, textId)))
            {
                int index = -1;
                if (dim == 3 && c >= 'x' && c <= 'z')
                    index = c - 'x';
                else if (c >= '0' && c <= '9')
                    index = c - '0';
                else if (c == ' ' || c == ',')
                    continue;
                if (index < 0 || index >= dim)
                    throw std::runtime_error(key + ": invalid component '" + std::string(1, c) + "' for a " +
                                             std::to_string(dim) + "-D sensor");
                if (std::find(components.begin(), components.end(), index) == components.end())
                    components.push_back(index);
            }
            if (!components.empty())
                return components;
        }
    }

    std::vector<int> all(dim);
    for (int c = 0; c < dim; ++c)
        all[c] = c;
    return all;
}

SignalScaling sensorScaling(const mjModel* m, int sensorId)
{
    SignalScaling result;
    const char* sensorName = mj_id2name(m, mjOBJ_SENSOR, sensorId);
    if (!sensorName)
        return result;

    const std::string key = SignalPrefix + sensorName;
    const int textId = mj_name2id(m, mjOBJ_TEXT, key.c_str());
    if (textId < 0)
        return result;

    for (const auto& [k, v] : parseKeyValues(textData(m, textId), key))
    {
        if (k == "unit")
            result.unit = v;
        else if (k == "scale")
            result.scale = toNumber(v, k, key);
        else if (k == "offset")
            result.offset = toNumber(v, k, key);
        else
            throw std::runtime_error(key + ": unknown key \"" + k + "\"");
    }
    return result;
}

END_NAMESPACE_MUJOCO_DEVICE_MODULE
