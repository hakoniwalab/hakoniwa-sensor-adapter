// A fake implementation for implementation_loader_test, built once per case (FAKE_<case>).
#include "hakoniwa/sensor_adapter/force_torque_vibration.hpp"
#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

namespace sa = hakoniwa::sensor_adapter;

// Same names and different sizes, as libraries made from one source may have.
// It has external linkage on purpose.
namespace same_name {

#if defined(FAKE_SECOND)
constexpr int kValues = 400;
constexpr double kAnswer = 2.0;
#elif defined(FAKE_IN_PROGRAM)
constexpr int kValues = 40;
constexpr double kAnswer = 3.0;
#else
constexpr int kValues = 1;
constexpr double kAnswer = 1.0;
#endif

struct Model {
    Model();
    double answer() const;
    double values[kValues];
};

Model::Model()
{
    for (double& value : values) {
        value = kAnswer;
    }
}

double Model::answer() const
{
    return values[kValues - 1];
}

class Joint : public sa::IJointSensorAdapter {
public:
    bool reset(std::string&) override { return true; }
    const std::vector<sa::LogColumn>& log_columns() const override { return columns_; }
    void log_values(std::vector<double>& values) const override { values.clear(); }
    bool step(const sa::JointSensorTruth& truth, sa::JointSensorSample& out, std::string&) override;
    sa::JointSensorAdapterCapabilities capabilities() const override { return {}; }

private:
    Model model_;
    std::vector<sa::LogColumn> columns_;
};

bool Joint::step(const sa::JointSensorTruth& truth, sa::JointSensorSample& out, std::string&)
{
    out.updated = true;
    out.sample_time_ns = truth.sim_time_ns;
    out.position = model_.answer();
    return true;
}

std::unique_ptr<sa::IJointSensorAdapter> create(const sa::JointSensorAdapterSetup&, std::string&)
{
    return std::make_unique<Joint>();
}

}  // namespace same_name

#define FAKE_TEXT_(name) #name
#define FAKE_TEXT(name) FAKE_TEXT_(name)
#define FAKE_ENTRY(macro, name) macro(name)

#if defined(FAKE_BAD_ABI)
// Another compiler: what the macro would define, with another text.
extern "C" const char* hako_sensor_adapter_abi_bad_abi() { return "another library"; }
extern "C" const sa::SensorAdapterImplementation* hako_sensor_adapter_implementation_bad_abi()
#else
FAKE_ENTRY(HAKO_SENSOR_ADAPTER_DEFINE_IMPLEMENTATION, FAKE_NAME)
#endif
{
#if defined(FAKE_NO_TABLE)
    return nullptr;
#else
    static const sa::SensorAdapterImplementation implementation = [] {
        sa::SensorAdapterImplementation value;
        value.name = FAKE_TEXT(FAKE_NAME);
        value.create_joint = &same_name::create;
#if defined(FAKE_BAD_VERSION)
        value.version = 999;
#elif defined(FAKE_BAD_NAME)
        value.name = "other";
#endif
        return value;
    }();
    return &implementation;
#endif
}

#if defined(FAKE_SECOND)
HAKO_RAY_CASTER_PROVIDER_DEFINE(second)
{
    static const sa::RayCasterProvider provider = [] {
        sa::RayCasterProvider value;
        value.name = "second";
        value.create_world = [](const sa::RayCastWorldSetup&, std::string&) {
            return std::unique_ptr<sa::IRayCastWorld>();
        };
        return value;
    }();
    return &provider;
}

HAKO_SENSOR_HOST_MODEL_DEFINE(second)
{
    static const sa::HostModelImplementation implementation = [] {
        sa::HostModelImplementation value;
        value.name = "second";
        return value;
    }();
    return &implementation;
}
#endif
