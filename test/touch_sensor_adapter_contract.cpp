// Drive a touch sensor through the interface without a definition file.
#include "hakoniwa/sensor_adapter/touch_sensor_adapter.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace sa = hakoniwa::sensor_adapter;

namespace {

int failures = 0;

void check(bool condition, const char* what)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", what);
        ++failures;
    }
}

// A force switch with a single threshold, sampled every other step.
class ForceSwitch : public sa::ITouchSensorAdapter {
public:
    explicit ForceSwitch(const sa::TouchAdapterSetup& setup) : step_ns_(setup.physics_step_ns) {}

    bool step(const sa::TouchTruth& truth, sa::TouchSample& out, std::string& error) override
    {
        if (truth.sim_time_ns != next_time_ns_) {
            error = "sim_time_ns must advance by physics_step_ns from 0";
            return false;
        }
        if (next_time_ns_ % (2 * step_ns_) == 0) {
            if (!std::isfinite(truth.force)) {
                error = "force must be finite";
                return false;
            }
            last_ = {true, truth.sim_time_ns, truth.force >= 2.0, truth.force, true, 0};
        } else {
            last_.updated = false;
        }
        next_time_ns_ += step_ns_;
        out = last_;
        return true;
    }

    bool reset(std::string&) override
    {
        next_time_ns_ = 0;
        last_ = {};
        return true;
    }

    sa::TouchAdapterCapabilities capabilities() const override
    {
        sa::TouchAdapterCapabilities caps;
        caps.force = true;
        caps.deterministic_with_seed = true;
        caps.thread_safe_across_instances = true;
        return caps;
    }

    const std::vector<sa::LogColumn>& log_columns() const override { return columns_; }
    void log_values(std::vector<double>& values) const override
    {
        values = {0.0, last_.force, last_.pressed ? 1.0 : 0.0};
    }

private:
    std::uint64_t step_ns_;
    std::uint64_t next_time_ns_{0};
    sa::TouchSample last_{};
    const std::vector<sa::LogColumn> columns_{{"true_travel", "m"}, {"true_force", "N"}, {"pressed", "1"}};
};

}  // namespace

int main()
{
    sa::TouchAdapterSetup setup;
    check(setup.sensor_name == "touch" && !setup.provides_travel && !setup.provides_force, "setup defaults");
    setup.provides_force = true;
    ForceSwitch sensor(setup);
    sa::ITouchSensorAdapter& adapter = sensor;
    check(adapter.capabilities().force && !adapter.capabilities().travel, "force only");
    std::string error;
    sa::TouchSample out;
    const auto dt = setup.physics_step_ns;
    check(adapter.step({0, 0.0, 2.0}, out, error) && out.updated && out.pressed && out.has_force && out.force == 2.0,
          "pressed at the threshold");
    check(adapter.step({dt, 0.0, 0.0}, out, error) && !out.updated && out.pressed && out.sample_time_ns == 0 &&
              out.has_force && out.force == 2.0,
          "held between samples");
    check(!adapter.step({3 * dt}, out, error) && !error.empty(), "skipped time is an error");
    check(adapter.step({2 * dt, 0.0, 1.0}, out, error) && out.updated && !out.pressed && out.sample_time_ns == 2 * dt,
          "released below the threshold");
    check(adapter.reset(error) && adapter.step({}, out, error) && out.updated && !out.pressed, "reset to time 0");
    if (failures == 0) std::printf("touch_sensor_adapter_contract: OK\n");
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
