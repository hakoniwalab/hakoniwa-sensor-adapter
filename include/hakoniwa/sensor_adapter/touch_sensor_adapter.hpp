#pragma once

#include <cstdint>
#include <string>

#include "hakoniwa/sensor_adapter/sensor_adapter.hpp"

namespace hakoniwa::sensor_adapter {

/// Setup of a touch sensor adapter (sensor_name is "touch" by default).
struct TouchAdapterSetup : SensorAdapterSetup {
    TouchAdapterSetup() { sensor_name = "touch"; }
    /// Which values of TouchTruth the host fills in, the same for the whole run.
    bool provides_travel{false};
    bool provides_force{false};
};

/**
 * @brief True values of one touch sensor for one physics step (docs/design/touch-sensor-adapter.md).
 *
 * A button moves: its truth is the travel. A contact surface does not: its truth is the force.
 * A host gives what its physics has and says which in TouchAdapterSetup.
 */
struct TouchTruth {
    /// Simulation time of this step [ns]. Starts at 0 and grows by physics_step_ns.
    std::uint64_t sim_time_ns{0};
    /// How far the button is pushed in from its free position [m], positive when pushed.
    double travel{0.0};
    /// Sum of the normal forces that press on the sensing surface [N], never negative.
    double force{0.0};
};

/// Output of one step. Held between measurements.
struct TouchSample {
    /// True when the adapter measured a new value in this step.
    bool updated{false};
    /// Simulation time at which the value was measured [ns].
    std::uint64_t sample_time_ns{0};
    bool pressed{false};
    /// Measured force [N]; meaningful when has_force. An on/off switch reports none.
    double force{0.0};
    bool has_force{false};
    /// SensorFlag bits.
    std::uint32_t flags{0};
};

/// What the adapter implements. A feature it lacks is declared false, never faked.
struct TouchAdapterCapabilities {
    /// Decides from the travel / from the force.
    bool travel{false};
    bool force{false};
    /// Different thresholds for pressing and releasing.
    bool hysteresis{false};
    /// Same seed, same inputs and same call order give the same values.
    bool deterministic_with_seed{false};
    /// Different instances may be called from different threads at the same time.
    bool thread_safe_across_instances{false};
};

/// One touch sensor: an on/off button, a bumper, or a contact that also reports its force.
class ITouchSensorAdapter : public ISensorAdapter {
public:
    /// Advances one physics step. Returns false and sets error on failure.
    virtual bool step(const TouchTruth& truth, TouchSample& out, std::string& error) = 0;
    virtual TouchAdapterCapabilities capabilities() const = 0;
};

}  // namespace hakoniwa::sensor_adapter
