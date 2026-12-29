#pragma once
// Finds implementations by name for a host, and opens their shared libraries when they are
// first asked for (docs/spec/implementation-loader.md).
//
// The host's configuration maps implementation names to shared libraries:
//
//   {"implementations": {"gazebo": "lib/hakoniwa_gazebo_sensors.so"}}
//
// An implementation linked into the host is found by the same call after add_linked().
#include <map>
#include <string>
#include <vector>

#include "hakoniwa/sensor_adapter/force_torque_vibration.hpp"
#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"
#include "hakoniwa/sensor_adapter/sensor_state.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

namespace hakoniwa::sensor_adapter::host {

/// What one implementation offers. adapters is never nullptr; the others are nullptr when it has none.
struct LoadedImplementation {
    const SensorAdapterImplementation* adapters{nullptr};
    const RayCasterProvider* ray_caster{nullptr};
    const HostModelImplementation* host_model{nullptr};
    const SensorStateProvider* state{nullptr};
};

/**
 * @brief The implementations a host can use, by name.
 *
 * Use it at start-up, from one thread. A shared library that was opened stays open until the
 * process ends, so its adapters may outlive the loader.
 */
class ImplementationLoader {
public:
    /// Registers an implementation that is linked into the host.
    bool add_linked(const LoadedImplementation& implementation, std::string& error);

    /// Registers a shared library for name. It is not opened yet.
    bool add_library(const std::string& name, const std::string& path, std::string& error);

    /// Registers the libraries of "implementations" in a JSON file. A relative path is relative to
    /// that file. Other keys are the host's own. A file without "implementations" registers nothing.
    bool add_config(const std::string& config_path, std::string& error);

    /// The implementation of that name, opened now if needed. nullptr and error on failure.
    /// It never returns another implementation instead: report the error and do not start.
    const LoadedImplementation* find(const std::string& name, std::string& error);

    /// Finds every registered implementation and replaces out with copies in name order.
    /// On failure returns false with the error from find() and leaves out unchanged.
    bool load_all(std::vector<LoadedImplementation>& out, std::string& error);

private:
    struct Entry {
        std::string path;  // empty: linked into the host
        bool loaded{false};
        LoadedImplementation implementation;
    };
    std::map<std::string, Entry> entries_;
};

}  // namespace hakoniwa::sensor_adapter::host
