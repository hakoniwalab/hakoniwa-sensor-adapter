#pragma once

// Reference touch sensor (docs/spec/touch.md). Only samples can change the pressed state.

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hakoniwa/sensor_adapter/reference/reference_definition.hpp"
#include "hakoniwa/sensor_adapter/touch_sensor_adapter.hpp"

namespace hakoniwa::sensor_adapter::reference {

class ReferenceTouchAdapter final : public ITouchSensorAdapter, public ISensorState {
public:
    static std::unique_ptr<ITouchSensorAdapter> create(const TouchAdapterSetup& setup, std::string& error)
    {
        auto adapter = std::unique_ptr<ReferenceTouchAdapter>(new ReferenceTouchAdapter());
        if (!adapter->configure(setup, error)) {
            return nullptr;
        }
        return adapter;
    }

    bool step(const TouchTruth& truth, TouchSample& out, std::string& error) override
    {
        const std::uint64_t expected = step_index_ * physics_step_ns_;
        if (truth.sim_time_ns != expected) {
            error = sensor_name_ + ": step time " + std::to_string(truth.sim_time_ns) + " ns, expected " +
                    std::to_string(expected) + " ns";
            return false;
        }
        const bool sample_now = step_index_ % period_ == 0;
        if (sample_now) {
            const double value = measure_force_ ? truth.force : truth.travel;
            if (!std::isfinite(value)) {
                error = sensor_name_ + (measure_force_ ? ": force" : ": travel") + " must be finite";
                return false;
            }
            held_.pressed = value >= (held_.pressed ? release_ : press_);
            held_.sample_time_ns = truth.sim_time_ns;
            held_.has_force = measure_force_;
            held_.force = measure_force_ ? value : 0.0;
            true_travel_ = provides_travel_ ? truth.travel : 0.0;
            true_force_ = provides_force_ ? truth.force : 0.0;
        }
        out = held_;
        out.updated = sample_now;
        ++step_index_;
        return true;
    }

    SensorStateInfo info() const override { return {"reference/touch", 1, false, release_ < press_}; }

    void settings(ISettings& out) const override
    {
        state::setting(out, "physics_step_ns", physics_step_ns_);
        state::setting(out, "period_ns", period_ * physics_step_ns_);
        state::setting(out, "measure_force", measure_force_);
        state::setting(out, "threshold.press", press_);
        state::setting(out, "threshold.release", release_);
    }

    void state(IStateIo& io) override
    {
        detail::sample_clock(io, step_index_, held_.sample_time_ns, physics_step_ns_, period_);
        state::value(io, "pressed", held_.pressed, 1);
        state::value(io, "force", held_.force);
        state::value(io, "has_force", held_.has_force, measure_force_ ? 1 : 0);
        state::value(io, "flags", held_.flags, 0);
        state::value(io, "true_travel", true_travel_);
        state::value(io, "true_force", true_force_);
    }

    TouchAdapterCapabilities capabilities() const override
    {
        TouchAdapterCapabilities c;
        c.travel = true;
        c.force = true;
        c.hysteresis = true;
        c.deterministic_with_seed = true;
        c.thread_safe_across_instances = true;
        return c;
    }

    bool reset(std::string&) override
    {
        step_index_ = 0;
        held_ = {};
        true_travel_ = 0.0;
        true_force_ = 0.0;
        return true;
    }

    const std::vector<LogColumn>& log_columns() const override { return columns_; }

    void log_values(std::vector<double>& values) const override
    {
        values = {true_travel_, true_force_, held_.pressed ? 1.0 : 0.0};
    }

private:
    ReferenceTouchAdapter() = default;

    bool configure(const TouchAdapterSetup& setup, std::string& error)
    {
        sensor_name_ = setup.sensor_name;
        physics_step_ns_ = setup.physics_step_ns;
        provides_travel_ = setup.provides_travel;
        provides_force_ = setup.provides_force;
        const std::string& path = setup.config_path;
        detail::Json def;
        double update_rate = 0.0;
        if (!detail::read_definition(path, def, error) ||
            !detail::check_keys(def, "touch", {"update_rate", "measure", "threshold"}, path, error) ||
            !detail::read_number(def, "update_rate", path, update_rate, error) ||
            !detail::sample_period_steps(update_rate, physics_step_ns_, sensor_name_, period_, error)) {
            return false;
        }
        if (!def.contains("measure") || (def.at("measure") != "travel" && def.at("measure") != "force")) {
            error = path + ": measure must be travel or force";
            return false;
        }
        measure_force_ = def.at("measure") == "force";
        if (!(measure_force_ ? provides_force_ : provides_travel_)) {
            error = sensor_name_ + ": the host does not provide " + def.at("measure").get<std::string>();
            return false;
        }
        if (!def.contains("threshold") || !def.at("threshold").is_object()) {
            error = path + ": threshold must be an object";
            return false;
        }
        const auto& threshold = def.at("threshold");
        for (const auto& item : threshold.items()) {
            if (item.key() != "press" && item.key() != "release") {
                error = path + ": unknown key threshold." + item.key();
                return false;
            }
        }
        if (!detail::read_number(threshold, "press", path, press_, error)) {
            return false;
        }
        release_ = press_;
        if (threshold.contains("release") && !detail::read_number(threshold, "release", path, release_, error)) {
            return false;
        }
        if (press_ <= 0.0 || release_ <= 0.0 || release_ > press_) {
            error = path + ": thresholds must satisfy 0 < release <= press";
            return false;
        }
        return true;
    }

    std::string sensor_name_;
    std::uint64_t physics_step_ns_{0};
    std::uint64_t period_{1};
    std::uint64_t step_index_{0};
    bool provides_travel_{false};
    bool provides_force_{false};
    bool measure_force_{false};
    double press_{0.0};
    double release_{0.0};
    TouchSample held_{};
    double true_travel_{0.0};
    double true_force_{0.0};
    const std::vector<LogColumn> columns_{{"true_travel", "m"}, {"true_force", "N"}, {"pressed", "1"}};
};

}  // namespace hakoniwa::sensor_adapter::reference
