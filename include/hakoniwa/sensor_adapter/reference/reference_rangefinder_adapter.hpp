#pragma once

// Reference rangefinder: a single ray, or a cone of rays such as an ultrasonic sensor
// (docs/spec/rangefinder.md, docs/design/reference-rangefinder.md). An error appears only
// when the definition has accuracy or range.resolution.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <initializer_list>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "hakoniwa/sensor_adapter/rangefinder_sensor_adapter.hpp"
#include "hakoniwa/sensor_adapter/reference/reference_definition.hpp"

namespace hakoniwa::sensor_adapter::reference {

class ReferenceRangefinderAdapter final : public IRangefinderSensorAdapter {
public:
    static std::unique_ptr<IRangefinderSensorAdapter> create(const RangefinderAdapterSetup& setup, std::string& error)
    {
        try {
            auto adapter = std::unique_ptr<ReferenceRangefinderAdapter>(new ReferenceRangefinderAdapter());
            if (adapter->configure(setup, error)) {
                return adapter;
            }
        } catch (const std::exception& e) {
            error = setup.config_path + ": " + e.what();
        }
        return nullptr;
    }

    bool step(const SensorPoseTruth& truth, RangeSample& out, std::string& error) override
    {
        const std::uint64_t expected = step_index_ * physics_step_ns_;
        if (truth.sim_time_ns != expected) {
            error = sensor_name_ + ": step time " + std::to_string(truth.sim_time_ns) + " ns, expected " +
                    std::to_string(expected) + " ns";
            return false;
        }
        const bool sample_now = step_index_ % period_ == 0;
        if (sample_now) {
            try {
                if (!caster_->cast(rays_.data(), rays_.size(), cast_length_, hits_.data(), error)) {
                    error = sensor_name_ + ": ray cast failed: " + error;
                    return false;
                }
            } catch (const std::exception& e) {
                error = sensor_name_ + ": ray cast failed: " + e.what();
                return false;
            }
            measure();
            sample_.sample_time_ns = truth.sim_time_ns;
        }
        out = sample_;
        out.updated = sample_now;
        ++step_index_;
        return true;
    }

    RangefinderAdapterCapabilities capabilities() const override { return capabilities_; }

    bool reset(std::string& error) override
    {
        (void)error;
        step_index_ = 0;
        random_.seed(seed_);
        true_range_ = inf;
        sample_.sample_time_ns = 0;
        sample_.range = inf;
        sample_.variance = 0.0;
        sample_.flags = 0;
        return true;
    }

    const std::vector<LogColumn>& log_columns() const override { return columns_; }

    void log_values(std::vector<double>& values) const override { values.assign(1, true_range_); }

private:
    ReferenceRangefinderAdapter() = default;

    static constexpr double inf = std::numeric_limits<double>::infinity();
    static constexpr double pi = 3.14159265358979323846;

    struct Band {
        double min;
        double max;
        double value;
        bool percent;
    };

    static bool check_object(const detail::Json& object, const std::string& where,
                             std::initializer_list<std::string> keys, std::string& error)
    {
        if (!object.is_object()) {
            error = where + " must be an object";
            return false;
        }
        for (const auto& item : object.items()) {
            if (std::find(keys.begin(), keys.end(), item.key()) == keys.end()) {
                error = where + ": unknown key \"" + item.key() + "\"";
                return false;
            }
        }
        return true;
    }

    bool configure(const RangefinderAdapterSetup& setup, std::string& error)
    {
        sensor_name_ = setup.sensor_name;
        physics_step_ns_ = setup.physics_step_ns;
        caster_ = setup.ray_caster;
        if (!caster_) {
            error = sensor_name_ + ": the rangefinder needs the host's ray caster";
            return false;
        }
        const auto& path = setup.config_path;
        detail::Json def;
        if (!detail::read_definition(path, def, error) ||
            !detail::check_keys(def, "rangefinder", {"update_rate", "radiation_type", "cone", "range", "no_return",
                                                     "accuracy"}, path, error)) {
            return false;
        }
        double rate;
        if (!detail::read_number(def, "update_rate", path, rate, error)) {
            return false;
        }
        if (rate > 0 && physics_step_ns_ > 0 && 1e9 / rate / physics_step_ns_ >= 0x1p64) {
            error = path + ": update_rate is too small";
            return false;
        }
        if (!detail::sample_period_steps(rate, physics_step_ns_, sensor_name_, period_, error)) {
            return false;
        }
        if (def.contains("radiation_type")) {
            const auto& type = def.at("radiation_type");
            if (type == "infrared") {
                sample_.radiation_type = RadiationType::kInfrared;
            } else if (type == "ultrasound") {
                sample_.radiation_type = RadiationType::kUltrasound;
            } else if (type != "laser") {
                error = path + ": unknown radiation_type";
                return false;
            }
        }
        if (def.contains("no_return")) {
            limit_ = def.at("no_return") == "limit";
            if (!limit_ && def.at("no_return") != "inf") {
                error = path + ": no_return must be inf or limit";
                return false;
            }
        }
        if (!def.contains("range")) {
            error = path + ": range is required";
            return false;
        }
        const auto& range = def.at("range");
        if (!check_object(range, "range", {"min", "max", "resolution"}, error) ||
            !detail::read_number(range, "max", "range", sample_.max_range, error) ||
            (range.contains("min") && !detail::read_number(range, "min", "range", sample_.min_range, error)) ||
            (range.contains("resolution") && !detail::read_number(range, "resolution", "range", resolution_, error))) {
            return false;
        }
        if (sample_.min_range < 0 || sample_.min_range >= sample_.max_range || resolution_ < 0) {
            error = path + ": range must satisfy 0 <= min < max and resolution >= 0";
            return false;
        }
        if (!read_cone(def.value("cone", detail::Json::object()), error) ||
            !read_accuracy(def.value("accuracy", detail::Json::array()), error)) {
            return false;
        }
        capabilities_.requires_ray_caster = true;
        capabilities_.thread_safe_across_instances = true;
        capabilities_.cone = rays_.size() > 1;
        capabilities_.resolution = resolution_ > 0;
        capabilities_.range_dependent_accuracy = !bands_.empty();
        capabilities_.deterministic_with_seed = setup.has_random_seed || !capabilities_.noise;
        if (capabilities_.noise) {
            seed_ = setup.has_random_seed ? accuracy_seed(setup) : std::random_device{}();
        }
        return reset(error);
    }

    bool read_cone(const detail::Json& cone, std::string& error)
    {
        if (!check_object(cone, "cone", {"horizontal", "vertical", "rays"}, error)) {
            return false;
        }
        double h = 0, v = 0;
        if ((cone.contains("horizontal") && !detail::read_number(cone, "horizontal", "cone", h, error)) ||
            (cone.contains("vertical") && !detail::read_number(cone, "vertical", "cone", v, error))) {
            return false;
        }
        if (h < 0 || h >= pi || v < 0 || v >= pi) {
            error = "cone angles must be in [0, pi)";
            return false;
        }
        std::size_t count = 1;
        if (cone.contains("rays")) {
            const auto& n = cone.at("rays");
            if (!n.is_number_integer() || n.get<double>() < 1 || n.get<double>() > rays_.max_size()) {
                error = "cone.rays must be a positive integer";
                return false;
            }
            count = n.get<std::size_t>();
        }
        sample_.field_of_view = count == 1 ? 0.0 : std::max(h, v);
        rays_.resize(count);
        hits_.resize(count);
        const auto side = static_cast<std::size_t>(std::ceil(std::sqrt(static_cast<double>(count))));
        double min_x = 1.0;
        for (std::size_t i = 0; i < count; ++i) {
            const double yaw = side == 1 ? 0 : (static_cast<double>(i % side) / (side - 1) - 0.5) * h;
            const double pitch = side == 1 ? 0 : (static_cast<double>(i / side) / (side - 1) - 0.5) * v;
            const double x = std::cos(pitch) * std::cos(yaw);
            rays_[i].direction = {x, std::cos(pitch) * std::sin(yaw), -std::sin(pitch)};
            min_x = std::min(min_x, x);
        }
        cast_length_ = sample_.max_range / min_x;
        return true;
    }

    bool read_accuracy(const detail::Json& accuracy, std::string& error)
    {
        if (!accuracy.is_array()) {
            error = "accuracy must be an array";
            return false;
        }
        for (const auto& entry : accuracy) {
            if (!check_object(entry, "accuracy", {"range", "stddev", "percent"}, error)) {
                return false;
            }
            if (!entry.contains("range") || entry.contains("stddev") == entry.contains("percent")) {
                error = "accuracy needs a range and exactly one of stddev or percent";
                return false;
            }
            const auto& range = entry.at("range");
            Band band{};
            band.percent = entry.contains("percent");
            if (!check_object(range, "accuracy.range", {"min", "max"}, error) ||
                !detail::read_number(range, "min", "accuracy.range", band.min, error) ||
                !detail::read_number(range, "max", "accuracy.range", band.max, error) ||
                !detail::read_number(entry, band.percent ? "percent" : "stddev", "accuracy", band.value, error)) {
                return false;
            }
            if (band.min >= band.max || band.value < 0) {
                error = "accuracy needs min < max and nonnegative stddev or percent";
                return false;
            }
            bands_.push_back(band);
            capabilities_.noise |= band.value > 0;
        }
        return true;
    }

    static std::uint32_t accuracy_seed(const RangefinderAdapterSetup& setup)
    {
        const std::string key = std::to_string(setup.random_seed) + "/" + setup.vehicle_name + "/" +
                                std::to_string(setup.vehicle_index) + "/" + setup.sensor_name + "/accuracy";
        std::uint32_t hash = 2166136261u;
        for (unsigned char byte : key) {
            hash = (hash ^ byte) * 16777619u;
        }
        return hash;
    }

    double gaussian()
    {
        // Box-Muller: two draws, each moved to the middle of its step so that it is never 0 or 1.
        const double u = (random_() + 0.5) / 0x1p32;
        const double v = (random_() + 0.5) / 0x1p32;
        return std::sqrt(-2 * std::log(u)) * std::cos(2 * pi * v);
    }

    void measure()
    {
        true_range_ = inf;
        for (std::size_t i = 0; i < hits_.size(); ++i) {
            if (hits_[i].hit) {
                true_range_ = std::min(true_range_, hits_[i].distance * rays_[i].direction.x);
            }
        }
        sample_.flags = 0;
        sample_.variance = 0;
        if (true_range_ < sample_.min_range) {
            sample_.range = limit_ ? sample_.min_range : -inf;
            return;
        }
        if (true_range_ > sample_.max_range) {
            sample_.range = limit_ ? sample_.max_range : inf;
            return;
        }
        double value = true_range_;
        for (const auto& band : bands_) {
            if (band.min <= true_range_ && true_range_ <= band.max) {
                const double sigma = band.percent ? true_range_ * (band.value / 100) : band.value;
                sample_.variance = sigma * sigma;
                if (sigma > 0) {
                    value += sigma * gaussian();
                }
                break;
            }
        }
        if (resolution_ > 0) {
            value = std::round(value / resolution_) * resolution_;
        }
        sample_.range = std::clamp(value, sample_.min_range, sample_.max_range);
        if (sample_.range != value) {
            sample_.flags = kSensorFlagSaturated;
        }
    }

    std::string sensor_name_;
    IRayCaster* caster_{nullptr};
    std::uint64_t physics_step_ns_{0};
    std::uint64_t period_{1};
    std::uint64_t step_index_{0};
    std::vector<Ray> rays_;
    std::vector<RayHit> hits_;
    double cast_length_{0};
    bool limit_{false};
    double resolution_{0};
    std::vector<Band> bands_;
    std::uint32_t seed_{0};
    std::mt19937 random_;
    RangefinderAdapterCapabilities capabilities_;
    RangeSample sample_;
    double true_range_{inf};
    const std::vector<LogColumn> columns_{{"true_range", "m"}};
};

}  // namespace hakoniwa::sensor_adapter::reference
