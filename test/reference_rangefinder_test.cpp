#include "hakoniwa/sensor_adapter/reference/reference_rangefinder_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace sa = hakoniwa::sensor_adapter;

namespace {

int failures = 0;
constexpr std::uint64_t step_ns = 2000000;
constexpr double inf = std::numeric_limits<double>::infinity();

void check(bool condition, const std::string& what)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", what.c_str());
        ++failures;
    }
}

bool near(double a, double b) { return std::abs(a - b) < 1e-12; }

class Caster : public sa::IRayCaster {
public:
    double wall = 4;
    std::function<double(const sa::Vector3&, std::size_t)> distance;
    std::vector<sa::Ray> rays;
    double length = 0;
    int calls = 0;
    bool fail = false;

    bool cast(const sa::Ray* input, std::size_t count, double max_distance, sa::RayHit* hits,
              std::string& error) override
    {
        ++calls;
        rays.assign(input, input + count);
        length = max_distance;
        for (std::size_t i = 0; i < count; ++i) {
            const auto& d = input[i].direction;
            const double t = distance ? distance(d, i) : wall / d.x;
            hits[i] = {t >= 0 && t <= length, t};
        }
        if (fail) {
            error = "host failure";
            return false;
        }
        return true;
    }
};

using Adapter = sa::IRangefinderSensorAdapter;
using Json = nlohmann::json;

Json definition()
{
    return Json::parse(R"({"type":"rangefinder","update_rate":500,"range":{"min":1,"max":10}})");
}

std::unique_ptr<Adapter> create(const Json& def, Caster* caster, std::string& error,
                                const std::string& name = "front", bool seeded = true)
{
    sa::RangefinderAdapterSetup setup;
    setup.config_path = std::string(REFERENCE_TEST_DIR) + "/rangefinder.json";
    std::ofstream(setup.config_path) << def;
    setup.physics_step_ns = step_ns;
    setup.ray_caster = caster;
    setup.vehicle_name = "test";
    setup.vehicle_index = 17;
    setup.sensor_name = name;
    setup.has_random_seed = seeded;
    setup.random_seed = 4294967300ULL;
    return sa::reference::ReferenceRangefinderAdapter::create(setup, error);
}

std::unique_ptr<Adapter> make(const Json& def, Caster& caster, const std::string& name = "front", bool seeded = true)
{
    std::string error;
    auto adapter = create(def, &caster, error, name, seeded);
    check(adapter != nullptr, "creation: " + error);
    return adapter;
}

sa::SensorPoseTruth pose(std::uint64_t step)
{
    sa::SensorPoseTruth truth;
    truth.sim_time_ns = step * step_ns;
    return truth;
}

sa::RangeSample sample(Adapter& adapter, std::uint64_t step)
{
    sa::RangeSample out;
    std::string error;
    const bool ok = adapter.step(pose(step), out, error);
    check(ok && out.updated, "sample at step " + std::to_string(step) + ": " + error);
    return out;
}

double logged(Adapter& adapter)
{
    std::vector<double> values;
    adapter.log_values(values);
    check(values.size() == 1, "one logged value");
    return values.empty() ? 0 : values.front();
}

void test_grid()
{
    using Angles = std::pair<double, double>;
    const std::vector<Angles> square = {{-0.4, -0.2}, {0.4, -0.2}, {-0.4, 0.2}, {0.4, 0.2}};
    const std::vector<Angles> grid = {{-0.4, -0.2}, {0, -0.2}, {0.4, -0.2},
                                     {-0.4, 0},    {0, 0},    {0.4, 0},
                                     {-0.4, 0.2},  {0, 0.2},  {0.4, 0.2}};
    for (int count : {1, 4, 7, 9}) {
        Caster caster;
        auto def = definition();
        def["cone"] = {{"horizontal", 0.8}, {"vertical", 0.4}, {"rays", count}};
        def["radiation_type"] = "ultrasound";
        auto adapter = make(def, caster);
        if (!adapter) continue;
        const auto out = sample(*adapter, 0);
        check(out.radiation_type == sa::RadiationType::kUltrasound && out.min_range == 1 && out.max_range == 10 &&
                  out.field_of_view == (count == 1 ? 0 : 0.8) && adapter->capabilities().cone == (count > 1),
              "cone metadata for " + std::to_string(count) + " rays");
        check(near(out.range, 4) && near(logged(*adapter), 4), "flat wall projects to 4 m");
        check(near(caster.length, count == 1 ? 10 : 10 / (std::cos(0.4) * std::cos(0.2))), "cast length");
        check(caster.rays.size() == static_cast<std::size_t>(count), "ray count");
        if (caster.rays.size() != static_cast<std::size_t>(count)) continue;
        double nearest = inf;
        for (int i = 0; i < count; ++i) {
            const auto [yaw, pitch] = count == 1 ? Angles{0, 0} : (count == 4 ? square[i] : grid[i]);
            const auto& ray = caster.rays[i];
            const auto& d = ray.direction;
            check(ray.origin.x == 0 && ray.origin.y == 0 && ray.origin.z == 0 &&
                      near(d.x, std::cos(yaw) * std::cos(pitch)) && near(d.y, std::sin(yaw) * std::cos(pitch)) &&
                      near(d.z, -std::sin(pitch)), "direction " + std::to_string(i) + " of " + std::to_string(count));
            // Plane x + 0.5y - 0.3z = 4, solved for x using the two slopes.
            const double x = 4 / (1 + 0.5 * std::tan(yaw) + 0.3 * std::tan(pitch) / std::cos(yaw));
            nearest = std::min(nearest, x);
        }
        caster.distance = [](const sa::Vector3& d, std::size_t) { return 4 / (d.x + 0.5 * d.y - 0.3 * d.z); };
        check(near(sample(*adapter, 1).range, nearest), "nearest projection on the slanted wall");
    }
}

void test_sphere_and_order()
{
    Caster caster;
    auto def = definition();
    def["cone"] = {{"horizontal", 1.2}, {"vertical", 0.4}, {"rays", 9}};
    auto adapter = make(def, caster);
    if (!adapter) return;
    // A 10 cm sphere centred 5 m along the ray at yaw +0.6.
    const double x = 5 * std::cos(0.6), y = 5 * std::sin(0.6);
    int hits = 0;
    caster.distance = [&](const sa::Vector3& d, std::size_t) {
        const double along = x * d.x + y * d.y;
        const double discriminant = along * along - 25 + 0.01;
        if (discriminant < 0) return inf;
        ++hits;
        return along - std::sqrt(discriminant);
    };
    check(near(sample(*adapter, 0).range, 4.9 * std::cos(0.6)) && hits == 1, "one off-axis sphere hit projects onto x");
    caster.distance = [](const sa::Vector3&, std::size_t i) {
        if (i == 0) return 11.0;
        return i == 4 ? 10.0 : inf;
    };
    check(near(sample(*adapter, 1).range, 11 * std::cos(0.6) * std::cos(0.2)), "a longer slant distance can win");
    for (int i : {0, 4, 8}) {
        caster.distance = [i](const sa::Vector3&, std::size_t j) { return j == static_cast<std::size_t>(i) ? 0.5 : 3; };
        check(sample(*adapter, 2 + i / 4).range == -inf, "a near hit wins in any order");
    }
}

void test_limits()
{
    for (bool limit : {false, true}) {
        Caster caster;
        auto def = definition();
        if (limit) def["no_return"] = "limit";
        def["accuracy"] = Json::parse(R"([{"range":{"min":0,"max":20},"stddev":0.1}])");
        auto adapter = make(def, caster);
        if (!adapter) continue;
        for (int i = 0; i < 3; ++i) {
            caster.wall = i == 0 ? 0.5 : (i == 1 ? 11 : inf);
            const auto out = sample(*adapter, i);
            const double expected = i == 0 ? (limit ? 1 : -inf) : (limit ? 10 : inf);
            check(out.range == expected && out.variance == 0 && out.flags == 0, "out of range without noise");
            check(logged(*adapter) == (i == 0 ? 0.5 : inf), "log the true range on a miss or near hit");
        }
        caster.wall = 1;
        const auto at_min = sample(*adapter, 3);
        check(near(at_min.variance, 0.01), "exactly at minimum is a hit");
        caster.wall = 10;
        check(near(sample(*adapter, 4).variance, 0.01), "exactly at maximum is a hit");
        auto fresh = make(def, caster);
        if (!fresh) continue;
        caster.wall = 1;
        check(sample(*fresh, 0).range == at_min.range, "misses do not use random draws");
    }
    Caster caster;
    auto def = definition();
    def["cone"] = {{"horizontal", 1.2}, {"rays", 9}};
    auto adapter = make(def, caster);
    if (!adapter) return;
    caster.distance = [](const sa::Vector3& d, std::size_t i) { return i == 0 ? 10 / d.x : inf; };
    check(near(sample(*adapter, 0).range, 10), "off-axis hit at maximum");
    caster.distance = {};
    caster.wall = 10.5;
    check(sample(*adapter, 1).range == inf && near(logged(*adapter), 10.5), "projected hit beyond maximum");
}

void test_defaults()
{
    Caster caster;
    auto def = definition();
    def["range"] = {{"max", 10}};
    def["update_rate"] = 2000;
    auto adapter = make(def, caster, "front", false);
    if (!adapter) return;
    const auto caps = adapter->capabilities();
    check(caps.requires_ray_caster && !caps.requires_renderer && !caps.cone && !caps.noise &&
              !caps.range_dependent_accuracy && !caps.resolution && caps.deterministic_with_seed,
          "default capabilities");
    caster.wall = 0;
    const auto out = sample(*adapter, 0);
    check(out.radiation_type == sa::RadiationType::kLaser && out.field_of_view == 0 && out.min_range == 0 &&
              out.range == 0 && out.variance == 0 && caster.rays.size() == 1, "default single laser ray");
    caster.wall = 10;
    check(sample(*adapter, 1).range == 10, "period is at least one step and maximum is inclusive");
}

void test_accuracy()
{
    Caster caster;
    auto def = definition();
    def["radiation_type"] = "infrared";
    def["accuracy"] = Json::parse(R"([{"range":{"min":1,"max":3},"stddev":0.1},
                                     {"range":{"min":3,"max":6},"percent":5}])");
    auto adapter = make(def, caster);
    auto unseeded = make(def, caster, "front", false);
    if (!adapter || !unseeded) return;
    const auto caps = adapter->capabilities();
    check(caps.noise && caps.range_dependent_accuracy && !caps.resolution && caps.deterministic_with_seed &&
              !unseeded->capabilities().deterministic_with_seed, "accuracy and seed capabilities");
    caster.wall = 3;
    auto out = sample(*adapter, 0);
    check(out.radiation_type == sa::RadiationType::kInfrared && near(out.variance, 0.01), "first band at shared edge");
    caster.wall = 4;
    check(near(sample(*adapter, 1).variance, 0.04), "five percent of 4 m");
    caster.wall = 7;
    out = sample(*adapter, 2);
    check(out.range == 7 && out.variance == 0, "no matching band");

    def.erase("accuracy");
    def["range"] = {{"min", 1.1}, {"max", 9.9}, {"resolution", 0.5}};
    adapter = make(def, caster, "front", false);
    if (!adapter) return;
    check(adapter->capabilities().resolution && adapter->capabilities().deterministic_with_seed,
          "resolution alone is deterministic");
    caster.wall = 1.1;
    out = sample(*adapter, 0);
    check(out.range == 1.1 && out.flags == sa::kSensorFlagSaturated, "round below minimum and clamp");
    caster.wall = 9.9;
    out = sample(*adapter, 1);
    check(out.range == 9.9 && out.flags == sa::kSensorFlagSaturated, "round above maximum and clamp");
    caster.wall = 2.25;
    out = sample(*adapter, 2);
    check(out.range == 2.5 && out.flags == 0 && logged(*adapter) == 2.25, "round a tie and clear saturation");
}

Json noisy()
{
    auto def = definition();
    def["accuracy"] = Json::parse(R"([{"range":{"min":1,"max":10},"stddev":0.2}])");
    return def;
}

void test_time_and_retry()
{
    Caster caster;
    auto def = noisy();
    def["update_rate"] = 200;  // 2.5 steps, rounded to 3
    auto adapter = make(def, caster);
    auto control = make(def, caster);
    if (!adapter || !control) return;
    const auto& columns = adapter->log_columns();
    check(columns.size() == 1 && columns[0].name == "true_range" && columns[0].unit == "m", "log column");
    const auto first = sample(*adapter, 0);
    check(first.range == sample(*control, 0).range, "same initial sample");
    caster.wall = 5;
    std::string error;
    sa::RangeSample out;
    for (int i : {1, 2}) {
        check(adapter->step(pose(i), out, error) && !out.updated && out.sample_time_ns == 0 &&
                  out.range == first.range && out.variance == first.variance && logged(*adapter) == 4,
              "hold between samples");
        check(control->step(pose(i), out, error), "control hold");
    }
    check(caster.calls == 2, "no casts during hold");
    check(!adapter->step(pose(4), out, error) && !error.empty() && caster.calls == 2, "wrong time before a sample");
    caster.fail = true;
    check(!adapter->step(pose(3), out, error) && error.find("host failure") != std::string::npos &&
              logged(*adapter) == 4 && out.range == first.range, "failed cast keeps sample and log");
    caster.fail = false;
    const auto retry = sample(*adapter, 3);
    check(retry.sample_time_ns == 3 * step_ns && retry.range == sample(*control, 3).range && logged(*adapter) == 5,
          "retry uses the next draw of the uninterrupted stream");
    caster.wall = 4;
    check(adapter->reset(error) && sample(*adapter, 0).range == first.range, "reset restarts time and noise");
}

void test_noise()
{
    Caster caster;
    auto def = noisy();
    auto a = make(def, caster);
    auto b = make(def, caster);
    auto c = make(def, caster);
    auto other = make(def, caster, "back");
    if (!a || !b || !c || !other) return;
    // FNV-1a of 4294967300/test/17/front/accuracy.
    std::mt19937 engine(908465507u);
    std::vector<double> sequence;
    bool identical = true, different = false, expected = true;
    for (int i = 0; i < 1000; ++i) {
        const double x = sample(*a, i).range;
        const double y = sample(*b, i).range;
        const double z = sample(*c, i).range;
        identical &= std::memcmp(&x, &y, sizeof(x)) == 0 && std::memcmp(&x, &z, sizeof(x)) == 0;
        different |= sample(*other, i).range != x;
        const double radius = std::sqrt(-2 * std::log((engine() + 0.5) / 4294967296.0));
        const double angle = std::acos(-1.0) * (engine() + 0.5) / 2147483648.0;
        expected &= near(x, 4 + 0.2 * radius * std::cos(angle));
        sequence.push_back(x);
    }
    check(identical && different, "1000 byte-identical ranges for three instances and a different stream by name");
    check(expected, "seed and two draws per Gaussian");
    std::string error;
    check(a->reset(error), "reset");
    bool replay = true;
    for (int i = 0; i < 1000; ++i) replay &= sample(*a, i).range == sequence[i];
    check(replay, "reset replays the sequence");

    constexpr int count = 100000;
    double sum = 0, squares = 0;
    for (int i = 0; i < count; ++i) {
        const double delta = sample(*a, 1000 + i).range - 4;
        sum += delta;
        squares += delta * delta;
    }
    const double mean = sum / count;
    const double sigma = std::sqrt(squares / count - mean * mean);
    check(std::abs(mean) < 0.004 && std::abs(sigma - 0.2) < 0.004, "Gaussian mean and standard deviation");

    def["range"]["resolution"] = 0.1;
    auto rounded = make(def, caster);
    if (!rounded) return;
    for (int i = 0; i < 1000; ++i) {
        check(near(sample(*rounded, i).range, std::round(sequence[i] / 0.1) * 0.1), "round after noise");
    }
    def["range"] = {{"min", 4}, {"max", 10}};
    auto clipped = make(def, caster);
    if (!clipped) return;
    for (int i = 0; i < 1000; ++i) {
        const auto out = sample(*clipped, i);
        const auto flags = sequence[i] < 4 ? sa::kSensorFlagSaturated : 0u;
        check(out.range == std::max(4.0, sequence[i]) && out.flags == flags && near(out.variance, 0.04),
              "clamp noisy values and preserve variance");
    }
}

void test_refusals()
{
    Caster caster;
    std::string error;
    auto def = definition();
    check(!create(def, nullptr, error) && !error.empty(), "missing ray caster");
    auto refuse = [&](const Json& bad, const std::string& key) {
        error.clear();
        const bool rejected = !create(bad, &caster, error);
        check(rejected && !error.empty() && error.find(key) != std::string::npos, "refuse " + bad.dump() + ": " + error);
    };
    for (const char* key : {"type", "update_rate", "range"}) {
        auto bad = def;
        bad.erase(key);
        refuse(bad, key);
    }
    for (const auto& patch : {
             R"({"type":"lidar"})", R"({"update_rate":0})", R"({"radiation_type":"other"})",
             R"({"no_return":"zero"})", R"({"range":{"min":-1,"max":2}})", R"({"range":{"min":2,"max":2}})",
             R"({"range":{"min":1}})", R"({"range":{"max":2,"resolution":-1}})", R"({"cone":null})",
             R"({"cone":{"rays":0}})", R"({"cone":{"rays":1.5}})", R"({"cone":{"horizontal":-0.1}})",
             R"({"cone":{"vertical":3.141592653589793}})", R"({"cone":{"horizontal":4}})",
             R"({"accuracy":{}})", R"({"accuracy":[{"stddev":1}]})",
             R"({"accuracy":[{"range":{"min":1,"max":2}}]})",
             R"({"accuracy":[{"range":{"min":1,"max":2},"stddev":1,"percent":2}]})",
             R"({"accuracy":[{"range":{"min":1,"max":2},"stddev":-1}]})",
             R"({"accuracy":[{"range":{"min":1,"max":2},"percent":-1}]})",
             R"({"accuracy":[{"range":{"min":2,"max":1},"stddev":1}]})"}) {
        auto bad = def;
        bad.update(Json::parse(patch));
        refuse(bad, "");
    }
    auto bad = noisy();
    bad["extra"] = 1;
    refuse(bad, "extra");
    bad = noisy();
    bad["cone"]["width"] = 1;
    refuse(bad, "width");
    bad = noisy();
    bad["range"]["step"] = 1;
    refuse(bad, "step");
    bad = noisy();
    bad["accuracy"][0]["bias"] = 1;
    refuse(bad, "bias");
    bad = noisy();
    bad["accuracy"][0]["range"]["resolution"] = 1;
    refuse(bad, "resolution");
}

}  // namespace

int main()
{
    test_grid();
    test_sphere_and_order();
    test_limits();
    test_defaults();
    test_accuracy();
    test_time_and_retry();
    test_noise();
    test_refusals();
    if (failures) {
        std::fprintf(stderr, "%d check(s) failed\n", failures);
        return 1;
    }
    std::puts("reference rangefinder: all checks passed");
    return 0;
}
