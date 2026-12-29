// SST-010 to SST-060 through the implementation's factories and state provider.
#include "sensor_state_test_support.hpp"

#include "hakoniwa/sensor_adapter/host/implementation_loader.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>

namespace sa = hakoniwa::sensor_adapter;
namespace st = sa::state_test;
using sa::host::ImplementationLoader;
using sa::host::LoadedImplementation;

HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(reference);
HAKO_SENSOR_STATE_PROVIDER_DECLARE(reference);

namespace {

constexpr std::uint64_t kStepNs = 1000000;
constexpr std::size_t kPeriod = 8;

void require(bool ok, const std::string& message)
{
    if (!ok) throw std::runtime_error(message);
}

template <class Setup>
Setup setup(const std::string& name, const std::string& json)
{
    Setup s;
    s.sensor_name = name;
    s.physics_step_ns = kStepNs;
    s.config_path = std::string(STATE_TEST_DIR) + "/state_" + name + ".json";
    std::ofstream file(s.config_path);
    file << json;
    file.close();
    require(file.good(), "cannot write definition for " + name);
    return s;
}

template <class Factory, class Setup>
auto factory(Factory create, const Setup& config)
{
    return [=] {
        std::string error;
        auto sensor = create(config, error);
        require(sensor != nullptr, error);
        return sensor;
    };
}

template <class Adapter, class Truth, class Sample>
void measure(Adapter& sensor, const Truth& truth, Sample& sample)
{
    std::string error;
    if (!sensor.step(truth, sample, error)) throw std::runtime_error(error);
}

template <class Adapter, class Sample>
std::vector<double> values(Adapter& sensor, const Sample& sample, std::initializer_list<double> fields)
{
    std::vector<double> row;
    sensor.log_values(row);
    row.push_back(sample.updated);
    row.push_back(static_cast<double>(sample.sample_time_ns));
    row.push_back(sample.flags);
    row.insert(row.end(), fields);
    return row;
}

template <class Make, class Step>
void round_trips(const sa::SensorStateProvider& provider, Make make, Step step, const std::string& type,
                 bool noise = false, bool history = false)
{
    auto sensor = make();
    auto* state = provider.find(*sensor);
    require(state != nullptr, "missing state for " + type);
    const auto info = state->info();
    require(info.type && type == info.type && info.version == 1 && info.noise == noise && info.history == history,
            "wrong state info for " + type);
    for (std::size_t n : {0, 1, 2, 3, 4, 5, 9, 13}) {
        try {
            st::check_restore(make, step, provider.find, n, 3 * kPeriod);
        } catch (const std::exception& e) {
            throw std::runtime_error(type + " after " + std::to_string(n) + " steps: " + e.what());
        }
    }
}

void joint_and_wrench(const LoadedImplementation& impl)
{
    const auto config = setup<sa::JointSensorAdapterSetup>("joint", R"({"type":"joint","update_rate":125})");
    const auto joint = factory(impl.adapters->create_joint, config);
    round_trips(*impl.state, joint, [](auto& sensor, std::size_t i) {
        sa::JointSensorTruth truth;
        truth.sim_time_ns = i * kStepNs;
        truth.position = i == 0 ? -0.0 : i * 0.1;
        truth.velocity = -0.2 * i;
        truth.actuator_torque = 1.0 + i;
        truth.transmitted_torque = 2.0 - i;
        truth.has_transmitted_torque = i % (2 * kPeriod) == 0;
        sa::JointSensorSample out;
        measure(sensor, truth, out);
        return values(sensor, out, {out.position, out.velocity, out.effort, double(out.has_effort),
                                    double(out.encoder_count)});
    }, "reference/joint");

    const auto ft = setup<sa::ForceTorqueAdapterSetup>("force_torque", R"({"type":"force_torque","update_rate":125})");
    const auto wrench = factory(impl.adapters->create_force_torque, ft);
    round_trips(*impl.state, wrench, [](auto& sensor, std::size_t i) {
        sa::ForceTorqueTruth truth;
        truth.sim_time_ns = i * kStepNs;
        truth.wrench.force = {0.5 * i, 1.0 + i, -1.0 - i};
        truth.wrench.torque = {3.0 - i, 4.0 + i, 5.0 - i};
        sa::ForceTorqueSample out;
        measure(sensor, truth, out);
        const auto& f = out.wrench.force;
        const auto& t = out.wrench.torque;
        return values(sensor, out, {f.x, f.y, f.z, t.x, t.y, t.z});
    }, "reference/force_torque");
}

class Caster : public sa::IRayCaster {
public:
    std::size_t tick{0};

    bool cast(const sa::Ray*, std::size_t count, double, sa::RayHit* hits, std::string&) override
    {
        for (std::size_t i = 0; i < count; ++i) {
            hits[i] = {};
            hits[i].hit = (tick / kPeriod + i) % 5 != 4;
            hits[i].distance = 1.0 + 0.1 * i + 0.01 * (tick % 13);
            hits[i].object_id = static_cast<std::int32_t>(i + tick);
        }
        return true;
    }
};

sa::SensorPoseTruth pose(std::size_t i)
{
    sa::SensorPoseTruth truth;
    truth.sim_time_ns = i * kStepNs;
    truth.position_world = {0.1 * i, -0.5 * i, 2.0 + i};
    truth.orientation_world_to_sensor = {std::cos(0.1 * i), 0.0, std::sin(0.1 * i), 0.0};
    return truth;
}

st::Bytes scan(sa::ILidarSensorAdapter& sensor, std::size_t i)
{
    sa::LidarScan out;
    measure(sensor, pose(i), out);
    st::Bytes bytes;
    const auto append = [&](auto value) {
        const auto* data = reinterpret_cast<const std::byte*>(&value);
        bytes.insert(bytes.end(), data, data + sizeof(value));
    };
    append(out.updated);
    append(out.sample_time_ns);
    append(out.flags);
    const auto& p = out.pose_at_end;
    append(p.sim_time_ns);
    append(p.position_world.x);
    append(p.position_world.y);
    append(p.position_world.z);
    append(p.orientation_world_to_sensor.w);
    append(p.orientation_world_to_sensor.x);
    append(p.orientation_world_to_sensor.y);
    append(p.orientation_world_to_sensor.z);
    for (std::size_t j = 0; j < out.vertical_count * out.horizontal_count; ++j) {
        append(out.ranges[j]);
        append(out.intensities[j]);
    }
    append(out.point_count);
    for (std::size_t j = 0; j < out.point_count; ++j) {
        const auto& point = out.points[j];
        append(point.x);
        append(point.y);
        append(point.z);
        append(point.intensity);
        append(point.ring);
        append(point.time_offset);
        append(point.object_id);
    }
    std::vector<double> log;
    sensor.log_values(log);
    for (auto value : log) append(value);
    return bytes;
}

// Change one entry without depending on its offset in the stream.
template <class T>
st::Bytes damaged(st::Bytes bytes, const char* name, sa::StateType type, T value)
{
    std::size_t pos = 0;
    st::detail::Entry entry;
    while (st::detail::read_entry(bytes, pos, entry)) {
        if (entry.name == name && entry.tag == static_cast<std::uint32_t>(type)) {
            require(entry.size == sizeof(value), "wrong test field size");
            std::memcpy(bytes.data() + entry.offset, &value, sizeof(value));
            return bytes;
        }
    }
    throw std::runtime_error(std::string("missing test field ") + name);
}

void refused(sa::ISensorState& sensor, const st::Bytes& bytes, const std::string& reason)
{
    const auto before = st::save(sensor);
    before.require();
    const auto result = st::check(sensor, bytes);
    require(!result && result.refusals.front().find(reason) != std::string::npos, "SST-050: expected " + reason);
    const auto after = st::save(sensor);
    after.require();
    require(after.bytes == before.bytes, "SST-020: failed check changed state");
}

void touch(const LoadedImplementation& impl)
{
    for (bool hysteresis : {false, true}) {
        const auto json = hysteresis
            ? R"({"type":"touch","update_rate":125,"measure":"force","threshold":{"press":3,"release":1}})"
            : R"({"type":"touch","update_rate":125,"measure":"travel","threshold":{"press":3}})";
        auto config = setup<sa::TouchAdapterSetup>("touch", json);
        config.provides_travel = config.provides_force = true;
        const auto make = factory(impl.adapters->create_touch, config);
        round_trips(*impl.state, make, [](auto& sensor, std::size_t i) {
            const double force[] = {4, 2, 0, 2};
            sa::TouchTruth truth;
            truth.sim_time_ns = i * kStepNs;
            truth.force = force[(i / kPeriod) % 4];
            truth.travel = 0.25 * i;
            sa::TouchSample out;
            measure(sensor, truth, out);
            return values(sensor, out, {double(out.pressed), double(out.has_force), out.force});
        }, "reference/touch", false, hysteresis);

        auto sensor = make();
        auto& state = *impl.state->find(*sensor);
        const auto saved = st::save(state);
        saved.require();
        const auto bad = damaged(saved.bytes, "pressed", sa::StateType::boolean, std::uint8_t{2});
        refused(state, bad, "pressed");
        require(!st::load(state, bad), "invalid pressed bit accepted on load");
    }
}

void lidar(const LoadedImplementation& impl)
{
    Caster caster;
    auto config = setup<sa::LidarAdapterSetup>("lidar", R"({
        "type":"lidar","update_rate":125,"scan_mode":"instant",
        "scan":{"horizontal":{"samples":3,"min_angle":-0.1,"max_angle":0.1},
                "vertical":{"samples":2,"min_angle":-0.2,"max_angle":0.2}},
        "range":{"min":0.1,"max":10}})");
    config.ray_caster = &caster;
    const auto make = factory(impl.adapters->create_lidar, config);
    round_trips(*impl.state, make, [&](auto& sensor, std::size_t i) {
        caster.tick = i;
        return scan(sensor, i);
    }, "reference/lidar");

    auto sensor = make();
    scan(*sensor, 0);
    for (std::size_t i = 1; i <= kPeriod; ++i) scan(*sensor, i);
    auto& state = *impl.state->find(*sensor);
    const auto saved = st::save(state);
    saved.require();
    refused(state, damaged(saved.bytes, "point_count", sa::StateType::u64, UINT64_MAX), "point_count");
    refused(state, damaged(saved.bytes, "ring", sa::StateType::u16, std::uint16_t{2}), "ring");
    refused(state, damaged(saved.bytes, "step_index", sa::StateType::u64, UINT64_MAX), "step_index");
    refused(state, damaged(saved.bytes, "pose_time_ns", sa::StateType::u64, std::uint64_t{0}), "pose_time_ns");
    refused(state, damaged(saved.bytes, "flags", sa::StateType::u32, std::uint32_t{1}), "flags");

    auto bad = saved.bytes;
    bad.pop_back();
    refused(state, bad, "truncated");
    bad = saved.bytes;
    bad.push_back(std::byte{0});
    refused(state, bad, "trailing");
    bad = saved.bytes;
    bad.front() = std::byte{0xff};
    refused(state, bad, "type");
    bad = saved.bytes;
    bad[sizeof(std::uint32_t) + 2 * sizeof(std::uint64_t)] = std::byte{'X'};
    refused(state, bad, "name");
    bad = saved.bytes;
    const std::uint64_t size = 4;
    std::memcpy(bad.data() + sizeof(std::uint32_t) + sizeof(std::uint64_t), &size, sizeof(size));
    refused(state, bad, "size");
    require(!st::load(state, bad), "wrong size accepted on load");
}

void rangefinder(const LoadedImplementation& impl, bool noise)
{
    Caster caster;
    const auto json = noise
        ? R"({"type":"rangefinder","update_rate":125,"range":{"min":0.1,"max":10},
              "accuracy":[{"range":{"min":0.1,"max":10},"stddev":0.05}]})"
        : R"({"type":"rangefinder","update_rate":125,"range":{"min":0.1,"max":10}})";
    auto config = setup<sa::RangefinderAdapterSetup>("rangefinder", json);
    config.ray_caster = &caster;
    config.has_random_seed = true;
    config.random_seed = 42;
    const auto make = factory(impl.adapters->create_rangefinder, config);
    const auto step = [&](auto& sensor, std::size_t i) {
        caster.tick = i;
        sa::RangeSample out;
        measure(sensor, pose(i), out);
        return values(sensor, out, {out.range, out.variance});
    };
    round_trips(*impl.state, make, step, "reference/rangefinder", noise);
    if (!noise) return;
    st::check_restore(make, step, impl.state->find, 400 * kPeriod + 1, 3 * kPeriod);

    auto original = make();
    auto changed = make();
    auto& source = *impl.state->find(*original);
    auto& target = *impl.state->find(*changed);
    for (std::size_t i = 0; i <= kPeriod; ++i) step(*original, i);
    const auto saved = st::save(source);
    saved.require();
    auto random = st::save(source, true);
    random.require();

    refused(source, damaged(saved.bytes, "random_library", sa::StateType::u8, std::uint8_t{'X'}), "saved with");
    refused(source, damaged(saved.bytes, "random", sa::StateType::u8, std::uint8_t{'X'}), "cannot be used");
    refused(source, damaged(saved.bytes, "random", sa::StateType::u64, UINT64_MAX), "random");

    constexpr std::uint64_t seed = 12345;
    require(st::replace_seed(random.bytes, seed), "SST-040: missing seed");
    st::check(target, saved.bytes).require();
    st::check(target, random.bytes, true).require();
    st::load(target, saved.bytes).require();
    st::load(target, random.bytes, true).require();
    st::loaded(target);

    for (std::size_t i = kPeriod + 1; i < 2 * kPeriod; ++i) {
        require(st::identical(step(*original, i), step(*changed, i)), "SST-040: changed held reading");
    }
    caster.tick = 2 * kPeriod;
    sa::RangeSample old, fresh;
    measure(*original, pose(caster.tick), old);
    measure(*changed, pose(caster.tick), fresh);
    require(old.range != fresh.range, "SST-040: unchanged noise");
    std::uint32_t hash = 2166136261u;
    for (unsigned char byte : std::to_string(seed) + "/" + config.vehicle_name + "/" +
                                  std::to_string(config.vehicle_index) + "/rangefinder/accuracy") {
        hash = (hash ^ byte) * 16777619u;
    }
    std::mt19937 engine(hash);
    const double u = (engine() + 0.5) / 0x1p32;
    const double v = (engine() + 0.5) / 0x1p32;
    const double gaussian = std::sqrt(-2 * std::log(u)) * std::cos(2 * 3.14159265358979323846 * v);
    const double expected = 1.0 + 0.01 * (caster.tick % 13) + 0.05 * gaussian;
    require(fresh.range == expected, "SST-040: wrong first draw from new seed");
}

struct Settings final : sa::ISettings {
    using Values = std::map<std::string, nlohmann::json>;
    Values values;

    void add(const char* name, nlohmann::json value)
    {
        require(values.emplace(name, std::move(value)).second, std::string("duplicate ") + name);
    }
    void integer(const char* name, std::int64_t value) override { add(name, value); }
    void real(const char* name, double value) override { add(name, value); }
    void text(const char* name, const std::string& value) override { add(name, value); }
    void count(const char* name, std::size_t value) override { add(name, value); }
};

using Json = nlohmann::ordered_json;

template<class Factory, class Setup>
void settings(const LoadedImplementation& impl, Factory create, Setup config, Json defaults)
{
    auto read = [&](const Json& definition) {
        std::ofstream(config.config_path) << definition;
        auto sensor = factory(create, config)();
        auto& state = *impl.state->find(*sensor);
        const auto before = st::save(state);
        before.require();
        Settings out;
        state.settings(out);
        const auto after = st::save(state);
        after.require();
        require(after.bytes == before.bytes, "SST-080: settings changed state");
        return out.values;
    };
    std::ifstream input(config.config_path);
    Json def = Json::parse(input);
    input.close();
    const auto expected = read(def);
    require(read(def) == expected, "SST-080: different instances");
    config.vehicle_name = "other";
    config.has_random_seed = true;
    config.random_seed = 123;
    config.config_path += ".other";
    Json reordered;
    for (auto it = def.rbegin(); it != def.rend(); ++it) reordered[it.key()] = *it;
    require(read(reordered) == expected, "SST-090: seed, vehicle, path or order");
    if (defaults.is_null()) defaults = Json::object();
    defaults.update(def, true);
    require(read(defaults) == expected, "SST-090: written defaults");
    config.physics_step_ns *= 2;
    require(read(def) != expected, "SST-100: physics step");
    config.physics_step_ns /= 2;

    // type and scan_mode have one supported value. LiDAR only returns inf.
    // $schema is metadata and output selects the host's representation.
    const auto change = [&](const auto& self, Json& node, const std::string& path) -> void {
        if (path == "type" || path == "scan_mode" || path == "$schema" || path == "output" ||
            (path == "no_return" && def.at("type") == "lidar")) return;
        if (node.is_structured()) {
            for (auto& entry : node.items()) {
                self(self, entry.value(), path.empty() ? entry.key() : path + "." + entry.key());
            }
            return;
        }
        auto old = node;
        if (path == "update_rate") node = 250;
        else if (path == "accuracy.0.range.max" || path == "accuracy.1.range.min") {
            node = path == "accuracy.0.range.max" ? 4.9 : 5.1;
        }
        else if (path == "measure") node = "travel";
        else if (path == "radiation_type") node = "infrared";
        else if (path == "no_return") node = "limit";
        else if (node.is_number_integer()) node = node.get<int>() + 1;
        else if (node.is_number_float()) node = node.get<double>() + 0.01;
        else throw std::runtime_error("SST-100: unknown key " + path);
        require(read(def) != expected, "SST-100: unchanged " + path);
        node = old;
    };
    change(change, def, "");
}

void setting_contract(const LoadedImplementation& impl)
{
    Settings optional;
    sa::state::setting(optional, "limit", std::optional<double>{});
    require(optional.values.at("limit.present") == 0 && optional.values.at("limit") == 0.0,
            "SST-080: empty optional");
    const auto& table = *impl.adapters;
    settings(impl, table.create_joint, setup<sa::JointSensorAdapterSetup>("joint", R"({
        "type":"joint","update_rate":125})"), {});
    settings(impl, table.create_force_torque, setup<sa::ForceTorqueAdapterSetup>("force_torque", R"({
        "type":"force_torque","update_rate":125})"), {});
    auto touch = setup<sa::TouchAdapterSetup>("touch", R"({
        "type":"touch","update_rate":125,"measure":"force","threshold":{"press":3,"release":1}})");
    touch.provides_force = touch.provides_travel = true;
    settings(impl, table.create_touch, touch, {});
    auto single = setup<sa::TouchAdapterSetup>("single", R"({
        "type":"touch","update_rate":125,"measure":"force","threshold":{"press":3}})");
    single.provides_force = single.provides_travel = true;
    settings(impl, table.create_touch, single, Json::parse(R"({"threshold":{"release":3}})"));
    Caster caster;
    auto lidar = setup<sa::LidarAdapterSetup>("lidar", R"({
        "type":"lidar","update_rate":125,"scan_mode":"instant",
        "scan":{"horizontal":{"samples":3,"min_angle":-0.1,"max_angle":0.1},
                "vertical":{"samples":2,"min_angle":-0.2,"max_angle":0.2}},
        "range":{"min":0.1,"max":10}})");
    lidar.ray_caster = &caster;
    settings(impl, table.create_lidar, lidar, Json::parse(R"({"no_return":"inf"})"));
    auto flat = setup<sa::LidarAdapterSetup>("flat", R"({
        "type":"lidar","update_rate":125,"scan_mode":"instant",
        "scan":{"horizontal":{"samples":3,"min_angle":-0.1,"max_angle":0.1}},
        "range":{"min":0.1,"max":10}})");
    flat.ray_caster = &caster;
    settings(impl, table.create_lidar, flat, Json::parse(R"({
        "scan":{"vertical":{"samples":1,"min_angle":0,"max_angle":0}}})"));
    auto range = setup<sa::RangefinderAdapterSetup>("range", R"({
        "type":"rangefinder","update_rate":125,"range":{"max":10},
        "accuracy":[{"range":{"min":0,"max":5},"stddev":0.05},
                    {"range":{"min":5,"max":10},"percent":1}]})");
    range.ray_caster = &caster;
    settings(impl, table.create_rangefinder, range, Json::parse(R"({
        "radiation_type":"laser","no_return":"inf","range":{"min":0,"resolution":0},
        "cone":{"horizontal":0,"vertical":0,"rays":1}})"));
    range = setup<sa::RangefinderAdapterSetup>("cone", R"({
        "type":"rangefinder","update_rate":125,"range":{"min":0.1,"max":10,"resolution":0.01},
        "cone":{"horizontal":0.2,"vertical":0.1,"rays":4},"radiation_type":"laser","no_return":"inf"})");
    range.ray_caster = &caster;
    settings(impl, table.create_rangefinder, range, Json::parse(R"({"accuracy":[]})"));
}

void loader()
{
    std::string error;
    ImplementationLoader loader;
    const auto* table = HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(reference)();
    const auto* provider = HAKO_SENSOR_STATE_PROVIDER_ENTRY(reference)();
    auto bad = *provider;
    bad.version++;
    require(!loader.add_linked({table, nullptr, nullptr, &bad}, error) && error.find("version") != std::string::npos,
            "wrong state version accepted");
    bad = *provider;
    bad.name = "other";
    require(!loader.add_linked({table, nullptr, nullptr, &bad}, error) && error.find("other") != std::string::npos,
            "wrong state name accepted");
    require(loader.add_linked({table, nullptr, nullptr, provider}, error), "linked reference");
    const auto* linked = loader.find("reference", error);
    require(linked && linked->state == provider, "missing linked provider");

    ImplementationLoader libraries;
    if (!libraries.add_library("first", STATE_FIRST_LIBRARY, error)) throw std::runtime_error(error);
    const auto* first = libraries.find("first", error);
    require(first && !first->state, "SST-060: library without provider");
    auto joint = factory(first->adapters->create_joint, sa::JointSensorAdapterSetup{})();
    sa::JointSensorSample out;
    measure(*joint, sa::JointSensorTruth{}, out);
    require(out.updated && out.position == 1.0, "SST-060: joint of library without provider");

    if (!libraries.add_library("reference", STATE_REFERENCE_LIBRARY, error)) throw std::runtime_error(error);
    const auto* impl = libraries.find("reference", error);
    require(impl && impl->state && impl->state->find, "missing reference provider");
    setting_contract(*impl);
    joint_and_wrench(*impl);
    touch(*impl);
    lidar(*impl);
    rangefinder(*impl, false);
    rangefinder(*impl, true);
}

}  // namespace

int main()
{
    try {
        loader();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
    std::puts("sensor state contract passed");
    return 0;
}
