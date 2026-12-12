// Contract test for RayCasterProvider: a fake provider shows how an implementation publishes its ray
// caster through the fixed entry point (RCP-001), and how a host checks the descriptor (RCP-010), creates
// one world (RCP-040), calls begin_step (RCP-050) and creates casters (RCP-060), and falls back when the
// provider refuses the world (RCP-070, RCP-200).
#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"

#include <cstdio>
#include <cstring>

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

constexpr std::uint32_t kBuiltFor = 3160;

// A flat floor at z = -1 below the sensor: every downward ray hits it.
class FloorCaster : public sa::IRayCaster {
public:
    bool cast(const sa::Ray* rays, std::size_t count, double max_distance, sa::RayHit* hits,
              std::string& error) override
    {
        if (rays == nullptr || hits == nullptr) {
            error = "null rays or hits";
            return false;
        }
        for (std::size_t i = 0; i < count; ++i) {
            hits[i] = sa::RayHit{};
            const double dz = rays[i].direction.z;
            if (dz >= 0.0) continue;
            const double d = (-1.0 - rays[i].origin.z) / dz;
            if (d > max_distance) continue;
            hits[i].hit = true;
            hits[i].distance = d;
            hits[i].object_id = 0;
            hits[i].normal = {0.0, 0.0, 1.0};
        }
        return true;
    }
};

class FloorWorld : public sa::IRayCastWorld {
public:
    bool begin_step(std::string&) override
    {
        ++steps;
        return true;
    }
    std::unique_ptr<sa::IRayCaster> create_caster(const sa::RayCasterMount& mount, std::string& error) override
    {
        if (mount.body.empty()) {
            error = "no mount body";
            return nullptr;
        }
        return std::make_unique<FloorCaster>();
    }
    int steps{0};
};

std::uint32_t last_threads = 12345;

std::unique_ptr<sa::IRayCastWorld> create_floor_world(const sa::RayCastWorldSetup& setup, std::string& error)
{
    if (setup.physics != sa::RayCastPhysics::kMujoco || setup.physics_version != kBuiltFor) {
        error = "built for MuJoCo " + std::to_string(kBuiltFor) + ", host has "
            + std::to_string(setup.physics_version);
        return nullptr;
    }
    if (setup.model == nullptr || setup.data == nullptr) {
        error = "no model or data";
        return nullptr;
    }
    last_threads = setup.threads;
    return std::make_unique<FloorWorld>();
}

}  // namespace

// in the implementation library
HAKO_RAY_CASTER_PROVIDER_DEFINE(fake)
{
    static const sa::RayCasterProvider provider = [] {
        sa::RayCasterProvider value;
        value.name = "fake";
        value.create_world = &create_floor_world;
        return value;
    }();
    return &provider;
}

// in the host
namespace {

bool usable(const sa::RayCasterProvider* provider)
{
    return provider != nullptr && provider->version == sa::kRayCasterProviderVersion
        && provider->name != nullptr && provider->name[0] != '\0' && provider->create_world != nullptr;
}

}  // namespace

int main()
{
    const auto* provider = HAKO_RAY_CASTER_PROVIDER_ENTRY(fake)();
    check(usable(provider), "RCP-001/010: the descriptor is usable");
    check(std::strcmp(provider->name, "fake") == 0, "RCP-001: name equals the entry point name");

    sa::RayCasterProvider old_version = *provider;
    old_version.version = sa::kRayCasterProviderVersion + 1;
    check(!usable(&old_version), "RCP-010: another version is refused");

    const int model = 0;
    const int data = 0;
    std::string error;

    sa::RayCastWorldSetup wrong;
    wrong.physics_version = kBuiltFor + 10;
    wrong.model = &model;
    wrong.data = &data;
    check(provider->create_world(wrong, error) == nullptr && !error.empty(),
          "RCP-070: another engine version is refused with an error");

    sa::RayCastWorldSetup setup;
    setup.physics_version = kBuiltFor;
    setup.model = &model;
    setup.data = &data;
    error.clear();
    auto world = provider->create_world(setup, error);
    check(world != nullptr, "RCP-020: the world is created");
    check(last_threads == 0, "RCP-080: threads is 0 (the provider chooses) unless the host sets it");
    sa::RayCastWorldSetup four = setup;
    four.threads = 4;
    check(provider->create_world(four, error) != nullptr && last_threads == 4,
          "RCP-080: the provider receives the host's thread count");
    if (!world) return 1;

    check(world->begin_step(error), "RCP-050: begin_step succeeds");

    sa::RayCasterMount no_body;
    check(world->create_caster(no_body, error) == nullptr, "RCP-060: a mount without a body is refused");

    sa::RayCasterMount roof;
    roof.body = "vehicle";
    roof.position_m = {0.0, 0.0, 1.75};
    auto front = world->create_caster(roof, error);
    auto rear = world->create_caster(roof, error);
    check(front != nullptr && rear != nullptr, "RCP-040: one world serves several casters");

    sa::Ray rays[2]{};
    rays[0].direction = {0.0, 0.0, -1.0};
    rays[1].direction = {1.0, 0.0, 0.0};
    sa::RayHit hits[2]{};
    check(front->cast(rays, 2, 0.5, hits, error) && !hits[0].hit, "RCP-150: beyond max_distance is no hit");
    check(front->cast(rays, 2, 1.0, hits, error) && hits[0].hit && hits[0].distance == 1.0 && !hits[1].hit,
          "RCP-150: a hit at exactly max_distance counts");

    if (failures == 0) std::printf("ray_caster_provider_contract: OK\n");
    return failures == 0 ? 0 : 1;
}
