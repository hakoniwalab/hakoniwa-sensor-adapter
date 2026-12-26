#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include "hakoniwa/sensor_adapter/range_image_sensor_adapter.hpp"

namespace hakoniwa::sensor_adapter {

/// Version of RayCasterProvider. A host refuses a descriptor with another version (RCP-010).
/// Version 2 added RayCastWorldSetup::threads.
constexpr std::uint32_t kRayCasterProviderVersion = 2;

/// The physics engine whose world the rays are cast into.
enum class RayCastPhysics : std::uint32_t {
    kMujoco = 1,  ///< model is a const mjModel*, data a const mjData*
    /// model is a gz::sim::Server* and data its gz::sim::EntityComponentManager*. The provider may add a
    /// system to the server and run paused updates of it (the time stands still) to cast its rays.
    /// physics_version is the major version of gz-sim. A body is named "<model>::<link>".
    kGazebo = 2,
};

/**
 * @brief The world a provider casts rays into (docs/spec/ray-caster-provider.md RCP-020).
 *
 * This repository does not depend on a physics engine, so the world is passed untyped. The host keeps
 * model and data alive and does not move them while the world exists; it advances data by its own steps.
 */
struct RayCastWorldSetup {
    RayCastPhysics physics{RayCastPhysics::kMujoco};
    /// Version of the engine headers the host was built with (MuJoCo: mjVERSION_HEADER, e.g. 3160).
    std::uint32_t physics_version{0};
    const void* model{nullptr};
    const void* data{nullptr};
    /// Threads the casts of this world may use in all, the calling thread included (RCP-080).
    /// 0: the provider chooses (for example one per hardware thread). The hits do not depend on it.
    std::uint32_t threads{0};
};

/**
 * @brief Where one sensor is mounted (RCP-030).
 *
 * The rays of the sensor's IRayCaster are written in these sensor axes.
 */
struct RayCasterMount {
    /// Body the sensor housing is fixed to (a body of the model, not the world).
    std::string body;
    /// Sensor origin in the body frame [m].
    std::array<double, 3> position_m{0.0, 0.0, 0.0};
    /// Sensor axes in the body frame, unit quaternion w, x, y, z.
    std::array<double, 4> orientation_wxyz{1.0, 0.0, 0.0, 0.0};
    /// The rays never hit the subtree of body. When not empty, they never hit the subtree of this body
    /// either (the own vehicle when the sensor sits on a part of it).
    std::string exclude_root_body;
};

/**
 * @brief Ray casting into one world, shared by all sensors of that world (RCP-040).
 *
 * A provider may build search structures once per world; every sensor's caster uses them.
 */
class IRayCastWorld {
public:
    virtual ~IRayCastWorld() = default;

    /// Called by the host once per physics step, after the step and before any sensor of that step
    /// casts (RCP-050). A provider that keeps no per-step state returns true and does nothing.
    virtual bool begin_step(std::string& error) = 0;

    /// The caster of one sensor (RCP-060). Its cast() follows IRayCaster and the hit rules RCP-100..160.
    virtual std::unique_ptr<IRayCaster> create_caster(const RayCasterMount& mount, std::string& error) = 0;
};

/// Creates the world, or returns nullptr with error set (for example an engine version it was not built
/// for, RCP-070).
using RayCastWorldFactory = std::unique_ptr<IRayCastWorld> (*)(const RayCastWorldSetup& setup,
                                                              std::string& error);

/**
 * @brief The ray caster an implementation provides to hosts (RCP-001).
 *
 * Separate from SensorAdapterImplementation, which is not changed: an implementation without a ray
 * caster simply has no provider entry point, and a host without a provider casts rays itself.
 */
struct RayCasterProvider {
    std::uint32_t version{kRayCasterProviderVersion};
    /// Implementation name: a C identifier, the same as in the entry point name.
    const char* name{nullptr};

    RayCastWorldFactory create_world{nullptr};
};

}  // namespace hakoniwa::sensor_adapter

/**
 * @brief Entry point of an implementation's ray caster: hako_ray_caster_provider_<name>().
 *
 * @code
 * // in the implementation library
 * HAKO_RAY_CASTER_PROVIDER_DEFINE(hakoniwa)
 * {
 *     static const hakoniwa::sensor_adapter::RayCasterProvider provider = [] {
 *         hakoniwa::sensor_adapter::RayCasterProvider value;
 *         value.name = "hakoniwa";
 *         value.create_world = &create_ray_cast_world;
 *         return value;
 *     }();
 *     return &provider;
 * }
 *
 * // in the host
 * HAKO_RAY_CASTER_PROVIDER_DECLARE(hakoniwa);
 * const auto* provider = HAKO_RAY_CASTER_PROVIDER_ENTRY(hakoniwa)();
 * @endcode
 *
 * The entry point has C linkage only to fix its symbol name; it returns a C++ struct.
 */
#define HAKO_RAY_CASTER_PROVIDER_ENTRY(name) hako_ray_caster_provider_##name

#define HAKO_RAY_CASTER_PROVIDER_DECLARE(name) \
    extern "C" const ::hakoniwa::sensor_adapter::RayCasterProvider* HAKO_RAY_CASTER_PROVIDER_ENTRY(name)()

#define HAKO_RAY_CASTER_PROVIDER_DEFINE(name) \
    HAKO_RAY_CASTER_PROVIDER_DECLARE(name); \
    extern "C" const ::hakoniwa::sensor_adapter::RayCasterProvider* HAKO_RAY_CASTER_PROVIDER_ENTRY(name)()
