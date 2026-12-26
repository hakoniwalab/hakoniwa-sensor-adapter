# Ray caster provider

Requirements of the ray caster an implementation may provide to hosts, in addition to its sensor adapters.
Interface: [`ray_caster_provider.hpp`](../../include/hakoniwa/sensor_adapter/ray_caster_provider.hpp).
Design: [design/ray-caster-provider.md](../design/ray-caster-provider.md).

IDs: `RCP-*`.

## 1. Descriptor and entry point

| ID | Requirement |
|---|---|
| RCP-001 | An implementation that provides a ray caster defines the entry point `hako_ray_caster_provider_<name>()` (macro `HAKO_RAY_CASTER_PROVIDER_DEFINE`). It returns a `RayCasterProvider` with `name` equal to `<name>` and a non-null `create_world`. `SensorAdapterImplementation` is not changed by this; an implementation without a ray caster has no such entry point |
| RCP-010 | `RayCasterProvider::version` is `kRayCasterProviderVersion`. A host refuses a descriptor with another version, a null or empty name, or a null `create_world`, and casts rays itself (RCP-200) |

## 2. World and casters

| ID | Requirement |
|---|---|
| RCP-020 | `create_world` receives the engine (`physics`), the version of the engine headers the host was built with (`physics_version`), and the engine's model and data. With `RayCastPhysics::kMujoco`, model is a `const mjModel*` and data a `const mjData*`. With `RayCastPhysics::kGazebo`, see section 5 |
| RCP-030 | `RayCasterMount` names the body the sensor is fixed to and the sensor pose in that body's frame. The rays never hit the mount body's subtree; a non-empty `exclude_root_body` adds that body's subtree |
| RCP-040 | One world serves all sensors of one physics world. A host creates it once, after the model is loaded, and destroys it before the model and data |
| RCP-050 | The host calls `begin_step` once per physics step, after the step and before any sensor of that step casts. `begin_step` may read data; it does not write model or data |
| RCP-060 | `create_caster` returns a caster for one mount, or nullptr with an error when the mount body or the excluded root does not exist, or is the world |
| RCP-070 | `create_world` returns nullptr with an error when it cannot serve the world exactly: another engine, an engine version other than the one the provider was built for (MuJoCo: `physics_version` and `mj_version()` both equal to the provider's `mjVERSION_HEADER`), a null model or data, or model features it does not support |
| RCP-080 | `threads` is the number of threads the casts of the world may use in all, the calling thread included; 0 lets the provider choose. A provider never uses more. The hits do not depend on it (RCP-100..160). A host takes the value from its run-time configuration |

## 3. Hits

Every provider gives the same hits as a host that casts each ray with the engine's own single-ray query
(MuJoCo: `mj_ray` from the sensor origin, with all geom groups and static geoms included), so a provider
can be swapped without changing a point cloud.

| ID | Requirement |
|---|---|
| RCP-100 | A ray starts at the sensor pose of the last physics step (after the last `mj_step` / `mj_forward`), with origin and direction in sensor axes (RIS-COM-020). Direction is unit length |
| RCP-110 | Visual-only geoms are hit as well as colliding ones (MuJoCo: every geom group) |
| RCP-120 | Transparent geoms are not hit (MuJoCo: geom alpha 0, or, for a geom with a material, material alpha 0) |
| RCP-130 | The excluded subtrees (RCP-030) are never hit, whatever lies in front of them |
| RCP-140 | Of geoms hit at the same distance, the one with the smaller geom index is reported |
| RCP-150 | A hit at distance d is reported when d ≤ max_distance; otherwise the ray has no hit. `distance` is d, `object_id` the geom index, `normal` the surface normal in sensor axes |
| RCP-160 | `cast` reads model and data and writes neither (MuJoCo: also not the data stack). Casts of different casters of one world, and of one caster on different ray batches, may run at the same time |

## 4. Host

| ID | Requirement |
|---|---|
| RCP-200 | A host uses a provider only when one is registered and its `create_world` succeeds; otherwise it casts rays itself. When a registered provider refuses, the host logs the reason once |
| RCP-210 | A host registers at most one provider per physics world |

## 5. Gazebo world

Gazebo gives no object that rays can be cast into without running it: its physics system casts the rays that
it finds on a link in an update of the server. So a Gazebo world is handed over as the server and its
entities, and the requirements above hold with the differences below.

| ID | Requirement |
|---|---|
| RCP-300 | With `RayCastPhysics::kGazebo`, model is a `gz::sim::Server*` and data its `gz::sim::EntityComponentManager*`; `physics_version` is the major version of gz-sim the host was built with (RCP-070: the provider refuses another). A body is named `<model>::<link>` |
| RCP-310 | The provider may add a system to the server, and a `cast` may run paused updates of it: the time stands still and nothing moves, but the host's own systems run in them too. This replaces "writes neither" of RCP-050 and RCP-160. Casts of one world do not run at the same time, and the host does not run the server during a cast |
| RCP-320 | The hits are those of the physics engine's ray query against the collision shapes. Visual-only shapes are not hit and transparency has no effect (instead of RCP-110, RCP-120); RCP-140 does not apply; `object_id` is -1 |
| RCP-330 | No subtree is excluded (instead of RCP-030, RCP-130): a ray that starts inside or behind a shape of the own vehicle hits it. A sensor starts its rays outside the vehicle, for example at its shortest range |
| RCP-340 | The host's world must let the physics engine cast rays (for example the bullet collision detector with dartsim). An engine that casts no rays reports no hit for every ray, as an empty world does: `create_world` refuses a world that it knows to cast no rays, with the reason, and for the others the host is responsible |
