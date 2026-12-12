# Ray caster provider

Status: draft. Requirements: [spec/ray-caster-provider.md](../spec/ray-caster-provider.md) (`RCP-*`).

## 1. Why

LiDAR and ray-method depth cameras measure the world through the host's `IRayCaster`
([range-image-adapter.md](range-image-adapter.md)). On a city-sized MuJoCo world this is the bottleneck:

| World | Rays per scan | Host caster | Time per scan |
|---|---|---|---|
| City road network with a bridge, 23,450 geoms (22,642 meshes) | 16 × 1,800 = 28,800 | `mj_ray`, one ray at a time | 2.93 s |
| same | same | `mj_multiRay` (rays sharing an origin) | ≈ 0.41 s |
| same | same | world-body BVH, front to back (prototype) | 0.0072 s |

A 10 Hz LiDAR has 0.1 s per scan, so only the last row keeps a city world near real time.

MuJoCo already builds a bounding volume hierarchy over the world body's geoms for its collision midphase
(`body_bvhadr`, `bvh_child`, `bvh_nodeid`, `bvh_aabb`, in the world frame), but `mj_ray` and `mj_multiRay`
test every geom. The prototype walks that hierarchy front to back, prunes by the nearest hit so far, and
leaves the exact intersection to MuJoCo (`mj_rayMesh`, `mj_rayHfield`, `mju_rayGeom`). On the world above
it gave the same hit, geom, distance and normal as `mj_ray` for 144,000 rays, with moving cars near the
vehicle.

## 2. Where it lives

The search is engine work, but how fast and how exactly it is done is a property of a sensor product, and
the same search serves every ray sensor. So an implementation (for example Sensor PRO) may provide the
ray caster, and a host uses it in place of its own.

The interface is a separate entry point with its own version, like the host models of the force-torque
vibration ([force-torque-vibration.md](force-torque-vibration.md)):

- `SensorAdapterImplementation` (version 1) is not changed. Existing implementation binaries keep working
  with new hosts, and new implementation binaries with old hosts (which never look for the new entry point).
- `hako_ray_caster_provider_<name>()` returns a `RayCasterProvider` (version 2; version 1 had no
  `RayCastWorldSetup::threads`, so the two do not mix and a host refuses the other one, RCP-010).
- A host without a provider, or whose provider refuses the world, casts rays itself as before.

```text
host (robot runtime)                         implementation (e.g. Sensor PRO)
  LiDAR adapter --- IRayCaster* ------------> caster of one sensor
                                                   ^
  physics world --- create_world (once) ----> IRayCastWorld (shared index)
  each step     --- begin_step -------------> (refit moving parts, if any)
  no provider / refused: host's own caster (mj_multiRay)
```

## 3. Decisions

**One world, many casters.** Search structures belong to the world, not to a sensor; a vehicle with
several LiDARs, or several vehicles, share them. `create_world` is called once; `create_caster` per sensor.

**`begin_step` from the first version.** The prototype needs no per-step work: static geoms are in
MuJoCo's world BVH, and the few moving bodies are tested by bounding sphere. A world with many moving
bodies will need an index of them rebuilt each step. Having the call now keeps that change inside a
provider, without a new interface version.

**Untyped world, checked engine version.** This repository depends on no engine, so model and data pass as
`const void*` with an engine tag and the version of the engine headers the host was built with. The
provider refuses any other version (RCP-070): `mjModel` and `mjData` layouts change between MuJoCo
versions, and a mismatch would not fail loudly. Host and provider link one MuJoCo library, so
`mj_version()` is checked as well.

**Same hits as the host's own caster.** RCP-100..160 fix the hits to those of the engine's single-ray
query, including its less obvious rules (visual geoms are hit, transparent ones are not, ties go to the
smaller geom index, a hit at exactly the maximum distance counts). A provider is then a pure speed-up:
swapping it changes no point cloud, and a host can check a provider against its own caster.

**Thread count in the world setup.** The threads belong to the world (one pool shared by all its
casters), so their number is set once, when the world is created (RCP-080). A host reads it from its
run-time configuration; 0 leaves the choice to the provider. It is a speed setting only: the hits are
the same for any value.

**Read-only and concurrent.** `cast` writes neither model nor data, not even MuJoCo's stack, so casters can
run in parallel threads later without a new interface.

**Chosen at build time.** A host registers a provider from a build option listing its name, as it registers
sensor implementations. Whether a host also offers a run-time switch back to its own caster (for
comparisons) is a host decision outside this interface.

## 4. Not in this version

- Engines other than MuJoCo.
- Geoms the prototype does not handle exactly (MuJoCo SDF geoms, flex): such a world is refused (RCP-070),
  and the host casts rays itself.
- Image rendering (`IImageRenderer`) is a separate interface and not covered.
