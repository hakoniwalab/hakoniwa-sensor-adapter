# Implementation loader

How a host finds one implementation by name or loads all registered implementations.
Interface: [`host/implementation_loader.hpp`](../../include/hakoniwa/sensor_adapter/host/implementation_loader.hpp)
(CMake target `hakoniwa_sensor_adapter_loader`, built when nlohmann/json is available).

IDs: `IML-*`.

## 1. For hosts

The host's configuration maps implementation names to shared libraries. Each sensor then names its implementation, so one vehicle can mix them. The [implementation libraries schema](../../schemas/implementation-libraries.schema.json) describes the part the loader reads.

```json
{
  "implementations": {
    "gazebo": "lib/hakoniwa_gazebo_sensors.so",
    "airsim": "lib/hakoniwa_airsim_sensors.so"
  }
}
```

Use `find` when the host needs only the implementations named by its sensors (IML-050).

```cpp
hakoniwa::sensor_adapter::host::ImplementationLoader loader;
std::string error;
if (!loader.add_config("sensors.json", error)) { /* report error */ }
const auto* implementation = loader.find("gazebo", error);
if (implementation == nullptr) { /* report error */ }
if (implementation->adapters->create_imu == nullptr) { /* it has no IMU */ }
auto imu = implementation->adapters->create_imu(setup, error);
```

Use `load_all` when the host hands every registered implementation to a runtime. After registration, one call gives the host the descriptors in name order.

```cpp
std::vector<hakoniwa::sensor_adapter::host::LoadedImplementation> implementations;
if (!loader.load_all(implementations, error)) { /* report error */ }
```

| ID | Requirement |
|---|---|
| IML-010 | `find(name)` returns the sensor table (`SensorAdapterImplementation`) and the optional ray caster, host model and state provider. Each missing descriptor is `nullptr` |
| IML-020 | `add_config` reads a JSON object. The optional top-level key `implementations` holds an object. Each key in it is a name starting with an ASCII letter or underscore, followed by zero or more ASCII letters, digits or underscores. Each value is a nonempty string giving the shared library path. An absolute path stands on its own. A relative path starts in the directory of the configuration file. The loader ignores all other top-level keys and their values. An absent or empty `implementations` registers nothing |
| IML-025 | `add_config` rejects a repeated name directly inside the top-level `implementations` object as a duplicate registration (IML-030). The loader checks the JSON text for repeats before registering any names. Malformed JSON and a non-object root both give the error `<file> is not a JSON object` |
| IML-030 | `add_linked` registers an implementation linked into the host. `find` treats both kinds alike. A name registered twice is an error |
| IML-040 | The loader refuses an implementation if it cannot open the file, a required entry point is missing (IML-100), the compiler settings differ (IML-110), an entry point returns `nullptr`, or a descriptor has an unsupported version or a different name. The error gives the implementation name, the file for a shared library and the reason. For a version mismatch it gives the version found and the versions the host supports (IML-130) |
| IML-045 | The loader never puts another implementation in the place of the one asked for. When `find` cannot give it, it returns `nullptr` and an error, also when other implementations are registered |
| IML-050 | `find` opens a library on first use. When the host uses only `find`, a registered library that no sensor uses need not exist |
| IML-055 | `load_all(out, error)` calls `find` for every registered name in ascending name order, including linked and already loaded implementations. On success it returns `true` and replaces `out` with copies of the `LoadedImplementation` values in that order. An empty loader gives an empty vector. On the first failure it returns `false` with the error from `find` and leaves `out` unchanged |
| IML-060 | Libraries are opened so that their names do not join those of the program (`RTLD_LOCAL`). This alone does not keep two libraries apart: see IML-120 |
| IML-070 | An accepted library stays open until the process ends, so adapters and the descriptors in the copies from `load_all` may outlive the loader. The host keeps the descriptors of linked implementations alive for as long as it uses them |
| IML-080 | The loader is for start-up, from one thread. It takes no part in the steps: the host calls the adapter directly |

What happens when an implementation is not there:

| Case | Who finds it | What happens |
|---|---|---|
| The name is not in `implementations` and not linked | loader | `find` fails; the error lists the registered names |
| The library file is not there, or cannot be opened | loader | `find` fails; the error gives the file and the system's reason |
| The library was built with other compiler settings, or its table has an unsupported version or a different name | loader | `find` fails; the error gives both sides |
| The implementation has no such sensor, for example no LiDAR | host | the creation function is `nullptr` |
| A registered library is missing and no sensor names it | loader on `load_all` | `load_all` fails. A host using only `find` for its sensors skips that library (IML-050) |

| ID | Requirement |
|---|---|
| IML-090 | A host asks for the implementations and creates its sensors at start-up. When one fails, it reports the sensor and the error, and does not start. It does not continue without the sensor, and does not take another implementation: a result from sensors the user did not choose would look like a valid one |

Opening a library runs its code. List only libraries you trust.

## 2. For implementations

| ID | Requirement |
|---|---|
| IML-100 | The library defines `hako_sensor_adapter_implementation_<name>()` and `hako_sensor_adapter_abi_<name>()`. `HAKO_SENSOR_ADAPTER_DEFINE_IMPLEMENTATION(<name>)` defines both. `hako_ray_caster_provider_<name>()`, `hako_sensor_host_model_<name>()` and `hako_sensor_state_provider_<name>()` are optional |
| IML-110 | The host and the library use the same C++ standard library with the same settings: the interfaces pass C++ types. The loader compares the text `HAKO_SENSOR_ADAPTER_ABI` of both sides before it touches a C++ type |
| IML-120 | The library shows these entry points and no other name. Another library in the program may have classes of the same names. On Linux, a library that shows its own takes those of the program and of the libraries linked into it instead, and can crash |
| IML-130 | A host accepts the sensor table versions for which `supports_implementation_version()` returns true. This host accepts versions 1 and 2. A version 1 table ends at `create_joint` and has no touch sensor. The host reads the touch factory through `touch_factory()`, which returns `nullptr` for version 1. The ray caster, host model and state provider each require their own current version |

`LoadedImplementation::state` points to the [state provider](sensor-state.md). A library without that
entry point loads and runs as usual. The host refuses a save that needs one of its sensors.
For both `find` and `add_linked`, a provider must have the implementation's name, version
`kSensorStateProviderVersion` and a `find` function. `find_vibration` may be null.

The CMake function `hakoniwa_sensor_adapter_add_implementation_library` makes such a library from the static libraries of an implementation:

```cmake
hakoniwa_sensor_adapter_add_implementation_library(hakoniwa_gazebo_sensors
    NAME gazebo LIBRARIES hakoniwa_sensor_adapter_gazebo)
```

Add `RAY_CASTER`, `HOST_MODEL` or `SENSOR_STATE` for the corresponding entry points. The static libraries need `POSITION_INDEPENDENT_CODE`.

The comparison of IML-110 covers the C++ standard library and its settings. It does not cover the other libraries an implementation uses, for example the version of a physics engine.

## 3. Tests

`test/implementation_loader_test.cpp` opens fake implementations, and one library for each kind of refusal. The test program and two of the libraries have a class of the same name with different sizes. `test/implementation_loader/check_exports.cmake` checks IML-120.

The test loads a linked implementation and two libraries, one already open, and calls their factories in name order after destroying the loader. It checks that an empty loader clears the output and a missing library gives the same error as `find` while preserving the output. It also checks repeated names in the JSON, a name shared with a linked implementation, repeated keys in host settings and malformed JSON.

`test/implementation_libraries_schema_test.py` checks the valid and invalid files under `schemas/examples/implementation-libraries` against the schema.
