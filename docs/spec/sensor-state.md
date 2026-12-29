# Saving and restoring a sensor

**Used only by the EV3 on Athrill for now, through the Hakoniwa Robot Runtime. The form of the values can change**
without a way to read older ones.

A host can save a running simulation and go on from it later, in another process. The sensors then go on with the
same measurements, bit for bit, also with noise.

A measurement follows from the truth, the time and the noise. Most sensors keep no more than the time of the next step,
the last reading and the noise. Some keep earlier truths: a delay, a filter, play in a gear, a scan in progress, a
switch with two thresholds. All of it goes through the interface in
[`sensor_state.hpp`](../../include/hakoniwa/sensor_adapter/sensor_state.hpp).

A user of a simulation saves and restores the whole of it, not a sensor. The commands are in
[Snapshots](https://github.com/toppers/athrill/blob/master/docs/snapshot.md) of Athrill.

The implementations `reference` and `airsim` have this interface for all of their sensors.

## For an implementation

- An adapter also implements `ISensorState`. `state()` and `noise()` go through its values in a fixed order. The same
  function asks, saves, checks and loads.
- The library has one more entry point, with `HAKO_SENSOR_STATE_PROVIDER_DEFINE(name)`.
- `state()` has every value that a later `step()` or `log_values()` can depend on, except those in `noise()`.
- `settings(ISettings& out) const` gives the inputs that a later step can depend on. The host saves and compares
  them. Give the values in effect now, including defaults, the physics step and the current period. Keep the
  input to a calculation such as a filter coefficient. A seed, a vehicle name, a path and the width of a draw
  made only at startup can differ. The generator and the drawn value are state.
- Give each setting a unique name in a fixed order. Use `state::setting(out, name, value)` for a number, bool,
  enum, string or optional. Give a list's count before its members. The rules for names are in
  [`sensor_state.hpp`](../../include/hakoniwa/sensor_adapter/sensor_state.hpp).
- `noise()` has the value `seed` and then the present drift, if there is one. People can read and change them.
  The seed is `random_seed` of the setup, not a number made from it and the name of the sensor. So one seed for all
  sensors still gives each its own noise.
- A generator is saved with its present state and put back at once. Nothing is drawn again. The numbers that a sensor
  draws are the same as without this interface.
- `check` changes nothing. `load` only assigns.
- `info().version` goes up with every change of the values. A host refuses another version.

A sensor without the interface is not a sensor without state. The host refuses to save it and says its name.

## Another seed

`state()` also has the seed of which its generators are. When the host loads another `seed` through `noise()`,
`loaded()` starts the generators anew from it and drops the unused second number of each normal distribution. The
present drift and the offsets drawn at the start keep their values: it is the same sensor with other noise from there on.

## Another computer

`std::normal_distribution` draws different numbers with libc++, libstdc++ and MSVC, and libc++ reads a generator that
libstdc++ has written without an error but goes on with other numbers. The state therefore has the name of
the library, and another one is refused.

## Requirements

| ID | Requirement |
|---|---|
| SST-010 | A sensor restored in another instance gives the same samples and log values, bit for bit, as the one that was not stopped, from the next `step()` on |
| SST-020 | `ask`, `save` and `check` change nothing: the sensor goes on as if they were not called |
| SST-030 | Saving a restored sensor gives the same values |
| SST-040 | Another seed changes the noise, and leaves the present drift and the offsets |
| SST-050 | Values of another standard library, a damaged generator and a value over its limit are refused on `check` |
| SST-060 | A library without the entry point is loaded and works as before |
| SST-070 | The samples of a run without saving are unchanged |
| SST-080 | `settings()` changes nothing and gives the same values for two instances from the same file |
| SST-090 | Another seed, vehicle name, path, key order or explicit defaults give the same settings |
| SST-100 | Changing a setting in the definition or the physics step changes the settings. A host change of period is reported at once |
