# Saving and restoring a sensor

A host can save a running simulation and go on from it later, in another process. The sensors then go on with the
same measurements, bit for bit, also with noise.

A measurement follows from the truth, the time and the noise. Most sensors keep no more than the time of the next step,
the last reading and the noise. Some keep earlier truths: a delay, a filter, play in a gear, a scan in progress, a
switch with two thresholds. All of it goes through the interface in
[`sensor_state.hpp`](../../include/hakoniwa/sensor_adapter/sensor_state.hpp).

## For an implementation

- An adapter also implements `ISensorState`. `state()` and `noise()` go through its values in a fixed order. The same
  function asks, saves, checks and loads.
- The library has one more entry point, with `HAKO_SENSOR_STATE_PROVIDER_DEFINE(name)`.
- `state()` has every value that a later `step()` or `log_values()` can depend on, except those in `noise()`.
  Settings, and what the constructor makes from them, are not saved.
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
