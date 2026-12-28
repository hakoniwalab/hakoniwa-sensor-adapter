# Touch sensor specification

This is the specification of the adapter for one touch sensor: a button, a bumper or a contact surface.
The interface is `touch_sensor_adapter.hpp`. The design is in [touch-sensor-adapter.md](../design/touch-sensor-adapter.md).

## 1. Truth

| ID | Requirement |
|---|---|
| TCH-ADP-010 | The adapter does not know the physics engine. The host passes the truth as `TouchTruth`: travel [m] from the free position, positive when pushed in, and force [N], the sum of the normal forces that press on the sensing surface |
| TCH-ADP-020 | The host says in `TouchAdapterSetup` which of the two it provides. When the one the definition measures is not provided, creation fails |

## 2. Time and reset

| ID | Requirement |
|---|---|
| TCH-ADP-110 | `step` times are 0, step, 2·step, …. Any other time is an error and does not change the state |
| TCH-ADP-120 | The sample period is 1 / `update_rate` rounded to a whole number of physics steps, at least 1 (a warning if it differs). The adapter samples on the boundaries from time 0 and returns the previous value with `updated = false` in between |
| TCH-ADP-130 | `reset` returns the time and the pressed state to those at creation (released) |

## 3. Pressed and force

The value v is the travel or the force, as `measure` says.

| ID | Requirement |
|---|---|
| TCH-ADP-210 | At a sample, a released sensor becomes pressed when v ≥ `threshold.press`, and a pressed one becomes released when v < `threshold.release`. Otherwise the state stays. It is released before the first sample |
| TCH-ADP-220 | What happens between two samples has no effect |
| TCH-ADP-230 | With `measure` `force`, `force` is the measured force and `has_force` is true. With `travel`, `has_force` is false and `force` is 0 |
| TCH-ADP-240 | A value that is not finite at a sample is an error and does not change the state |

## 4. Configuration, capabilities, log

| ID | Requirement |
|---|---|
| TCH-ADP-310 | The configuration is JSON with the keys `type`, `update_rate`, `measure`, `threshold.press` and `threshold.release` |
| TCH-ADP-320 | Creation fails on: an unknown key (`$schema` is skipped), a missing `update_rate`, `measure` or `threshold.press`, an unknown `measure`, a threshold that is not finite or not greater than 0, or `release` greater than `press`. `release` is `press` when omitted |
| TCH-ADP-330 | The log columns are `true_travel` [m], `true_force` [N] and `pressed` (0 or 1), at the last sample. A value the host does not provide is 0 |

Schema: `$defs/touch` in [schemas/sensor-definition.schema.json](../../schemas/sensor-definition.schema.json).

```json
{
  "type": "touch",
  "update_rate": 1000,
  "measure": "travel",
  "threshold": { "press": 0.001, "release": 0.0008 }
}
```
