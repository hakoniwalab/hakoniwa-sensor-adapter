# Touch sensor adapter interface (design)

The interface for a sensor that says whether something touches it: a button, a bumper, a contact surface.
It follows the other sensor interfaces ([joint-sensor-adapter.md](joint-sensor-adapter.md) and others).
The requirements are in [spec/touch.md](../spec/touch.md) (`TCH-ADP-*`).

## 1. Survey: what simulators call a touch sensor

Read 2026-12-28.

| | Truth it starts from | Output | Decision | Period | Error model |
|---|---|---|---|---|---|
| Webots [`TouchSensor`](https://github.com/cyberbotics/webots/blob/master/docs/reference/touchsensor.md) | `bumper`: shapes intersect; `force`, `force-3d`: force on the sensor's body | 0 or 1; or a force, or a force vector | None beyond the intersection | Chosen when the sensor is enabled | Force types only: lookup table with noise, resolution |
| MuJoCo [`touch`](https://mujoco.readthedocs.io/en/stable/XMLreference.html) | Contacts inside a zone of the body | Sum of the normal forces, never negative | None | Every step | None applied |
| Isaac Sim [contact sensor](https://docs.isaacsim.omniverse.nvidia.com/latest/sensors/isaacsim_sensors_physics_contact.html) | Contacts on a body | In contact or not, and the force | Smallest force that counts; largest force reported | A period (older extension) or every step | None stated |
| Gazebo [`TouchPlugin`](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1TouchPlugin.html) | A contact sensor | One message after a set time of unbroken contact, then disabled | Contact time | - | None |

- Two kinds of output: on/off, and a force. Nobody reports the travel of a button.
- None states a hysteresis. A real push button has one: it closes and opens at different travels.
- A button in a physics engine is a small body on a spring. Its contact force depends on how stiff the contact
  is; its travel does not. A flat contact surface has no travel, only a force.

## 2. Who does what

```text
Host: physics truth (button travel and/or contact force), every physics step
                                   │
Adapter, at each sample:           ▼
        compare the travel or the force with the thresholds → pressed or not
                                   │
Host:                              ▼
        controller, log, wiring (which level means "pressed" on a pin)
```

## 3. Decisions

**Truth: travel [m] and force [N], and the host says at creation which it has.** One of them alone would
exclude one of the two kinds of user. The definition names the one the sensor works with (`measure`); when the host
does not have it, creation fails. It is never replaced by the other or by 0: the run would look valid.

**Pressed: two thresholds.** Released → pressed at `value >= press`; pressed → released at `value < release`.
`release` is at most `press`, and equal to it when omitted, which is a plain threshold. In between, the state
stays.

**The state is decided at the samples.** A press shorter than the period, between two samples, is not seen, as
with a real device that polls its switch. A host that needs every press samples every step.

**Output: pressed, and the force when the sensor measures the force.** A sensor that measures the travel is an
on/off switch, so it reports no force (`has_force` false).

**Not in this version:** delay, contact bounce, noise, range and resolution of the force. No user needs them yet.
Unknown keys are refused, so they can be added without changing what an existing definition means. A sensor whose
force itself matters is a force-torque sensor ([force-torque-adapter.md](force-torque-adapter.md)).

## 4. The implementation table, and binaries built before it

`SensorAdapterImplementation` gets `create_touch` at its end, and its version becomes 2. The table is a plain struct
that lies in the implementation's binary, and hosts read it through a pointer. The table of a version 1 binary is one
pointer shorter: reading `create_touch` there reads whatever follows it. Until now a host refused every other version,
so the new field with only a new number would shut out every existing binary.

| Host | Implementation | Result |
|---|---|---|
| version 2 | version 1 | accepted; it has no touch sensor, every other sensor works |
| version 2 | version 2 | accepted |
| version 1 | version 2 | refused, with both versions in the error |
| version 1 | built with this header, provides no touch sensor, and declares version 1 | accepted |

- A host asks `supports_implementation_version()` and takes the function from `touch_factory()`, which looks at the
  version first. `provided_sensor_types()` uses it too. Nothing reads `create_touch` directly.
- Everything before `create_touch` is where it was, so the last row is true: an implementation that wants to stay
  usable by older hosts sets `version = 1` until it has a touch sensor.
- Rejected: a separate entry point for the touch sensor, as the ray caster has
  ([ray-caster-provider.md](ray-caster-provider.md)). It keeps old hosts working with new binaries, but each new sensor
  type would then need its own entry point, registration and linking rule. The ray caster is not a sensor type; this is.

## 5. Definition

| Key | Meaning | When omitted |
|---|---|---|
| `type` | `"touch"` | Required |
| `update_rate` | Sample rate [Hz] | Required |
| `measure` | `"travel"` or `"force"` | Required |
| `threshold.press` | Pressed from this value on [m or N], greater than 0 | Required |
| `threshold.release` | Released below this value [m or N], greater than 0 and at most `press` | `press` |

```json
{
  "type": "touch",
  "update_rate": 1000,
  "measure": "travel",
  "threshold": { "press": 0.001, "release": 0.0008 }
}
```
