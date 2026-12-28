# LEGO MINDSTORMS EV3 sensors

Definition files for the sensors of the LEGO MINDSTORMS EV3. Every number of a device comes from LEGO's own document, the
*LEGO MINDSTORMS EV3 Hardware Developer Kit* (2013), named "kit" here with its page. What the kit does not say is not
filled in with a guess: it is listed below, to be measured.

LEGO and MINDSTORMS are trademarks of the LEGO Group, which does not sponsor or endorse this repository.

## Sensors, interfaces and files

| Sensor | Interface | Implementation to choose | File |
|---|---|---|---|
| Touch | `ITouchSensorAdapter` | `reference` | None: see "Touch" below |
| Color | `IRgbCameraSensorAdapter`, a small camera that looks down | One with an RGB camera; the host draws the image | [color.json](color.json) |
| Ultrasonic | `IRangefinderSensorAdapter` | `reference` | [ultrasonic.json](ultrasonic.json) |
| Gyro | `IImuSensorAdapter` | `airsim` ([hakoniwa-sensor-adapter-airsim](https://github.com/hakoniwalab/hakoniwa-sensor-adapter-airsim)) | [gyro.json](gyro.json), in the format of that implementation |
| Motor rotation | `IJointSensorAdapter` | `reference` | None: see "Motor rotation" below |

A host finds the implementation by its name with the [implementation loader](../../docs/spec/implementation-loader.md).

## What the files say

| File | Key | Value | Source |
|---|---|---|---|
| color.json | `update_rate` | 1000 Hz | Kit p. 24: up to 1000 new values a second |
| | `horizontal_fov` | 32 deg (0.5585 rad) | Kit p. 24, diagram of the relative sensitivity over the angle: half of the maximum at 16 deg to each side. Read from the drawing, to about 1 deg |
| ultrasonic.json | `range.max` | 2.5 m | Kit p. 28 |
| | `range.resolution` | 0.001 m | Kit p. 28: 0.1 cm |
| | `cone.horizontal` | 90 deg | Kit p. 28: beam angle of the receiver, about 90 deg |
| | `update_rate` | 66.7 Hz | Kit p. 28: about 15 ms at 250 cm. The real one is faster when the object is nearer |
| gyro.json | `update-rate-hz` | 1000 Hz | Kit p. 29: up to 1000 new values a second |

Settings of the calculation, not of the device:

- color.json: 10 x 10 pixels. `clip.near` 1 mm, because the sensor is only some millimetres above the floor; `clip.far` 0.1 m.
  Drawing 1000 images a second is slow. Copy the file for the robot with `update_rate` 100, or 50 where the CPU draws
  (Linux without a graphics card), when the program reads the sensor no more often than that.
- ultrasonic.json: `cone.rays` 225 is 15 directions, 6.4 deg apart. `cone.vertical` 0 keeps the rays level. With 90 deg
  upright too, a ray would hit the floor in front of a low sensor, from where a real echo mostly does not come back.
- gyro.json: all errors 0.

## Touch

Kit p. 23 says only that it is a switch, pressed or released, not how far the button moves. A definition needs this
number, and it must fit the button of the robot's model, so it belongs to the robot:
`{"type": "touch", "update_rate": 1000, "measure": "travel", "threshold": {"press": <m>}}`.

## Motor rotation

The kit gives one count per degree (p. 30). The interface can express it: `"encoder": {"side": "joint",
"counts_per_rev": 360, "kind": "incremental"}`. The reference implementation returns the true angle and refuses
`encoder`; with it, the device model rounds to whole degrees. No new interface is needed.

## Not in the files

| What | Why |
|---|---|
| Color: how far it sees | The kit gives only the best distance, 0.5 to 1.5 LEGO modules (4 to 12 mm) |
| Color: readings on real black and white paper, loss with distance | Not in the kit |
| Ultrasonic: accuracy ±1 cm | Kit p. 28. Not a standard deviation, so it is not entered as noise |
| Ultrasonic: shortest distance | Not in the kit |
| Gyro: limit of 440 deg/s, accuracy ±3 deg within 90 deg | Kit p. 29. The format has no limit; the accuracy cannot be split into offset, scale and noise |

## From the measured value to what the brick reads

This is the work of whoever models the EV3 device, not of an adapter:

- **Color**: reflected light mode uses the red light and cancels other light (kit p. 24): the mean of red over the pixels
  within the circle that fits the image, 0 to 255, scaled to 0 to 100. An image shows the lights of the scene, while the
  sensor brings its own: light the floor evenly, without shadows, so that white paper is 255.
- **Gyro**: mount the IMU with its z axis along the gyro's axis. Limit the angular velocity about z to 440 deg/s and add it
  up for the angle.
