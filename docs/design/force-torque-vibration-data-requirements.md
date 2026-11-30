# Force-torque vibration: the data we need from your arm

This page says what to record on your robot arm so that we can fit the
[force-torque vibration model](../spec/force-torque-vibration.md) to it and then check the fit on data it has not
seen. It is the customer-facing summary of sections 2 and 3 of the
[identification design](force-torque-vibration-identification.md); where the two differ, the identification design
wins.

The scope is use case 1 of the model: force control with the arm nearly still or moving slowly (pressing, insertion,
polishing, surface following; spec section 0). Nothing touches the tool during the recordings unless a step says so.

In short:

1. Check that the arm and the sensor fit (section 1).
2. Record the signals in section 2, on one clock (section 3), with a set-up like one in section 4.
3. Send us a 10 s test file first; we check it (section 4.4).
4. Record the motions of section 5, twice: one set for fitting, one for checking (section 6).
5. Send the files with the information of section 7.

## 1. The arm and the sensor

![The arm, the sensor and the tool](img/ftv-data-arm.svg)

| Item | Requirement |
|---|---|
| Arm | a serial arm with 6 joints or more |
| Joints | the controller can output the position of every joint while the arm moves |
| Gears | any type; the gear ratio of each joint from the data sheet if you have it (we can infer it otherwise) |
| Force-torque sensor | 6 axes (Fx, Fy, Fz, Tx, Ty, Tz), mounted between the flange and the tool |
| Tool | one rigid body, the same during all recordings; its mass and centre of mass, or the calibration poses of section 5 |
| Between sensor and tool | nothing that moves or pulls: no loose cable or hose dragging on the tool, no spring or compliance |

Not accepted as the force-torque signal:

- a sensor at the base or under the workpiece (it measures the whole arm, not the wrist);
- a wrench that the robot controller estimates from joint torques or motor currents (it is a model, not a sensor
  reading: the vibration we fit is not in it);
- a signal already filtered below the band we need (section 2), when the filter cannot be turned off.

## 2. The signals

![The signals and their rates](img/ftv-data-signals.svg)

### 2.1 Force-torque sensor

| Item | Unit | Rate | Required | Used for |
|---|---|---|---|---|
| Fx, Fy, Fz | N | **500 Hz or more; 1 kHz or more recommended** | yes | everything |
| Tx, Ty, Tz | N·m | same samples as the forces | yes | everything |
| Time stamp of each sample | s (or ns) | every sample | yes | aligning with the joints |
| The sensor's own filter setting | Hz | once | yes | knowing what the sensor already removed |
| Sensor axes relative to the flange | drawing or rotation | once | yes | the direction of gravity and of the vibration |
| Sensor model and data sheet | — | once | yes | the noise floor and the resolution |

Raw sensor values: no tare (zeroing) during a recording, or a note of when it happened. If the sensor has a selectable
low-pass filter, set it as high as it goes and tell us the value.

Why 500 Hz: the gear vibration appears as lines at k · N · |q̇| / 2π (gear ratio N, joint speed q̇, order k). With
N = 160, k up to 4 and 45 °/s that is 80 Hz; at 90 °/s, 160 Hz. The sampling rate must be above twice the highest line,
with margin for the sensor's filter. 1 kHz covers faster motions and higher orders.

### 2.2 Joints (motors)

One row per joint, all joints, the whole time.

| Item | Unit | Rate | Required | Used for |
|---|---|---|---|---|
| Position | rad (or deg, say which) | **100 Hz or more**; 1 kHz if available | yes | motor speed, which lines follow which joint |
| Velocity | rad/s | same | no (we derive it from the position) | as above |
| Torque, or motor current | N·m, or A | same | for step R4; otherwise no | the load direction of the gear |
| Time stamp of each sample | s (or ns) | every sample | yes | aligning with the force-torque |
| Joint names and order | — | once | yes | matching the arm's model |
| Gear ratio | — | once | recommended | order frequencies |

### 2.3 Optional

| Item | Unit | Rate | Used for |
|---|---|---|---|
| Accelerometer near the sensor | m/s² | 1 kHz or more | separating the arm's modes from the sensor noise |
| Contact flag | 0 / 1 | with the force-torque | dropping windows with contact |
| Robot model (URDF or MJCF) | — | once | the sensor orientation in every pose |

## 3. Points common to all signals

| Point | Why | What to do |
|---|---|---|
| **One clock** | the force-torque and the joints must line up to a few ms | stamp every sample from the same clock. With two clocks, record a sync event seen in both (a short sharp joint move, or a tap on the tool) at the start and the end |
| **SI units** | no conversion errors | N, N·m, rad, rad/s, s; say so if a unit differs |
| **Axes stated** | the direction of the vibration matters | a sketch of the sensor axes on the flange, as in the figure of section 1 |
| **Raw values** | filters and tare change what we fit | the sensor filter as high as it goes; no tare inside a recording |
| **Same set-up throughout** | the fit is for one arm, one tool, one controller setting | the same tool, payload, controller gains and speed override in every recording; note any change |
| **No gaps** | missing samples look like vibration | check the sample interval in the test file (section 4.4) |
| **One file per step** | each step is used for a different parameter | name the files by step (section 5) and set (section 6) |

## 4. How to record at 1 kHz: examples

![Three ways to record](img/ftv-data-setups.svg)

The force-torque rate is often the hard part: many robot interfaces stream at 125–500 Hz. Three set-ups that work.
The product numbers below are from the vendors' documentation; check them for your versions.

### 4.1 A: a sensor with its own network box, and the robot's real-time interface

The sensor streams to a PC on its own; the robot streams its joints to the same PC. The PC stamps both from its clock.

- Example sensor stream: the ATI Net F/T streams 6 axes over UDP (RDT) at up to 7000 Hz; only one UDP client may
  receive at a time ([ATI](https://www.ati-ia.com/products/ft/ft_SystemInterfaces.aspx),
  [netft_driver](https://index.ros.org/p/netft_driver/)). The receive loop on the PC, not the sensor, often limits the
  rate: check the test file.
- Example robot stream: the KUKA LBR FRI reports measured joint positions and torques at the period set in the robot
  application; 1 ms is possible, check what your version and client support.

### 4.2 B: ROS 2

If drivers for the sensor and the robot exist, record their topics with one command.

```bash
ros2 topic hz /wrench
ros2 topic hz /joint_states
ros2 bag record -s mcap -o r1_rest_set1 /wrench /joint_states
```

- The force-torque topic is `geometry_msgs/WrenchStamped`, the joints `sensor_msgs/JointState`.
- `header.stamp` must be the time of the measurement, from one clock (section 3).
- Check with `ros2 topic hz` that the rates of section 2 are reached before recording.

### 4.3 C: a robot with a built-in wrist sensor

The robot controller streams the sensor and the joints together, on one clock.

- Example: a Universal Robots e-Series streams over RTDE at up to 500 Hz, including the raw sensor wrench
  (`ft_raw_wrench`, software 5.9 or later)
  ([UR](https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html)).
- 500 Hz is the minimum of section 2: enough for slow motions, not for fast ones.
- Make sure the stream carries the sensor reading, not a model estimate (section 1).

### 4.4 The test file

Before the session, record 10 s of the arm at rest and 10 s of one slow joint motion and send them. We check the
rates, the gaps, the clock, the units and the axes, and reply before you record the rest.

## 5. What to record

![The recording steps](img/ftv-data-steps.svg)

All steps with the same tool. Arm poses and speeds as in your task, within the limits below.

| Step | What to record | Duration or count | Needed |
|---|---|---|---|
| Calibration | the tool still in 10 to 24 different wrist orientations (skip if the tool's mass and centre of mass are known) | about 5 s per pose | recommended |
| R1 rest | arm still, servos on, in the pose of R2 | 30 s or more | **yes** |
| R2 speeds | one joint moving at two or more constant speeds, each with a cruise, a speed-up and a slow-down | cruise 10 s or more per speed; speeds at least 2× apart | **yes** |
| R3 start and stop | the motion of R2 started and stopped | 5 starts and 5 stops or more, 2 s of rest between | recommended |
| R4 lift and lower | a joint moving against gravity and with gravity | both directions at one speed of R2 | recommended |
| R5 repeats | R2 at one speed, repeated | 3 times or more, same day and settings | recommended |
| R6 orientation | a motion that turns the sensor by 90° or more about a horizontal axis; R1 in a second pose | one of each | recommended |
| R7 taps | light taps on the tool or the last link with a small hammer, arm still in the pose of R1 | 5 taps or more, 2 s or more apart | optional |

R1 and R2 are the minimum. Without the others the model still runs; the parameters those steps identify are left at
their defaults or assumed, and the report says which. A motion of your task itself (with or without contact) is
welcome as an extra file: we show it, but do not fit to it.

## 6. Fitting and checking apart

![Fitting set and checking set](img/ftv-data-split.svg)

- Record the steps of section 5 **twice**: set 1 for fitting, set 2 for checking. Best: set 2 on another day.
- Before fitting, we write down the pass criteria with you and do not change them afterwards.
- The identification reads set 1 only. Set 2 is compared with the simulation once, against the criteria; a failure is
  reported as it is, not tuned away on set 2.
- Amount: about 10 minutes of recording per set, plus set-up time.

## 7. What to send

| Item | Form |
|---|---|
| Files | CSV (one per step and set, a header row with names and units) or ROS 2 bags (MCAP) |
| File names | step and set, for example `r2_speeds_set1.csv` |
| Arm | model, number of joints, gear ratios if known, URDF or MJCF if you have one |
| Sensor | model, data sheet, filter setting, axes on the flange (a sketch or a photo with arrows) |
| Tool | mass, centre of mass, a photo; or the calibration step |
| Notes | per file: date, pose, speed, anything unusual (a bump, a stop, a tare) |
| Sharing | what may be shown outside your company, for example normalized plots only |
