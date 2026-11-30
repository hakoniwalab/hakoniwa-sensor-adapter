# Force-torque vibration: the data we need from your arm

This page says what data lets us fit the [force-torque vibration model](../spec/force-torque-vibration.md) to your
robot arm and check the fit. It is the customer-facing summary of sections 2, 3 and 5 of the
[identification design](force-torque-vibration-identification.md); where the two differ, the identification design
wins.

The scope is use case 1 of the model: force control with the arm nearly still or moving slowly (pressing, insertion,
polishing, surface following; spec section 0).

## In two stages

![Two stages: describe what you have, then agree before any data moves](img/ftv-data-stages.svg)

1. **Initial review: describe what you already have** (section 1). A short description of your existing recordings is
   enough; no files are sent, and unknowns are fine. We outline what the recordings may support and what remains
   uncertain: whether the vibration stands above the noise is only seen in the waveforms.
2. **After an agreement: data, analysis and, if needed, new recordings** (section 4). The detailed analysis reports
   each parameter as identified, inferred or left at its default. Only after you authorize the use
   of the data for the agreed purpose, and the scope, deliverables, timing and fee are agreed in writing, do we receive
   recordings, analyse them in detail or ask for new ones.

Section 3 shows what the public KUKA recording had and what it gave, as a reference for what an existing log can do.

## 1. Initial review: what to tell us

![What the data should come from](img/ftv-data-arm.svg)

| Question | Examples of an answer |
|---|---|
| Robot and sensor models | "a 7-axis arm, model X; wrist sensor model Y" |
| Is the wrist force-torque from a **physical 6-axis sensor**? | yes; or "estimated by the controller from joint torques" (see below) |
| What motion data is logged alongside it? | joint positions, joint velocities, the flange or sensor orientation, nothing |
| Approximate rates | "force-torque about 1 kHz, joints about 100 Hz", or "unknown" |
| The sensor's filter setting | "low-pass 200 Hz", "off", or "unknown" |
| How time stamps are assigned | at the sensor, at the robot controller, on arrival at a PC; one clock or two |
| What the logs contain | rest; motion without contact; the task with contact; how long each is |
| Gear ratios | known from a data sheet, or not |
| Tool | mass and centre of mass, or not known |

Unknowns are fine: we assess what the description supports first.

What helps most:

- a **physical 6-axis sensor at the wrist**, between the flange and the tool. A wrench that the controller estimates
  from joint torques or motor currents is a model, not a sensor reading: the vibration we fit is not in it. A sensor
  at the base or under the workpiece measures the whole arm, not the wrist;
- **motion data on a known time base**: joint positions or velocities. For the rotation of a single joint, the
  orientation of the flange or the sensor is enough: the joint speed follows from it (section 3);
- **rest, or motion without contact**: the vibration is fitted where nothing touches the tool. Recordings of the task
  with contact are useful for showing results, not for fitting.

## 2. What a recording can show: sample rate and filter

![Sample rate and filter are different limits](img/ftv-data-rate-filter.svg)

Two different settings limit which vibration a recording shows:

- **The sample rate** f_s: the recording shows frequencies up to f_s / 2. The KUKA recording (about 700 samples/s) shows
  up to about 350 Hz, so its line near 300 Hz is visible; a recording at 500 samples/s shows up to 250 Hz and misses
  it.
- **The sensor's low-pass filter** f_c: vibration above f_c is attenuated. A recording with a 100 Hz low-pass still
  shows a 40 Hz line; lines above 100 Hz are reduced. The filter setting tells us the usable frequency band.
- **Aliasing**: a component above f_s / 2 that the filter lets through does not vanish; it folds back below f_s / 2.
  Recorded at 500 samples/s without enough anti-aliasing filtering, a 300 Hz component appears at 200 Hz and is
  mistaken for another vibration.

What we can evaluate is the band below both limits. Neither value is the accuracy of the force measurement, and
neither are the range and resolution: a value recorded in 0.01 N steps is not necessarily accurate to 0.01 N. If known,
please share the sensor range, resolution and any calibration information; the noise we fit is measured from the rest
recording.

The gear vibration appears as lines at k · N · |q̇| / 2π (order k, gear ratio N, joint speed q̇). With N = 160, k up to
4 and 45 °/s that is 80 Hz; at 90 °/s, 160 Hz. Faster motions and higher orders need a higher sample rate and filter.
The lines give the product k · N; to separate k and N we need the gear ratio from a data sheet, or we assume the order
(2 for a strain-wave gear) and report N as inferred.

## 3. Reference: what the KUKA recording had and gave

| | KUKA public recording (Zenodo 11096791) |
|---|---|
| Robot and sensor | KUKA LBR Med 14; ATI Gamma at the wrist |
| Force-torque | about 700 samples/s; filter setting and calibration range not stated |
| Motion data | sensor orientation at about 100 Hz; no joint positions, no joint torques |
| Motion | one joint turning 180° in about 5 s, at one cruise speed (45 °/s), twice; a rest recording |

What it gave (identification design section 5): the arm's modes, the gear line, its amplitude and the broadband floor
were identified; the gear ratio, the speed exponent and the load direction were inferred; parameters that need a
second speed or several starts stayed at defaults. The fit used the first rotation and the second set the spread, so
**an independent check on unseen data has not been done**: that is what a customer recording would add.

## 4. After an agreement: data, analysis and new recordings

This section applies once the customer has authorized the use of the data for the agreed purpose and the scope,
deliverables, timing and fee are agreed in writing. If the existing recordings support the agreed goal, we use them.
If parameters must be identified or checked that they do not support, we agree on a new recording with the steps
below.

### 4.1 Signals for a new recording

![The signals, their rates and their time stamps](img/ftv-data-signals.svg)

Force-torque:

| Item | Unit | Rate | Required | Used for |
|---|---|---|---|---|
| Fx, Fy, Fz; Tx, Ty, Tz | N; N·m | as high as the interface allows: **1 kHz or more** preferred (section 2) | yes | everything |
| Time stamp of each sample, and where it is taken | s (or ns) | every sample | yes | aligning with the motion data |
| The sensor's filter setting | Hz | once | yes | determining the usable frequency band (section 2) |
| Sensor model; range, resolution and calibration information if known | — | once | model yes; the rest if known | context (the noise itself is measured at rest) |
| Sensor axes relative to the flange | sketch or photo | once | yes | the direction of gravity and of the vibration |

Raw sensor values: no tare (zeroing) during a recording, or a note of when it happened. If the filter can be set, keep
its cut-off below half the sample rate (section 2, aliasing), and as high as that allows; tell us the setting.

Motion data, all joints the whole time:

| Item | Unit | Rate | Required | Used for |
|---|---|---|---|---|
| Joint positions or velocities | rad or rad/s (say which) | about 100 Hz or more | yes (or the sensor orientation for a single-joint rotation) | motor speed, which lines follow which joint |
| Joint torques or motor currents | N·m or A | same | no; helps for step R4 | the load direction of the gear |
| Time stamp of each sample, and where it is taken | s (or ns) | every sample | yes | aligning with the force-torque |
| Joint names, gear ratios if known | — | once | names yes; ratios recommended | matching the arm's model; separating k and N |

Optional: an accelerometer near the sensor (separates the arm's modes from the sensor noise), a contact flag, a robot
model (URDF or MJCF).

### 4.2 Points common to all signals

| Point | Why | What to do |
|---|---|---|
| **Where each time stamp is taken** | the force-torque and the motion must line up to a few ms; stamps taken on arrival at a PC differ from the time of measurement by each link's delay, and the delays differ | tell us where each stamp is taken. Record a sync event seen in both (a short sharp joint move, or a tap on the tool) at the start and the end: it measures the offset |
| **SI units** | no conversion errors | N, N·m, rad, rad/s, s; say so if a unit differs |
| **Axes stated** | the direction of the vibration matters | a sketch of the sensor axes on the flange |
| **Same set-up throughout** | the fit is for one arm, one tool, one controller setting | the same tool, payload, controller gains and speed override in every recording; note any change |
| **No gaps** | missing samples look like vibration | check the sample interval in the test file (section 4.3) |
| **One file per step** | each step is used for a different parameter | name the files by step and set |

### 4.3 How to record at 1 kHz: examples

![Three ways to record](img/ftv-data-setups.svg)

The force-torque rate is often the hard part: many robot interfaces stream at 125–500 Hz. Three set-ups that work.
The product numbers are from the vendors' documentation; check them for your versions.

- **A: a sensor with its own network box, and the robot's real-time interface, received by one PC.** Example sensor
  stream: the ATI Net F/T streams 6 axes over UDP (RDT) at up to 7000 Hz; only one UDP client may receive at a time
  ([ATI](https://www.ati-ia.com/products/ft/ft_SystemInterfaces.aspx),
  [netft_driver](https://index.ros.org/p/netft_driver/)). Example robot stream: the KUKA LBR FRI reports measured joint
  positions and torques at the period set in the robot application; 1 ms is possible, check what your version and
  client support. The PC stamps both on arrival: the two delays differ, so record the sync event of section 4.2.
- **B: ROS 2.** Record the drivers' topics with one command, after checking their rates:

  ```bash
  ros2 topic hz /wrench
  ros2 topic hz /joint_states
  ros2 bag record -s mcap -o r1_rest_set1 /wrench /joint_states
  ```

  The force-torque topic is `geometry_msgs/WrenchStamped`, the joints `sensor_msgs/JointState`. Tell us whether each
  driver sets `header.stamp` to the time of measurement or the time of arrival.
- **C: a robot with a built-in wrist sensor.** The controller streams the sensor and the joints together, on one
  clock. Example: a Universal Robots e-Series streams over RTDE at up to 500 Hz, including the raw sensor wrench
  (`ft_raw_wrench`, software 5.9 or later)
  ([UR](https://docs.universal-robots.com/tutorials/communication-protocol-tutorials/rtde-guide.html)). At 500 Hz the
  recording shows up to 250 Hz (section 2). Make sure the stream carries the sensor reading, not a model estimate.

Before the session, record 10 s of the arm at rest and 10 s of one slow joint motion and send them. We check the
rates, the gaps, the time stamps, the units and the axes, and reply before you record the rest.

### 4.4 What to record

![The recording steps](img/ftv-data-steps.svg)

All steps with the same tool. Arm poses and speeds as in your task.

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

R1 and R2 identify the parameters that use case 1 needs most. Less still gives something: the KUKA recording had one
cruise speed and a motion of about 5 s, and part of the model was identified from it (section 3). The parameters a
recording does not support are left at their defaults or inferred, and the report says which.

### 4.5 Fitting and checking apart

![Fitting set and checking set](img/ftv-data-split.svg)

- Record the steps **twice**: set 1 for fitting, set 2 for checking. Best: set 2 on another day.
- Before fitting, we write down the pass criteria with you and do not change them afterwards.
- The identification reads set 1 only. Set 2 is compared with the simulation once, against the criteria; a failure is
  reported as it is, not tuned away on set 2.
- Amount: about 10 minutes of recording per set, plus set-up time.

### 4.6 What to send

| Item | Form |
|---|---|
| Files | CSV (one per step and set, a header row with names and units) or ROS 2 bags (MCAP) |
| File names | step and set, for example `r2_speeds_set1.csv` |
| Arm | model, number of joints, gear ratios if known, URDF or MJCF if you have one |
| Sensor | model, filter setting, axes on the flange (a sketch or a photo with arrows); range, resolution and calibration information if known |
| Tool | mass, centre of mass, a photo; or the calibration step |
| Time stamps | where each signal's stamp is taken |
| Notes | per file: date, pose, speed, anything unusual (a bump, a stop, a tare) |
| Sharing | what may be shown outside your company, for example normalized plots only |
