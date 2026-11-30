# Force-torque vibration: common problems, and where simulation helps

This page lists problems that teams tuning force-controlled robot cells commonly meet, and for each one whether a
simulation with the fitted [force-torque vibration model](../spec/force-torque-vibration.md) helps, how, and what it
saves. The problems are hypotheses drawn from typical cells (insertion, pressing, contact search with a wrist
force-torque sensor), not measurements at a customer. The scope is use case 1 of the model: the arm still or moving
slowly (spec section 0). The simulation narrows the candidates; the real cell still confirms them.

## 1. The one question that decides

![Does the change alter what the robot does next?](img/ftv-help-loop.svg)

Before simulating anything, ask: **does the setting you want to change alter what the robot does next?**

- **No: replay the log.** Example: in a segment without contact, the contact detection was only logged, with no stop
  command. Apply the old and the new threshold to the same recorded force-torque over the whole segment and count the
  trips of each. The motion stays valid, because the detection did not change it. Analysing the real logs is enough,
  and it is cheaper than any simulation.

  A log in which the old threshold did stop the robot shows less: only that the new threshold would not have tripped
  at that moment. Whether the arm would then have tripped on the next vibration, or finished normally, was never
  recorded.
- **Yes: the log has no answer.** Example: a higher threshold, or a slower filter, also means the robot detects a real
  contact later and pushes further into the part. Once detection changes, the robot stops at a different time and the
  recorded motion after that point no longer happened. The question needs the controller running in a loop with the
  arm, the sensor and the contact: that is what the simulation is for.

So the first deliverable for a customer may well be the log analysis alone. The simulation earns its place where every
change of a setting sends people back to the real cell.

## 2. Common problems along a cell's life

![Where the problems appear in a cell's life](img/ftv-help-lifecycle.svg)

| # | Problem (hypothesis) | How the simulation reduces it | What it saves |
|---|---|---|---|
| 1 | **Commissioning occupies the real cell again and again.** During the approach the vibration stops the arm early; raise the threshold and the stop after a real contact comes later, and the part is pushed further (a scratch, a cracked part, a broken tool). Each try needs the cell and the people on site | Where the customer's control logic can be run from the simulation (checked per job, section 4), compare candidate approach speeds, filters and stop conditions with the vibration fitted to the real arm, and take the promising ones to the real cell. Comparing the push-in depth also needs the contact and the stop delay (section 4) | cell time, the hours of the control and site staff present, test parts |
| 2 | **A stop that happens only at the customer's site cannot be reproduced at the developer's.** Each "it stopped again" means another log request and another visit to schedule | From the site logs, take tries that stopped and tries under similar conditions that did not. Build the condition in the simulation, and compare the force-torque, the detection value and the state sequence just before the stop with both. Only when both match, compare fixes before and after | site visits and travel, test requests to the customer, days until a fix is proposed |
| 3 | **Every controller update has to be re-checked on the real arm for old false stops coming back** | Keep each case reproduced as in problem 2 as a test, and run every new version under the same pose, speed and vibration. On the real arm, check the cases whose stop position or state sequence changed, and representative cases that did not | fixture set-up and real-arm regression per release, rework after a regression |
| 4 | **One real arm, and the developers queue for it.** The hours the customer can spare and the hours a developer can test do not meet; half a day of work slips a week | Keep a model built from that arm's recordings at the developer's; implement and pre-test the control logic while waiting, and use the booked day to check against the real arm | days waiting for the arm, project deadlines, extra days on site |
| 5 | **Was it the vibration or the control logic?** Mechanical and control teams investigate together, and it drags on | Run the same control and motion with the identified vibration components switched on and off one at a time; see which one brings the symptom, and plan the next real test around it | people and days in the investigation, trial part swaps and extra measurements |
| 6 | **The wait for the ringing after a stop eats cycle time** | For the current motion the log already shows how long the ringing lasts. For a new speed or acceleration profile, simulate it to narrow the candidate waits, then decide with waveforms after a stop measured at the target speed and pose. Known gap: on the KUKA recording the simulated Fz after a stop is about 2× the real one ([what does not match](../evaluation/force-torque/real-data-kuka.md#what-does-not-match)) | cycle time, which is output |
| 7 | **A new tool, part or pose means re-tuning with the line stopped** | Change what changed in the model (tool mass and centre of mass), and check with a short recording whether the model still holds for the new tool or pose before tuning on it. Known gap: on the real KUKA arm the arm-flex frequency moves with the pose (7.6–9.8 Hz); the model keeps it fixed | line stoppage time |

Also possible, not validated yet:

- **No real arm yet** (choosing a robot or sensor before buying): only simulation can answer, but without recordings
  the model starts from data sheets and is not checked.
- **Training data for learned policies**: realistic noise and vibration in large amounts.
- **Evidence for a setting**: "a false-stop rate of x % over N simulated runs" instead of "it worked when we tried".

Where to start with a customer: problem 2. A stop that only happens on site, once reproduced against both the tries
that stopped and those that did not, is also the first regression test of problem 3.

![A reproduced site stop becomes a test for every release](img/ftv-help-reproduce.svg)

## 3. A worked cost example (assumed numbers)

![Cumulative person-hours, with and without simulation](img/ftv-help-cost.svg)

For problem 1, assume one tuning round compares 12 conditions of 20 minutes each, with two people present:

| | Real cell only | Simulation first, 3 conditions left | Simulation first, 9 conditions left |
|---|---|---|---|
| Real-cell time per round | 12 × 20 min = 4 h | 1 h | 3 h |
| Person-hours on the cell per round | 2 × 4 = 8 | 2 × 1 = 2 | 2 × 3 = 6 |
| Simulation work per round | — | 1 person-hour | 1 person-hour |
| One-off: recording and identification | — | 20 person-hours | 20 person-hours |
| Total after n rounds | 8 n | 20 + 3 n | 20 + 7 n |
| Pays back after | — | 4 rounds | 20 rounds |

The arithmetic is simple; the assumption that decides it is **how many conditions still need the real cell**, and it
is not measured yet. A pilot measures it directly: the cell time and the person-hours actually spent until the same
pass criteria are met, with and without the simulation.

## 4. What must be right first

![What is fitted and checked, and what each job checks first](img/ftv-help-layers.svg)

| Layer | Status |
|---|---|
| The arm's motion | the physics engine with the robot model (MJCF) |
| The vibration at rest and in slow motion | fitted to a real recording and compared with it ([KUKA](../evaluation/force-torque/real-data-kuka.md)), with known gaps; not yet checked on independent data |
| The sensor's noise, range and rate | from the data sheet or a rest recording |
| The customer's control logic | **checked per job first**: whether it can be run from the simulation, and in what form |
| The contact: stiffness and friction of the part, the stop delay of the controller | **not fitted yet; checked per job first**: whether the customer's recordings can give what they want to know. Pressing straight down does not give sliding friction; separating the stop delay needs the times of the stop command and of the actual motion, besides the force-torque |
| Vibration caused by contact or impacts | out of the model's scope |

Only what these checks confirm goes into a job's deliverables.

## 5. Two questions to ask first

1. **What do you decide today by trying again and again on the real arm?**
2. **What does one try cost?** The time, the parts it can damage, the line stoppage, the people who must be there.

The answers say which row of section 2 is worth the most, and whether log analysis alone is the right first step.
What data to describe or record is on the page [The data we need from your arm](force-torque-vibration-data-requirements.md).

## 6. A first pilot

One site-only stop (problem 2), with the same customer control logic and the same motion:

1. Run a plain simulation, and the simulation with the vibration identified from the real arm.
2. See which of the two explains both the tries that stopped on site and those that did not.
3. Narrow the fix candidates with it, and record how many retests on site it took to confirm the fix.

The result says, for that job, what reproducing the force-torque vibration was worth.
