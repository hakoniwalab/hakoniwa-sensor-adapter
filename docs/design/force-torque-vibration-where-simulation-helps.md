# Force-torque vibration: common problems, and where simulation helps

This page lists problems that teams tuning force-controlled robot cells commonly meet, and for each one whether a
simulation with the fitted [force-torque vibration model](../spec/force-torque-vibration.md) helps, how, and what it
saves. The problems are hypotheses drawn from typical cells (insertion, pressing, contact search with a wrist
force-torque sensor), not measurements at a customer. The scope is use case 1 of the model: the arm still or moving
slowly (spec section 0).

## 1. The one question that decides

![Does the change alter what the robot does next?](img/ftv-help-loop.svg)

Before simulating anything, ask: **does the setting you want to change alter what the robot does next?**

- **No: replay the log.** Example: the contact detection trips with nothing touching the tool, and you want a higher
  threshold. Apply the new threshold to the recorded force-torque and count the false stops that disappear. The robot's
  motion in the log stays valid, because detection did not change it. Analysing the real logs is enough, and it is
  cheaper than any simulation.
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
| 1 | **Commissioning occupies the real cell again and again.** During the approach the vibration stops the arm early; raise the threshold and the stop after a real contact comes later, and the part is pushed further (a scratch, a cracked part, a broken tool). Each try needs the cell and the people on site | With the vibration fitted to the real arm, run the customer's own control logic and compare candidate approach speeds, filters and stop conditions; take only the promising ones to the real cell. Comparing the push-in depth also needs the contact stiffness and the stop delay fitted (section 4) | cell time, the hours of the control and site staff present, test parts |
| 2 | **A stop that happens only at the customer's site cannot be reproduced at the developer's.** Each "it stopped again" means another log request and another visit to schedule | Narrow the speed and pose at the stop from the site log; build the condition in the simulation that shows the same symptom; run it repeatedly and compare fixes before and after | site visits and travel, test requests to the customer, days until a fix is proposed |
| 3 | **Every controller update has to be re-checked on the real arm for old false stops coming back** | Keep each reproduced problem (problem 2) as a test. Run every new version under the same pose, speed and vibration; send only the cases whose stop position or state sequence changed to the real arm | fixture set-up and real-arm regression per release, rework after a regression; grows with every release |
| 4 | **One real arm, and the developers queue for it.** The hours the customer can spare and the hours a developer can test do not meet; half a day of work slips a week | Keep a model built from that arm's recordings at the developer's; implement and pre-test the control logic while waiting, and use the booked day to check against the real arm | days waiting for the arm, project deadlines, extra days on site |
| 5 | **Was it the vibration or the control logic?** Mechanical and control teams investigate together, and it drags on | Run the same control and motion with the identified vibration components switched on and off one at a time; see which one brings the symptom, and plan the next real test around it | people and days in the investigation, trial part swaps and extra measurements |
| 6 | **The wait for the ringing after a stop eats cycle time** | For the current motion the log already shows how long the ringing lasts. For a new speed or acceleration profile it does not: simulate the profile and pick the shortest wait that keeps the false-stop rate acceptable | cycle time, which is output |
| 7 | **A new tool, part or pose means re-tuning with the line stopped** | With a model of the same arm, change what changed (tool mass and centre of mass; re-fit the modes if the tool is very different) and tune before the line stops | line stoppage time |

Also possible, not validated yet:

- **No real arm yet** (choosing a robot or sensor before buying): only simulation can answer, but without recordings
  the model starts from data sheets and is not checked.
- **Training data for learned policies**: realistic noise and vibration in large amounts.
- **Evidence for a setting**: "a false-stop rate of x % over N simulated runs" instead of "it worked when we tried".

Where to start with a customer: problem 2. A stop that only happens on site, once reproduced, is also the first
regression test of problem 3.

![A reproduced site stop becomes a test for every release](img/ftv-help-reproduce.svg)

## 3. A worked cost example (assumed numbers)

![Cumulative person-hours, with and without simulation](img/ftv-help-cost.svg)

For problem 1, assume one tuning round compares 12 conditions of 20 minutes each, with two people present:

| | Real cell only | Simulation first |
|---|---|---|
| Real-cell time per round | 12 × 20 min = 4 h | 3 promising conditions = 1 h |
| Person-hours on the cell per round | 2 × 4 = 8 | 2 × 1 = 2 |
| Simulation work per round | — | 1 person-hour |
| One-off: recording and identification | — | 20 person-hours |
| Total after n rounds | 8 n | 20 + 3 n |

The simulation saves 5 person-hours per round and pays back the one-off work after 4 rounds. The numbers are
assumptions; the shape is not. A one-off tuning rarely pays back, while a test repeated at every release does.

## 4. What must be right first

![What is fitted and checked, and what a job adds](img/ftv-help-layers.svg)

| Layer | Status |
|---|---|
| The arm's motion | the physics engine with the robot model (MJCF) |
| The vibration at rest and in slow motion | fitted to a real recording and compared with it ([KUKA](../evaluation/force-torque/real-data-kuka.md)); not yet checked on independent data |
| The sensor's noise, range and rate | from the data sheet or a rest recording |
| The customer's control logic | run as it is, in the loop |
| The contact: stiffness and friction of the part, the stop delay of the controller | **not fitted yet**: needed for problems 1, 2 and 6 when the push-in depth or the stop matters; fitted per job from recordings with contact |
| Vibration caused by contact or impacts | out of the model's scope |

## 5. Two questions to ask first

1. **What do you decide today by trying again and again on the real arm?**
2. **What does one try cost?** The time, the parts it can damage, the line stoppage, the people who must be there.

The answers say which row of section 2 is worth the most, and whether log analysis alone is the right first step.
What data to describe or record is on the page [The data we need from your arm](force-torque-vibration-data-requirements.md).
