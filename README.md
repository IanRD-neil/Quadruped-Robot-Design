# Quadruped Walking Robot: Design Project

**Course:** Introduction to Robotics, NTUST, Fall 2026 (final project)
**Team:** Ian Ruiz Diaz, Gonzalo Silvano, Josias Mendez, Misael Cuevas

> All four parts are done: the final design (v2) passes the 8 requirements. See the
> [verification matrix](#verification-matrix-10_verification_matrixpy-lesson-10) and the [final design](#final-design).

## Project intro

We are designing a small **4-legged walking robot**, about the size of the toy spider kits, using the tools
from this course. Every leg has **2 joints** (hip and knee) driven by hobby servos, so every leg is the
**planar 2R robot** we used in the homeworks. The robot has 8 servos in total. The leg layout is like
Boston Dynamics' Spot (knee pointing back on all legs), but much simpler: Spot has 3 joints per leg.

**Why 2 joints per leg?** For walking straight the foot only has to move forward/back (x) and up/down (z),
so 2 joints are the minimum (Chapter 8: the number of joints should match the task). A third joint per leg
would let the robot turn and sway sideways, but it needs 12 servos instead of 8.

**Task:** walk straight on a flat floor, carry a 50 g sensor on top, step over a 15 mm cable, and never fall
over (statically stable walking).

We follow the method of Lesson 10:

> task → measurable requirements → design variables → models → verification → redesign

## Requirements (R)

| Req. | Requirement | Metric (pass/fail) |
|---|---|---|
| R1 | The foot reaches the whole region needed for walking: stride up to 70 mm, body height 100 ± 10 mm, lift 25 mm | coverage of the region = 100 % |
| R2 | The knee is never close to straight (singularity) | \|q2\| ≥ 20°, i.e. min \|sin q2\| ≥ 0.342 |
| R3 | Carries a 50 g payload, still OK with +50 % (75 g) | servo torque ratio ≤ 1 with 75 g |
| R4 | Walking speed ≥ 3.33 cm/s (1 m in 30 s) | speed from the gait timing |
| R5 | Servo limits: torque ≤ 50 % of stall torque, speed ≤ 70 % of no-load speed | max ratio ≤ 1 |
| R6 | Static stability: the center of mass (COM) stays inside the support polygon | stability margin ≥ 5 mm |
| R7 | The body does not sag in stance (servos give way under load) | body height error ≤ 2 mm |
| R8 | The swing foot follows the planned path (to clear the obstacle) | tracking error ≤ 5 mm |

## Progress

- [x] **Part 1:** robot model, frames and COM, DH table and forward kinematics, inverse kinematics
- [x] **Part 2:** Jacobian and forces, gait and static stability, foot trajectory
- [x] **Part 3:** leg length design study, servo torque and speed check
- [x] **Part 4:** servo control, verification matrix, final design

## Part 1: model and kinematics

### Frames and center of mass (`01_frames_and_com.py`, Lessons 1–3 and 7)
Each leg has a base frame {0} at the hip with x0 pointing down and y0 pointing back, so the leg is exactly
the planar 2R robot from class. The feet are found with W_T_B · B_T_0 · 0_T_foot. We also check what a 5°
body pitch does to the legs (−6.6 … +7.4 mm, inside the ±10 mm of R1) and compute the COM as a weighted
average. Mass budget: **386 g** (core 160 g, payload 50 g, 8 MG90S servos 107 g, PLA legs 69 g).

![frames](figures/01_frames_com.png)

### DH table and forward kinematics (`03_leg_dh_fk.py`, Lesson 4)

| i | a(i−1) | α(i−1) | d(i) | θ(i) |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | q1 (hip) |
| 2 | l1 = 85 mm | 0 | 0 | q2 (knee) |

Foot: 2_T_F = Tx(l2 = 50 mm). The DH chain and the direct formula give the same foot position for 500
random poses (error below 1e-16 m), and all rotation matrices have RᵀR = I and det R = 1.

![robot](figures/03_robot_3d.png)

### Inverse kinematics (`04_leg_ik.py`, Lesson 5)
The leg IK has two branches (knee back / knee front). We always use **knee back** (q2 < 0); the other
branch hits the knee limit. FK(IK(p)) gives back p for every point of the foot path of the walking cycle
(6800 points, error 4e-17 m). A DLS solver also converges, but from a bad seed it goes to the other branch,
so the robot uses the analytical IK.

![ik](figures/04_ik_branches_dls.png)

## Part 2: Jacobian, gait and trajectory

### Jacobian and forces (`05_jacobian_forces.py`, Lessons 6–7)
det J = −l1 l2 sin q2 (in the GA view of Lesson 6 this is the area J(e1) ∧ J(e2)), so the leg is singular
when it is straight. A straight leg needs less knee torque to hold the body (τ = Jᵀ F: 0.011 instead of
0.040 N·m), but it almost cannot move the foot up and down (σ_min drops from 0.041 to 0.010). Force and
velocity are dual. That is why we ask for |q2| ≥ 20° (R2).

![jacobian](figures/05_jacobian_ellipses.png)

### Gait and static stability (`06_gait_stability.py`, Lessons 7–8)
With only 2 joints per leg, the feet can not move sideways, so the body can not sway left and right.
When one foot is in the air, the COM must stay inside the triangle of the other three feet.

- Our first gait (**v1**, continuous crawl: the body moves all the time) lets the COM leave the support
  triangle: **margin −2.3 mm, the robot tips over.**
- **v2** uses a **discontinuous crawl**: the body only moves when all 4 feet are on the ground
  (shift → LH → LF → shift → RH → RF), and a wider stance (feet at ±90 mm instead of ±65 mm).
- The foot forces come from Newton–Euler of the whole robot: Σf = m g, Σf·x = m g x_c − m a h_c,
  Σf·y = m g y_c (3 feet: exact; 4 feet: minimum-norm solution).

![stability](figures/06_gait_stability.png)

The knee-back legs pull the COM backwards, so the hind-leg swings are the critical ones. Moving the COM
forward helps the hind swings and hurts the front swings. The best point is +12.5 mm, so we mount the 50 g
sensor **66 mm in front** of the body center. Result: minimum margin **11.4 mm** (R6 asks 5 mm),
speed **4.1 cm/s** (cycle 1.7 s).

![sensor](figures/06_sensor_position_forces.png)

### Foot trajectory (`07_foot_trajectory.py`, Lesson 8)
We plan the foot in **task space**: in stance the foot moves back on a straight line (no slipping), in swing
it follows a quintic in x and a smooth lift 64 s³(1−s)³ in z (25 mm high). Then q(t) comes from the IK,
q̇ = J⁻¹ṗ and q̈ = J⁻¹(p̈ − J̇q̇). The knee is the fastest joint (7.7 rad/s). With time scaling we found that
the swing can not be shorter than 0.275 s with the MG90S servos, so we use 0.30 s.

![trajectory](figures/07_foot_trajectory.png)

## Part 3: leg design study and servo check

### Leg length design study (`02_leg_length_study.py`, Lessons 1, 5, 6 and 10)
Our first guess was l1 = l2 = 55 mm, but we did not want to choose the legs by feeling, so we did a design
study over l1, l2 = 40 … 100 mm (links must be at least 40 mm so the servo and the horn fit).

- **Step 1 (kinematics):** for each (l1, l2) we solve the IK over the required foot region and check the
  joint limits and |q2| ≥ 20° (R1, R2). v1 (55, 55) only covers **84.7 %** of the region: the legs are too
  short when the body is at its lowest height, and the leg is almost straight there (min |sin q2| = 0).
- **Step 2 (whole robot):** for every leg that passes step 1 we simulate the **whole walking cycle** (gait,
  statics and dynamics) and compute Φ = max(servo torque ratio, servo speed ratio). It must be ≤ 1 (R5)
  and the stability margin must be ≥ 5 mm (R6).

The best feasible design is **l1 = 85 mm, l2 = 50 mm** (Φ = 0.84, margin 11.4 mm). Longer shanks look good
in step 1, but they need more torque and faster joints, so they fail in step 2. This is why we checked the
whole cycle and not only the workspace.

![design map](figures/02_leg_design_map.png)
![workspace](figures/02_foot_workspace.png)

### Servo torque and speed (`08_torque_check.py`, Lessons 7, 8 and 10)
- Stance legs: τ = −Jᵀ F + g(q) (statics), with the foot forces F from Newton–Euler of the whole robot (script 06).
- Swing leg: τ = M(q) q̈ + c(q, q̇) + g(q) (inverse dynamics), plus the rotor inertia of the servo.
- Hobby servo rule: |τ| ≤ 50 % of stall torque and |q̇| ≤ 70 % of no-load speed.

| | servo | torque ratio | speed ratio | R5 |
|---|---|---|---|---|
| v1 | SG90, 4.8 V | 0.71 | **2.26** | FAIL |
| v2 | MG90S, 6 V | 0.81 | 0.84 | PASS |

v1 fails because the swing is too fast for the SG90 (16.6 rad/s). With **75 g payload** (R3) v2 still has a
torque ratio of 0.86. The worst joint is the hind knee in stance (0.087 N·m). Making the swing slower helps the
swing leg (0.046 → 0.021 N·m from 0.20 to 0.30 s), but the torque to **hold the body** does not go away,
like the gravity torque in Lessons 7–8. The rotor inertia is only an estimate, but ×0.5 or ×2 gives the
same peak torque.

![torque](figures/08_torque_check.png)

## Part 4: servo control, verification and final design

### Servo control (`09_servo_control.py`, Lesson 9)
A hobby servo is a position controller with a small DC motor inside. To make torque it needs a position
error, so we model it like this: the servo gives full torque at 10° of error, e = e_band · τ / τ_stall.
Under the weight of the robot the legs "give way":

- Without compensation the body sags **5.2 mm** in stance (R7 asks ≤ 2 mm) and the swing foot lags
  **6.1 mm** behind the planned path (R8 asks ≤ 5 mm).
- We can not send a torque to a hobby servo, only an angle. So we compute the torque with our model
  (Jᵀ F in stance, M q̈ + c + g in swing, like computed torque in Lesson 9) and we add it to the command
  as an **angle offset**: q_cmd = q_des + e_band (τ_model + b q̇) / τ_stall.
- With the compensation the sag is **0.34 mm** even with +50 % payload, and the swing error is **0.05 mm**.
  v1 is much worse (20.3 mm), because the SG90 saturates in the swing.

| | body sag in stance (R7) | swing tracking error (R8) |
|---|---|---|
| v1: plain servo | 3.04 mm, FAIL | 20.33 mm (servo saturates), FAIL |
| v2 without compensation | 5.25 mm, FAIL | 6.11 mm, FAIL |
| v2 with compensation | 0.00 mm, PASS | 0.05 mm, PASS |
| v2 with compensation, payload +50 % | 0.34 mm, PASS | |

![control](figures/09_servo_control.png)

### Verification matrix (`10_verification_matrix.py`, Lesson 10)
Every requirement closes with evidence: requirement → method → metric → result → decision. The script
reads the results of scripts 02, 06, 08 and 09 and also writes the table to `results/verification_matrix.md`.

![verification](figures/10_verification_matrix.png)

| Req. | v1 result | v1 | v2 result | v2 | Fix type | Redesign action (v1 → v2) |
|---|---|---|---|---|---|---|
| R1 | 84.7 % | REVISE | 100 % | PASS | geometry | longer legs from the design study (85 / 50 mm) |
| R2 | 0.000 | REVISE | 0.762 | PASS | geometry | same new legs, the knee stays bent |
| R3 | 0.71 | PASS | 0.86 | PASS | – | – |
| R4 | 7.5 cm/s | PASS | 4.1 cm/s | PASS | – | – |
| R5 | 2.26 | REVISE | 0.84 | PASS | timing + actuation | swing 0.20 → 0.30 s, SG90 → MG90S at 6 V |
| R6 | −2.3 mm | REVISE | 11.4 mm | PASS | timing + geometry | discontinuous crawl, wider stance, sensor at the front |
| R7 | 3.0 mm | REVISE | 0.34 mm | PASS | control | load torque added to the servo command |
| R8 | 20.3 mm | REVISE | 0.05 mm | PASS | control | feedforward of the leg dynamics |

**v1 passes 2/8 requirements, v2 passes 8/8.** v2 walks slower than v1 (4.1 vs 7.5 cm/s), but it does not fall.

### What we changed from v1 to v2 (design variables)

| Design variable | v1 (first guess) | v2 (final) | Models it changes |
|---|---|---|---|
| Thigh / shank length l1, l2 | 55 / 55 mm | **85 / 50 mm** | kinematics, workspace, Jacobian, torques |
| Servo model and voltage | SG90, 4.8 V | **MG90S, 6 V** | torque and speed limits, mass |
| Stance width (foot y position) | ±65 mm | **±90 mm** | support polygon, stability |
| Stride S | 60 mm | **70 mm** | foot region, speed, stability |
| Gait | continuous crawl, T = 0.8 s | **discontinuous crawl, T = 1.7 s** | stability, speeds, torques |
| Swing time | 0.20 s | **0.30 s** | joint speeds, swing torque |
| Sensor position (body COM) | center (0 mm) | **66 mm in front (+12.5 mm)** | COM, stability |
| Servo command | plain angle | **angle + load compensation** | control, body sag, tracking |

### Final design

| Item | Value |
|---|---|
| Legs | 4 legs × 2 DOF (hip pitch, knee pitch), knee points back |
| Thigh / shank | 85 mm / 50 mm |
| Leg spacing | 160 mm (front-back) × 180 mm (left-right) |
| Body height | 100 mm (hip above the floor) |
| Servos | 8 × MG90S at 6 V (stall 2.2 kgf·cm) |
| Mass | 386 g with a 50 g sensor |
| Gait | discontinuous crawl, stride 70 mm, cycle 1.7 s |
| Speed | 4.1 cm/s |
| Stability margin | ≥ 11.4 mm |

**If we build it:** 8 × MG90S, ESP32 dev board, PCA9685 16-channel servo driver, 2S LiPo (7.4 V, 500 mAh),
6 V regulator for the servos (at least 5 A, several servos can pull current at the same time), PLA parts from
the lab 3D printer, rubber feet.

### How we used each lesson

| Lesson | Topic | Script | What we did |
|---|---|---|---|
| 1 | Q, X, W = f(Q) | `02` | foot workspace of v1 and v2, configuration vs task space |
| 2–3 | rotations, homogeneous transforms | `01` | frames {W}, {B}, {0} of each leg, body pitched 5° |
| 4 | DH, forward kinematics | `03` | modified DH table of the leg, chain vs direct check |
| 5 | inverse kinematics, workspace | `04`, `02` | analytical IK (2 branches), reachability, DLS check |
| 6 | Jacobian, singularity, manipulability | `05` | det J = −l1 l2 sin q2, velocity and force ellipses |
| 7 | statics, COM, dynamics | `01`, `06`, `08` | τ = Jᵀ F, COM as weighted average, leg dynamics |
| 8 | trajectories, time scaling | `07` | foot path in task space, quintic + lift profile |
| 9 | control, saturation, computed torque | `09` | servo model, load compensation as angle offset |
| 10 | integrated design, verification | `02`, `10` | design study, verification matrix v1 vs v2 |

## How to run

```bash
pip install numpy matplotlib
python 00_run_all.py        # runs scripts 01 to 10, about 40 s
```

Each script can also be run alone (for example in Spyder). Figures are saved in `figures/`, numbers in `results/`.
`quadruped.py` has all the robot data and models, so every script uses the same numbers.

| File | Content |
|---|---|
| `quadruped.py` | robot data, design versions v1/v2, kinematics, statics, dynamics, gait |
| `00_run_all.py` | runs all the scripts in order |
| `01_frames_and_com.py` | frames, body pitch, COM, support polygon |
| `02_leg_length_study.py` | design study for l1, l2 |
| `03_leg_dh_fk.py` | DH table, forward kinematics checks |
| `04_leg_ik.py` | IK branches, reachability, DLS |
| `05_jacobian_forces.py` | Jacobian, singularity, velocity/force ellipses |
| `06_gait_stability.py` | crawl gait, stability margin, foot forces |
| `07_foot_trajectory.py` | foot path, joint trajectories, time scaling |
| `08_torque_check.py` | servo torque and speed check |
| `09_servo_control.py` | servo model, load compensation |
| `10_verification_matrix.py` | verification matrix v1 vs v2 |

## Assumptions and limits

- Servo data are typical datasheet values (SG90: 1.8 kgf·cm, 0.10 s/60° at 4.8 V; MG90S: 2.2 kgf·cm, 0.08 s/60° at 6 V).
  Real servos can be weaker, so we only use 50 % of the torque and 70 % of the speed.
- Two servo numbers are **estimated** and should be measured in the lab: the proportional band
  (full torque at 10° error) and the rotor inertia seen at the output (1e-4 kg·m²).
  The torque check does not depend much on the rotor inertia (×0.5 or ×2 gives the same peak torque).
- Rigid links, flat floor, no foot slipping, feet are points. With 4 feet on the ground the forces are
  statically indeterminate; we use the minimum-norm solution.
- Stance is analyzed quasi-statically (the body moves slowly); the swing leg is simulated with its dynamics.
- Static stability only (no dynamic effects like ZMP). This is why the robot uses a slow crawl gait.
- The gear backlash of hobby servos (1–2°) is not in the model. It would add a couple of mm at the foot.
- The robot only walks straight (2 joints per leg, no sideways joint).

## References

- J. J. Craig, *Introduction to Robotics: Mechanics and Control*, chapters 2–9 (course textbook).
- Introduction to Robotics course slides and Python scripts, Lessons 1–10.
- TowerPro SG90 and MG90S servo datasheets.
