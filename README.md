# Introduction to Robotics: Design Project - Quadruped Walking Robot

**Course:** Introduction to Robotics, NTUST, Fall 2026 (final project)
**Team:** Ian Ruiz Diaz, Gonzalo Silvano, Josias Mendez, Misael Cuevas

> All six parts are done: the final design (v2) passes the 8 requirements. See the
> [verification matrix](#verification-matrix-10_verification_matrixpy-lesson-10) and the [final design](#final-design).
> Where we cover **Chapter 4 (kinematics / frame allocation), Chapter 5 (velocity, acceleration and Jacobian)
> and Chapter 6 (dynamics)**: see the [chapter map](#chapter-map-by-textbook-chapter).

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
- [x] **Part 5:** velocity and acceleration propagation, Jacobian in different frames, full dynamics (Newton–Euler and Lagrange)
- [x] **Part 6:** walking animation (GIF and HD video), servo backlash check, chapter map by textbook chapter, small fixes

## Chapter map (by textbook chapter)

The professor asked that the design uses the chapters on **kinematics / frame allocation**, on **velocity,
acceleration and the Jacobian**, and on **dynamics**. In the textbook (J. J. Craig, *Introduction to Robotics*,
3rd ed.) these are **Chapters 3 to 6**: frames in Chapter 3, inverse kinematics in Chapter 4, Jacobian in
Chapter 5 and dynamics in Chapter 6. We also used Chapters 2 and 7–10. The course slides call some of these
topics by lesson number (Lessons 4–7), so we write both.

| Craig chapter | Topic | Course lesson | Scripts | What it gives our robot |
|---|---|---|---|---|
| 2 | Spatial descriptions and transformations | Lessons 1–3 | `01` | the feet in the world: W_T_B · B_T_0 · 0_T_foot, body pitch check |
| **3** | **Manipulator kinematics: frames, modified DH, FK** | Lesson 4 | `01`, `03` | frames {W}, {B}, {0}, {1}, {2}, {F}; DH table; FK checked two ways (1e-16 m) |
| **4** | **Inverse kinematics, workspace** | Lesson 5 | `04`, `02` | closed-form IK with 2 branches (knee back), workspace covers 100 % of the region |
| **5** | **Jacobians: velocities and static forces** | Lesson 6 (and 7 for τ = Jᵀ F) | `05`, `11` | det J = l1 l2 sin q2 → R2; J three ways; J̇ q̇ up to 4.1 m/s²; backlash δp = J δq |
| **6** | **Manipulator dynamics** | Lesson 7 | `12`, `08` | Newton–Euler = Lagrange = closed form; servo torques; stance model within 1.5 % |
| 7 | Trajectory generation | Lesson 8 | `07`, `06` | quintic foot path in the swing, body shift of the crawl |
| 8 | Manipulator-mechanism design | Lessons 1, 10 | `02`, `10` | number of joints, leg length design study (85 / 50 mm) |
| 9–10 | Linear and nonlinear control | Lesson 9 | `09` | servo model and load compensation (computed-torque idea) |
| – | Design method: task → requirements → verification | Lesson 10 | `10`, `13` | verification matrix v1 2/8 → v2 8/8, walking animation |

### Detail of the three chapters the professor asked for

The course slides call the first group "Chapter 4", so in the table below "4" means frames (Craig ch. 3) and inverse
kinematics (Craig ch. 4) together.

| Chapter | What the chapter asks | Textbook (Craig, 3rd ed.) | Where (scripts) | Main result in our robot |
|---|---|---|---|---|
| **4. Kinematics / frame allocation** (Lessons 4–5) | frames on the links, base / flange / tool frames, modified DH, forward kinematics checked with two representations, inverse kinematics, workspace | §3.4 frame convention, eq. (3.6), §3.8–3.9 standard frames; §4.4 planar arm IK, eqs. (4.14)–(4.16), (4.27); §4.8 | [`01`](#frames-and-center-of-mass-01_frames_and_compy-lessons-13-and-7), [`03`](#dh-table-and-forward-kinematics-03_leg_dh_fkpy-lesson-4), [`04`](#inverse-kinematics-04_leg_ikpy-lesson-5), [`02`](#leg-length-design-study-02_leg_length_studypy-lessons-1-5-6-and-10) | frames {W}, {B}, {0}, {1}, {2}, {F} of every leg, modified DH table, FK checked (error 1e-16 m), analytical IK with 2 branches, foot workspace covers 100 % of the region |
| **5. Velocity, acceleration and Jacobian** (Lesson 6, and Lesson 7 for τ = Jᵀ F) | ṗ_E = J(q) q̇, Jacobian columns z_i × (p_E − p_i), SVD and manipulability, singularities, velocity propagation link to link, Jacobian in other frames, static forces and power Wᵀ V = τᵀ q̇, acceleration p̈ = J q̈ + J̇ q̇ | §5.6 eqs. (5.45), (5.47); Example 5.3; §5.7 (5.66)–(5.67); §5.8 Example 5.4 (5.73); §5.9 (5.80)–(5.83); §5.10 (5.96); §6.2 (6.32)–(6.34) | [`11`](#velocity-acceleration-and-jacobian-11_velocity_accelerationpy-chapter-5), [`05`](#jacobian-and-forces-05_jacobian_forcespy-lessons-67), [`07`](#foot-trajectory-07_foot_trajectorypy-lesson-8) | three ways give the same J (∂p_E/∂q, column formula, propagation); det J = l1 l2 sin q2 → requirement R2; J̇ q̇ is up to 4.1 m/s² in the swing (can not be dropped); the stance foot does not slip |
| **6. Dynamics** (Lesson 7) | mass properties (inertia tensor, parallel axis), M(q) q̈ + C(q, q̇) q̇ + g(q) + F(q, q̇) = τ + Jᵀ W_ext, Euler–Lagrange and Newton–Euler, mass matrix as kinetic-energy metric, inverse dynamics, forward dynamics with energy check, Cartesian dynamics | §6.3 (6.26); §6.4 (6.29)–(6.30); §6.5 (6.46)–(6.53); §6.7–6.8 (6.59); §6.9 (6.69)–(6.76); §6.10 (6.99); §6.11 (6.110), (6.114); §6.12 (6.115) | [`12`](#dynamics-12_dynamicspy-chapter-6), [`08`](#servo-torque-and-speed-08_torque_checkpy-lessons-7-8-and-10) | Newton–Euler = Lagrange = closed form; swing torque split into its parts; the quasi-static stance model is right within 1.5 %; energy is conserved in the simulation; the effective foot mass blows up near the singularity |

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

### Frame allocation (Chapter 4)
We put the frames on the leg with the link-frame attachment procedure of the textbook (Craig §3.4), the same
modified DH convention as Lesson 4. The leg is like the planar arm of Craig Example 3.3, with two joints:

1. **Joint axes:** the hip and the knee axes are both parallel to the body y axis (planar 2R).
2. **Common perpendicular:** the axes are parallel, so the common perpendicular is along the thigh, from the hip
   to the knee. The origin of {i} is on joint axis i (we choose d_i = 0).
3. **Z_i** points along joint axis i.
4. **X_i** points along the common perpendicular, so X1 goes along the thigh: a1 = l1, α1 = 0.
5. **Y_i** completes a right-hand frame.
6. **{0}** matches {1} when q1 = 0, so a0 = α0 = d1 = 0. We point x0 **down**, so q1 = 0 is the leg hanging
   straight down and gravity is +x0. For the last frame we put the foot frame {F} = Tx(l2) from {2}, like the
   tip frame {3} of Craig Example 5.3, so the extra parameters are zero.

With these frames every link transform is the modified DH block of Lesson 4 and Craig (3.6):
i−1_T_i = Rx(α_(i−1)) Tx(a_(i−1)) Rz(θ_i) Tz(d_i).

Standard frames (Craig §3.8) and base / flange / tool frames (Lesson 4, W_T_E(q) = W_T_B · B_T_F(q) · F_T_E):

| Craig name | Lesson 4 name | Our frame | Where |
|---|---|---|---|
| station {S} | world {W} | {W} | on the floor, fixed |
| base {B} | base {B} | body frame {B}, plus the fixed hip mount B_T_0 of each leg | moves with the body |
| wrist {W} (last link frame) | flange {F} | {2} at the knee, x2 along the shank | the robot model ends here |
| tool {T} | tool {E} | foot {F} = Tx(l2) from {2} | if we change the foot pad, only this transform changes |
| goal {G} | – | planned foot point of the gait | from the trajectory of script 07 |

Full chain of one foot (the "where is the tool?" of Craig §3.9): W_T_F = W_T_B · B_T_0 · 0_T_1(q1) · 1_T_2(q2) · 2_T_F.
Like Lesson 4 asks, we check the forward kinematics with two representations (direct geometry and the DH chain,
script 03) and with the matrix checks RᵀR = I, det R = 1 and easy poses by hand.

### Inverse kinematics (`04_leg_ik.py`, Lesson 5)
The leg IK is the algebraic solution of the planar arm in Craig §4.4: c2 from (4.14), s2 = ±√(1 − c2²) from
(4.15) (the ± gives the two branches), θ2 = Atan2(s2, c2) (4.16) and θ1 = Atan2(y, x) − Atan2(k2, k1) (4.27).
The leg IK has two branches (knee back / knee front). We always use **knee back** (q2 < 0); the other
branch hits the knee limit. FK(IK(p)) gives back p for every point of the foot path of the walking cycle
(6800 points, error 4e-17 m). A DLS solver also converges, but from a bad seed it goes to the other branch,
so the robot uses the analytical IK.

![ik](figures/04_ik_branches_dls.png)

## Part 2: Jacobian, gait and trajectory

### Jacobian and forces (`05_jacobian_forces.py`, Lessons 6–7)
det J = −l1 l2 sin q2 (in the GA view of Lesson 6 this is the area J(e1) ∧ J(e2)), so the leg is singular
when it is straight. *Note on the sign:* here J is written in the body directions (x forward, z up). In the hip frame
{0} (x0 down, script 11) the same leg gives det J = +l1 l2 sin q2. Only the sign changes with the frame; |det J| and
the singularity at q2 = 0 are the same. A straight leg needs less knee torque to hold the body (τ = Jᵀ F: 0.011 instead of
0.040 N·m), but it almost cannot move the foot up and down (σ_min drops from 0.041 to 0.010). Force and
velocity are dual. That is why we ask for |q2| ≥ 20° (R2).

**Servo backlash.** Hobby servos have 1–2° of play in the gears. With δp = J δq (Lesson 6) over the walking cycle,
1° on both joints moves the foot up to **2.5 mm** and 2° up to **5.0 mm**. This is smaller than the stability margin
(11.4 mm) and the obstacle clearance (25 mm lift for a 15 mm cable), so it does not break R6 or R8.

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
| 4 | DH, forward kinematics, base / flange / tool frames | `03` | modified DH table of the leg, chain vs direct check |
| 5 | inverse kinematics, workspace | `04`, `02` | analytical IK (2 branches), reachability, DLS check |
| 6 | Jacobian, singularity, manipulability | `05`, `11` | det J = −l1 l2 sin q2, velocity and force ellipses, velocity and acceleration propagation |
| 7 | statics, COM, dynamics | `01`, `06`, `08`, `12` | τ = Jᵀ F, COM as weighted average, Newton–Euler and Lagrange, simulation |
| 8 | trajectories, time scaling | `07` | foot path in task space, quintic + lift profile |
| 9 | control, saturation, computed torque | `09` | servo model, load compensation as angle offset |
| 10 | integrated design, verification | `02`, `10` | design study, verification matrix v1 vs v2 |

## Part 5: velocity, acceleration and dynamics (Chapters 5 and 6)

Parts 1–4 already used the Jacobian and the leg dynamics, but some steps were only inside other scripts. In this
part we do them with the methods of Lessons 6–7 and of the textbook, and we check them against the model of
`quadruped.py`.

### Velocity, acceleration and Jacobian (`11_velocity_acceleration.py`, Chapter 5)
Lesson 6 gives the Jacobian as ṗ_E = J(q) q̇ with J = ∂p_E/∂q, and the column formula J_v,i = z_i × (p_E − p_i)
(the foot velocity from unit velocity at joint i). The textbook also propagates the velocities and accelerations
from the hip to the foot, link by link on the DH frames (outward), and the foot force back to the joints (inward):

- ω_(i+1) = R ω_i + q̇_(i+1) Z,  v_(i+1) = R (v_i + ω_i × P_(i+1))  (Craig (5.45), (5.47))
- ω̇_(i+1) = R ω̇_i + (R ω_i) × q̇_(i+1) Z + q̈_(i+1) Z,  v̇_(i+1) = R (ω̇_i × P + ω_i × (ω_i × P) + v̇_i)  (Craig (6.32), (6.34))
- f_i = R f_(i+1),  n_i = R n_(i+1) + P_(i+1) × f_i,  τ_i = n_i · Z  (Craig (5.80)–(5.83))

What we found:

- **Three ways, same J:** ∂p_E/∂q (script 05), the column formula z_i × (p_E − p_i) and the velocity propagation
  give the same Jacobian (500 random states, errors below 4e-16).
- **J in another frame:** written in the foot frame, F_J = [[l1 s2, 0], [l1 c2 + l2, l2]], the same as 3J of the 2-link
  arm in Craig Example 5.3, eq. (5.66). Rotated to the hip, 0_J = 0_R_F · F_J (like (5.67)) is the J of script 05.
  det J = l1 l2 sin q2 in both frames (Craig Example 5.4, (5.73)), so the singularity does not depend on the frame.
- **Acceleration:** p̈ = J q̈ + J̇ q̇ holds over the whole cycle (error 3e-15 m/s²). In the swing the J̇ q̇
  part is up to **4.1 m/s²** (J q̈ is up to 9.2 m/s²), so q̈ = J⁻¹ p̈ without J̇ q̇ would be wrong.
- **Moving base:** if we give the hip the velocity of the body, the stance foot has a world speed of 1e-16 m/s,
  so **the stance feet do not slip**. The swing foot moves at up to 0.44 m/s.
- **Static forces (Lesson 7, Craig (5.96)):** τ = Jᵀ F is the same as the inward force propagation (error 4e-17 N·m). In stance
  the floor force needs up to 0.078 N·m at the hip and 0.067 N·m at the knee (LF leg).
- **Power (Lesson 7):** the power of the foot force Wᵀ V is the same as the joint power τᵀ q̇ (error 5e-17 W,
  peak 51 mW). This is the duality: J maps velocities forward, Jᵀ maps forces backward.

![velocity](figures/11_velocity_acceleration.png)

### Dynamics (`12_dynamics.py`, Chapter 6)
We use the equation of Lesson 7, **M(q) q̈ + C(q, q̇) q̇ + g(q) + F(q, q̇) = τ + Jᵀ W_ext**
(Craig (6.59) writes the same equation as τ = M(Θ) Θ̈ + V(Θ, Θ̇) + G(Θ), so C(q, q̇) q̇ = V and g(q) = G;
with friction and contact it becomes (6.114)).

**Mass properties.** The thigh (PLA + knee servo) has 23.6 g, its COM is 66.6 mm from the hip and
Izz_C = 1.66e-5 kg·m². The shank (PLA + rubber foot) has 7.0 g, its COM is 35.7 mm from the knee and
Izz_C = 1.9e-6 kg·m². In the link frame the tensor about the COM is diag(≈0, I, I), because a thin bar has almost
no inertia about its own axis. With the parallel-axis shift I_O = I_C + m (|r|² I − r rᵀ) (Lesson 7, Craig (6.26)) the thigh has
Izz_O = 1.21e-4 kg·m² about the hip, and R I Rᵀ writes the same tensor in frame {0} (Izz stays the same, Ixx and
Ixy change). So an inertia always needs its reference point and its frame.

**Three ways to get the torques, same answer:**
1. **Euler–Lagrange (Lesson 7, Craig §6.9 (6.69)–(6.76)):** K = ½ q̇ᵀ M(q) q̇ with M(q) = Σ (m Jvᵀ Jv + Izz Jωᵀ Jω), C(q, q̇) from the
   Christoffel symbols of M, and g(q) = ∂U/∂q with U = Σ m gᵀ p_C. We do it with numerical derivatives.
2. **Iterative Newton–Euler (Craig §6.5, (6.46)–(6.53)):** outward pass for ω, ω̇ and v̇ of every link and its COM, then
   F = m v̇_C and N = I ω̇ + ω × I ω, then the inward pass for the forces and torques. Gravity goes in with the
   trick of Craig §6.5, 0_v̇_0 = −g (in {0} gravity is +x0, so 0_v̇_0 = (−9.81, 0, 0) m/s²).
3. **Closed form** in `quadruped.py` (used by scripts 08 and 09). It is the 2-link result of Craig §6.7 (6.58),
   but with the mass spread along the links (COM at lc and inertia I about the COM) instead of point masses at
   the link ends:
   - M11 = I1 + m1 lc1² + I2 + m2 (l1² + lc2² + 2 l1 lc2 c2),  M12 = I2 + m2 (lc2² + l1 lc2 c2),  M22 = I2 + m2 lc2²
   - C(q, q̇) q̇ = m2 l1 lc2 s2 · [ −(2 q̇1 q̇2 + q̇2²),  q̇1² ]
   - g(q) = g · [ m1 lc1 s1 + m2 (l1 s1 + lc2 s12),  m2 lc2 s12 ]

For 300 random states, Newton–Euler vs closed form: error 3e-17 N·m. Lagrange vs closed form: 3e-8 N·m
(it is a bit bigger only because of the numerical derivatives).

**Mass matrix as a kinetic-energy metric.** M(q) is symmetric and positive definite and only depends on q2. For
the leg alone κ(M) = λmax/λmin goes from 14 to 35 over the walking postures (it is very anisotropic, because the
shank is so light). With the servo rotors (J_r on the diagonal) κ(M) is only 2.2–3.1, so the joints "feel"
almost the same inertia in every direction.

**Inverse dynamics in the swing** (peak values, LF leg):

| Term | hip [mN·m] | knee [mN·m] |
|---|---|---|
| M(q) q̈ (inertia of the leg) | 17.4 | 2.0 |
| C(q, q̇) q̇ (Coriolis + centrifugal) | 1.6 | 0.6 |
| g(q) (gravity) | 14.4 | 2.5 |
| J_r q̈ (servo rotor) | 10.6 | 18.6 |
| **total (as in script 08)** | **20.7** | **18.0** |
| F = b q̇ (viscous gearbox friction, Craig (6.110), estimate, b = 2e-4 N·m·s/rad) | 1.2 | 1.5 |

*Note:* every row is the **peak** of that term over the swing, and the peaks happen at different times
(for example gravity is biggest when the leg is far forward, the inertia when it accelerates). So the rows do not
add up to the total; the total is the peak of the sum.

The velocity terms C q̇ are small because our leg moves slowly. At the hip, gravity and the inertia of the leg are
the big parts. At the knee the biggest part is the **servo's own rotor**: the gearbox (about 120:1) makes the tiny
motor look like a big inertia. That number is estimated, so script 08 also checks it ×0.5 and ×2. Like in the
Lesson 7 homework, gravity does not go away when the swing is slower (script 08 shows this too).

**Stance with the full dynamics.** In scripts 08 and 09 the stance legs use the quasi-static model
(τ = −Jᵀ F + g). Here we use the full equation with τ + Jᵀ W_ext (W_ext = floor force on the foot) and the hip
accelerating with the body (Newton–Euler). The difference is at most 1.0 mN·m (**1.5 %** of the peak stance
torque), so the quasi-static stance model is OK for our slow crawl.

**Forward dynamics and simulation check.** q̈ = M(q)⁻¹ (τ − C q̇ − g − F) (Lesson 7, Craig (6.115)), integrated
with RK4 (dt = 0.1 ms; Craig (6.117) shows the simpler Euler integration),
for a leg that falls with the servos off (robot held in the air, so the leg is a double pendulum). Without
friction the total energy K + U stays constant (relative drift 2e-15), so M, C and g fit together. With friction
b q̇ the total energy goes down, as it should.

**Cartesian dynamics (Craig §6.10, (6.99)).** The effective mass felt at the foot is M_x = J⁻ᵀ M J⁻¹. In the standing pose it
is 23–74 g. With the knee at −20° it is already up to 1.1 kg, and at −3° about 48 kg: near the singularity the
servos can not accelerate the foot in one direction. This is another reason for R2 (knee always bent ≥ 20°).

![dynamics](figures/12_dynamics.png)

## Part 6: walking animation (`13_walking_animation.py`)

This script puts the models together: the gait of script 06, the IK of every leg (script 04), the FK to draw the
legs (script 03) and the COM and the stability margin (scripts 01 and 06). Two cycles in slow motion (×4):

- side view: orange leg = in the air, blue legs = on the floor;
- top view: the red star (COM) always stays inside the green support polygon;
- right: the stability margin never goes below the 5 mm line of R6 (minimum 11.4 mm).

![walking](figures/13_walking.gif)

`python 13_walking_animation.py --hq` also makes `figures/13_walking.mp4` (1920×1080, 13.6 s, needs ffmpeg).

**Video of our presentation (3D view).** The same v2 gait in 3D: legs, body with the sensor, support polygon and
COM, with the top view and the stability margin on the right. Click the image to open the video
(`figures/walking_simulation_3d.mp4`, 1920×1080, 13.6 s, slow motion ×4).

[![3D walking simulation](figures/walking_simulation_3d_still.png)](figures/walking_simulation_3d.mp4)

## How to run

```bash
pip install numpy matplotlib
python 00_run_all.py        # runs scripts 01 to 13, about 1 min
python 13_walking_animation.py --hq   # optional: HD video (needs ffmpeg, about 2 min)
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
| `05_jacobian_forces.py` | Jacobian, singularity, velocity/force ellipses, servo backlash |
| `06_gait_stability.py` | crawl gait, stability margin, foot forces |
| `07_foot_trajectory.py` | foot path, joint trajectories, time scaling |
| `08_torque_check.py` | servo torque and speed check |
| `09_servo_control.py` | servo model, load compensation |
| `10_verification_matrix.py` | verification matrix v1 vs v2 |
| `11_velocity_acceleration.py` | Jacobian three ways, velocity / acceleration propagation, Jacobian in other frames, static forces, power |
| `12_dynamics.py` | mass properties, Lagrange and Newton–Euler, M q̈ + C q̇ + g + F, κ(M), simulation and energy check, Cartesian dynamics |
| `13_walking_animation.py` | animation of v2 walking: legs, support polygon, COM and margin (GIF, and MP4 with `--hq`) |

### Extra: MATLAB version of one leg

The folder [`matlab_extra/`](matlab_extra/) has `quadruped_leg.m`, the same leg model written again in plain MATLAB
(FK, IK, Jacobian and dynamics, Chapters 3–6). It is only an extra check: it gives the same numbers as the Python
scripts (for example the swing peak torques 20.7 / 18.0 mN·m).

### Extra: interactive leg in GeoGebra

The folder [`geogebra_extra/`](geogebra_extra/) has `quadruped_leg.ggb`, one leg that you can move with the mouse:
drag the foot (IK, Chapter 4) or use the sliders (FK, Chapter 3), and see det J, the velocity ellipse and the
singularity warning live (Chapter 5). It is only a visual extra.

## Assumptions and limits

- Servo data are typical datasheet values (SG90: 1.8 kgf·cm, 0.10 s/60° at 4.8 V; MG90S: 2.2 kgf·cm, 0.08 s/60° at 6 V).
  Real servos can be weaker, so we only use 50 % of the torque and 70 % of the speed.
- Two servo numbers are **estimated** and should be measured in the lab: the proportional band
  (full torque at 10° error) and the rotor inertia seen at the output (1e-4 kg·m²).
  The torque check does not depend much on the rotor inertia (×0.5 or ×2 gives the same peak torque).
- Rigid links, flat floor, no foot slipping, feet are points. With 4 feet on the ground the forces are
  statically indeterminate; we use the minimum-norm solution.
- Stance is analyzed quasi-statically (the body moves slowly); the swing leg is simulated with its dynamics.
  Script 12 checks the stance with the full dynamics: the difference is only 1.5 %.
- Static stability only (no dynamic effects like ZMP). This is why the robot uses a slow crawl gait.
- The gear backlash of hobby servos (1–2°) is not in the dynamic model. Script 05 checks it with δp = J δq:
  up to 2.5–5.0 mm at the foot, smaller than the stability margin and the step height.
- The robot only walks straight (2 joints per leg, no sideways joint).

## References

- J. J. Craig, *Introduction to Robotics: Mechanics and Control*, 3rd ed., Pearson Prentice Hall, 2005 (course textbook):
  - ch. 3: §3.4 convention for affixing frames to links, eq. (3.6), Example 3.3; §3.8 frames with standard names;
    §3.9 where is the tool? (scripts 01, 03);
  - ch. 4: §4.4 algebraic solution of the planar arm, eqs. (4.14)–(4.16) and (4.27); §4.8 the standard frames (script 04);
  - ch. 5: §5.6 velocity propagation (5.45), (5.47) and Example 5.3; §5.7 Jacobians (5.66), (5.67); §5.8 singularities,
    Example 5.4; §5.9 static forces (5.80)–(5.83); §5.10 Jacobians in the force domain (5.96) (scripts 05, 11);
  - ch. 6: §6.2 acceleration propagation (6.32)–(6.34); §6.3 mass distribution and parallel-axis theorem (6.26);
    §6.4 Newton's and Euler's equations (6.29), (6.30); §6.5 iterative Newton–Euler (6.46)–(6.53); §6.7–6.8 closed
    form and structure (6.58), (6.59); §6.9 Lagrangian formulation (6.69)–(6.76); §6.10 Cartesian dynamics (6.99);
    §6.11 friction (6.110), (6.114); §6.12 dynamic simulation (6.115)–(6.117) (scripts 08, 12);
  - ch. 2: spatial descriptions and transformations (script 01);
  - ch. 7–10: trajectory generation, mechanism design, linear and nonlinear control (scripts 02, 07, 09, 10).
- Introduction to Robotics course slides, homeworks and Python scripts, Lessons 1–10 (Chapters 4–6: Lessons 4, 6 and 7).
- TowerPro SG90 and MG90S servo datasheets.
