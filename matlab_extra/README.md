# Extra: one leg in MATLAB

This folder is an **extra** and is not needed to run the project. The main work is in the Python scripts of
the repo. Here we wrote the model of one leg again in plain MATLAB (no toolbox), to check that the results
do not depend on the language or on our Python code.

`quadruped_leg.m` uses the same numbers as `quadruped.py` (design v2: thigh 85 mm, shank 50 mm, MG90S servos) and does:

1. **Chapter 3:** modified DH chain vs direct geometry for 500 random poses, and R<sup>T</sup>R = I.
2. **Chapter 4:** analytical IK (both branches) for the standing pose, and FK(IK(p)) = p over the swing path.
3. **Chapter 5:** Jacobian vs finite differences, det J = −l1 l2 sin q2, knee torque with τ = J<sup>T</sup>F for the
   standing leg and the almost straight leg, velocity ellipses.
4. **Chapter 6:** iterative Newton–Euler vs the closed form M q̈ + C q̇ + g (300 random states), swing torques of
   one leg split by term, effective mass at the foot M<sub>x</sub> = J<sup>−T</sup> M J<sup>−1</sup>, and an energy check (RK4)
   of the leg falling with the servos off.

At the end it prints a table next to the values of the Python scripts.

## Results (MATLAB R2026a)

| Check | MATLAB | Python |
|---|---|---|
| FK, DH chain vs geometry (max error) | 2.8 × 10⁻¹⁷ m | 2.8 × 10⁻¹⁷ m |
| Standing pose, knee back | q1 = 29.98°, q2 = −88.15° | 29.98°, −88.15° |
| Knee torque, standing → almost straight | 0.0402 → 0.0106 N·m | 0.0402 → 0.0106 N·m |
| σ<sub>min</sub> of J, standing → almost straight | 0.0408 → 0.0105 | 0.0408 → 0.0105 |
| Newton–Euler vs closed form (max error) | 4.2 × 10⁻¹⁷ N·m | 2.8 × 10⁻¹⁷ N·m |
| Swing peak torque, hip / knee | 20.7 / 18.0 mN·m | 20.7 / 18.0 mN·m |
| Effective mass at the foot, q2 = −88° | 74.1 g | 74.0 g |
| Energy drift, 1 s without friction | 3.1 × 10⁻¹⁷ J | 3.1 × 10⁻¹⁷ J |

The small difference in the effective mass is because the Python script takes the closest point of a grid of
knee angles and MATLAB uses exactly −88°.

## How to run

Open `quadruped_leg.m` in MATLAB and press **F5**. It takes a few seconds. The numbers are printed in the
Command Window and the figures are saved in `figures/`.

![leg and swing](figures/fig_leg_swing.png)

![swing torques](figures/fig_swing_torques.png)

![velocity ellipses](figures/fig_velocity_ellipses.png)
