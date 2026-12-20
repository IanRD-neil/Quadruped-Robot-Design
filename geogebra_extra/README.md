# Extra: interactive leg in GeoGebra

This folder is an **extra** and is not needed to run the project. `quadruped_leg.ggb` is an interactive
GeoGebra file of one leg of our robot (design v2: thigh l1 = 85 mm, shank l2 = 50 mm). It is useful to
*see* the kinematics and the singularity live, for example during the questions of the presentation.

## How to open it

- GeoGebra Classic (desktop app), or online at geogebra.org/classic: menu → Open → `quadruped_leg.ggb`.

## What it shows

| Part | What you do | Chapter |
|---|---|---|
| Inverse kinematics | Drag the orange foot. GeoGebra computes q1 and q2 with the same formulas as `quadruped.py` (`ik_leg`) and draws the leg. Tick "Show the other IK branch" to see the knee-front solution too. | Ch. 4 |
| Forward kinematics | Tick "FK mode" and move the sliders q1 (hip) and q2 (knee). The text FK(IK(p)) − p shows that both ways give the same foot point. | Ch. 3 |
| Jacobian and singularity | det J = −l1 l2 sin q2 and \|sin q2\| are shown live. The blue ellipse is the foot velocity v = J q̇ for \|q̇\| = 1 rad/s. When the knee gets straight the ellipse gets flat and the red text warns about rule R2 (\|q2\| ≥ 20°). | Ch. 5 |
| Workspace and task | Grey circles: workspace of the foot (35 mm to 135 mm from the hip). Green box: foot region of requirement R1. Dashed curve: swing path of script 07. | Ch. 4, 7 |

The frame is the same as in the Python scripts: hip at the origin, x forward, z up, units in mm.
For the standing pose (foot 100 mm under the hip) it gives q1 = 29.98° and q2 = −88.15°, the same as script 05.
