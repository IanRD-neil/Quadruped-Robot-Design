| Req. | Requirement | Method | Threshold | v1 result | v1 | v2 result | v2 | Fix type | Redesign action (v1 -> v2) |
|---|---|---|---|---|---|---|---|---|---|
| R1 | Foot reaches the whole region (stride 70 mm, height 100+-10 mm, lift 25 mm) | IK over region, script 02 | >= 100.0 % | 84.7 | REVISE | 100.0 | PASS | geometry | longer legs chosen by the design study: l1 = 85 mm, l2 = 50 mm |
| R2 | Knee never close to straight (|q2| >= 20 deg) | min |sin q2| over region, script 02 | >= 0.342 - | 0.000 | REVISE | 0.762 | PASS | geometry | same new legs: the region is reached with the knee bent |
| R3 | Carries 50 g payload, still OK with +50 % (75 g) | torque ratio with 75 g, script 08 | <= 1.000 - | 0.711 | PASS | 0.864 | PASS | - | - |
| R4 | Walking speed >= 3.33 cm/s (1 m in 30 s) | gait timing, script 06 | >= 3.33 cm/s | 7.50 | PASS | 4.12 | PASS | - | - |
| R5 | Servo torque <= 50 % stall and speed <= 70 % no-load | statics + dynamics, script 08 | <= 1.000 - | 2.260 | REVISE | 0.838 | PASS | timing + actuation | swing 0.20 s -> 0.30 s, SG90 (4.8 V) -> MG90S (6 V) |
| R6 | Static stability margin >= 5 mm | COM vs support triangle, script 06 | >= 5.00 mm | -2.27 | REVISE | 11.41 | PASS | timing + geometry | discontinuous crawl, wider stance (65 -> 90 mm), sensor mounted at the front |
| R7 | Body height error in stance <= 2 mm (payload +50 %) | servo model, script 09 | <= 2.00 mm | 3.04 | REVISE | 0.34 | PASS | control | add the load torque (J^T F) to the servo command as an angle offset |
| R8 | Swing foot tracking error <= 5 mm | servo simulation, script 09 | <= 5.00 mm | 20.33 | REVISE | 0.05 | PASS | control | feedforward of the leg dynamics (computed-torque idea) as an angle offset |
