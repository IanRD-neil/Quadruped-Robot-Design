"""
05_jacobian_forces.py  (Lessons 6-7)
Jacobian of the leg, singularity, manipulability over the foot region, and the
velocity / force duality: v = J qdot  and  tau = J^T F, and the foot error from servo backlash (dp = J dq).
Question: why do we keep the knee bent >= 20 deg (R2) if a straight leg needs less torque?
"""
import os, json
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import quadruped as qp

os.makedirs("figures", exist_ok=True)
os.makedirs("results", exist_ok=True)
d = qp.DESIGNS["v2"]
l1, l2 = d["l1"], d["l2"]

# ---- 1. check J against finite differences of the forward kinematics ----
q = np.array([0.5, -1.4])
J = qp.jacobian(q, l1, l2)
h = 1e-6
Jfd = np.zeros((2, 2))
for i in range(2):
    dq = np.zeros(2); dq[i] = h
    Jfd[:, i] = (np.array(qp.foot_rel(*(q + dq), l1, l2)) - np.array(qp.foot_rel(*(q - dq), l1, l2))) / (2 * h)
print("J(q) at q = (0.5, -1.4) rad:\n", np.round(J, 5))
print("max |J - J_finite_diff| =", f"{np.max(np.abs(J - Jfd)):.1e}")
print(f"det J = {np.linalg.det(J):.6f},  -l1 l2 sin(q2) = {-l1 * l2 * np.sin(q[1]):.6f}")
a, b = J[:, 0], J[:, 1]                       # J(e1), J(e2): images of the joint-rate basis
blade = a[0] * b[1] - a[1] * b[0]             # J(e1) ^ J(e2) in 2D = area of the mapped square
print(f"GA view (Lesson 6): J(e1) ^ J(e2) = {blade:.6f} = det J, so w = |det J| is the area scaling")
print("-> singular when sin(q2) = 0: leg fully straight (q2 = 0) or folded (q2 = 180 deg).")

# ---- 2. manipulability w = |det J| over the required foot region ----
X, Z = qp.region_grid(0.002)
q1, q2, ok = qp.ik_leg(X, Z, l1, l2)
W = np.abs(l1 * l2 * np.sin(q2))
w_max = l1 * l2
print(f"\nmanipulability in the foot region: min w/w_max = {W.min()/w_max:.2f}, max = {W.max()/w_max:.2f}")

# ---- 3. velocity and force ellipses: standing pose vs nearly straight leg ----
m = qp.mass_total(d)
F_stand = np.array([0.0, m * qp.G / 4])          # ground force on one foot when standing on 4 feet
poses = {}
q1s, q2s, _ = qp.ik_leg(0.0, -qp.BODY_H, l1, l2)
poses["standing (body 100 mm)"] = np.array([q1s, q2s])
q1t, q2t, _ = qp.ik_leg(0.0, -0.133, l1, l2)
poses["almost straight (body 133 mm)"] = np.array([q1t, q2t])
rows = {}
print(f"\nstanding on 4 feet, each foot carries {F_stand[1]:.2f} N:")
for name, qq in poses.items():
    Jq = qp.jacobian(qq, l1, l2)
    sv = np.linalg.svd(Jq, compute_uv=False)
    tau = -Jq.T @ F_stand
    rows[name] = dict(q_deg=np.rad2deg(qq).tolist(), sigma=sv.tolist(), tau=tau.tolist())
    print(f"  {name:30s} q2 = {np.rad2deg(qq[1]):6.1f} deg  sigma = {np.round(sv, 4)}  "
          f"tau = J^T F -> {np.round(np.abs(tau), 4)} N*m   cond(J) = {sv[0]/sv[1]:.1f}")
print("-> the straight leg needs less knee torque (the bones carry the load), but sigma_min is small:")
print("   the foot can hardly move up/down and small errors in q give big changes in the force.")
print("   This is why we keep |q2| >= 20 deg everywhere (R2).")

# ---- 4. servo backlash: how far does the foot move for a small joint error? dp = J dq ----
# hobby servos have some play in the gears. A small joint error dq moves the foot by dp = J dq
# (first-order, Lesson 6). Worst case: both joints off by the same amount, with the worst signs.
gL = qp.gait("v2")
q1c, q2c, _ = qp.ik_leg(gL["LF"]["x"], gL["LF"]["z"], l1, l2)
backlash = {}
print("\nservo backlash -> foot error over the walking cycle (dp = J dq, worst signs):")
for deg in [1.0, 2.0]:
    e = np.deg2rad(deg)
    worst = 0.0
    for k in range(0, len(q1c), 5):
        Jk = qp.jacobian(np.array([q1c[k], q2c[k]]), l1, l2)
        for sg in [(1, 1), (1, -1)]:
            worst = max(worst, np.linalg.norm(Jk @ (e * np.array(sg))))
    backlash[f"{deg:.0f}deg"] = worst
    print(f"  {deg:.0f} deg on both joints -> up to {worst*1000:.1f} mm at the foot")
print("-> the stability margin (11.4 mm) and the obstacle clearance (25 mm lift for a 15 mm cable)")
print("   are bigger than this error, so the backlash of the servos does not break R6 or R8.")

# ---------------- figure ----------------
fig, axes = plt.subplots(1, 3, figsize=(16, 5))
ax = axes[0]
im = ax.contourf(X * 1000, Z * 1000, W / w_max, levels=20, cmap="viridis")
g = qp.gait("v2")
ax.plot(g["LF"]["x"] * 1000, g["LF"]["z"] * 1000, "w--", lw=2, label="foot path (one cycle)")
plt.colorbar(im, ax=ax, label="w(q) / w_max = |sin q2|")
ax.set_xlabel("x [mm]"); ax.set_ylabel("z [mm]")
ax.set_title("Manipulability over the required foot region")
ax.legend(loc="lower right", fontsize=8)
t = np.linspace(0, 2 * np.pi, 200)
circle = np.vstack([np.cos(t), np.sin(t)])
for (name, qq), col in zip(poses.items(), ["tab:blue", "tab:red"]):
    Jq = qp.jacobian(qq, l1, l2)
    v = Jq @ circle                                    # unit joint speed -> foot velocity
    f = np.linalg.inv(Jq.T) @ circle                   # unit joint torque -> foot force
    axes[1].plot(v[0], v[1], color=col, lw=2, label=name)
    axes[2].plot(f[0], f[1], color=col, lw=2, label=name)
axes[1].set_title("Velocity ellipse  v = J qdot  (|qdot| = 1 rad/s)")
axes[1].set_xlabel("v_x [m/s]"); axes[1].set_ylabel("v_z [m/s]")
axes[2].set_title("Force ellipse  F = J^-T tau  (|tau| = 1 N*m)")
axes[2].set_xlabel("F_x [N]"); axes[2].set_ylabel("F_z [N]")
axes[2].set_xlim(-110, 110); axes[2].set_ylim(-110, 110)
for ax in axes[1:]:
    ax.set_aspect("equal"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8, loc="upper right")
    ax.axhline(0, color="k", lw=0.5); ax.axvline(0, color="k", lw=0.5)
plt.tight_layout()
plt.savefig("figures/05_jacobian_ellipses.png", dpi=200)

json.dump({"w_min_ratio": float(W.min() / w_max), "poses": rows, "backlash_foot_error_m": backlash}, open("results/05_jacobian.json", "w"), indent=2)
plt.show()
