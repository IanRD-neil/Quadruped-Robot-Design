"""
07_foot_trajectory.py  (Lesson 8)
Foot trajectory of one leg. We plan in TASK space (the foot), not in joint space, because
  - in stance all feet on the ground must move back on a straight line at the same speed,
    or they slip on the floor;
  - in swing the foot must go up STEP_H to clear the obstacle.
Then the IK gives q(t), and qdot = J^-1 pdot, qddot = J^-1 (pddot - Jdot qdot).
Swing: x(s) quintic, z(s) = -h + STEP_H * 64 s^3 (1-s)^3,  s = t / T_swing.
"""
import os, json
import numpy as np
import matplotlib.pyplot as plt
import quadruped as qp

os.makedirs("figures", exist_ok=True)
os.makedirs("results", exist_ok=True)
d = qp.DESIGNS["v2"]
sv = qp.SERVOS[d["servo"]]
w_lim = qp.SPEED_USE * sv["w0"]

r = qp.analyze("v2")
t = r["t"]; L = r["legs"]["LF"]; g = r["gait"]["LF"]
print(f"v2 LF leg: q1 in [{np.rad2deg(L['q'][:,0].min()):.1f}, {np.rad2deg(L['q'][:,0].max()):.1f}] deg, "
      f"q2 in [{np.rad2deg(L['q'][:,1].min()):.1f}, {np.rad2deg(L['q'][:,1].max()):.1f}] deg")
print(f"peak |qdot| = {np.abs(L['qd']).max(0).round(2)} rad/s  (servo limit 70 % of no-load = {w_lim:.2f} rad/s)")
print(f"peak |qddot| = {np.abs(L['qdd']).max(0).round(1)} rad/s^2")
st = g["contact"]
print(f"stance: foot z = {g['z'][st].min()*1000:.2f} .. {g['z'][st].max()*1000:.2f} mm (flat line, no slipping)")
print(f"swing: highest foot point = {(g['z'].max() + qp.BODY_H)*1000:.1f} mm above the floor")

# ---- time scaling: how short can the swing be? ----
d0 = dict(qp.DESIGNS["v2"])
Tsw = np.arange(0.15, 0.51, 0.025)
peak_ratio, speeds = [], []
for T in Tsw:
    qp.DESIGNS["v2"] = dict(d0, T_swing=T)
    rr = qp.analyze("v2", dt=2e-3)
    c = qp.servo_check(rr, "v2")
    peak_ratio.append(c["speed_ratio"]); speeds.append(rr["gait"]["speed"])
qp.DESIGNS["v2"] = d0
peak_ratio, speeds = np.array(peak_ratio), np.array(speeds)
T_min = Tsw[np.argmax(peak_ratio <= 1.0)]
print(f"\nshortest swing time with speed ratio <= 1: {T_min:.3f} s  (we use {d0['T_swing']:.2f} s)")
print("peak speed scales like 1/T, so going from 0.30 s to 0.20 s would need 1.5x faster servos.")

# ---------------- figure ----------------
fig, axes = plt.subplots(2, 2, figsize=(13, 9))
ax = axes[0, 0]
ax.plot(g["x"][st] * 1000, g["z"][st] * 1000, ".", ms=2, color="tab:green", label="stance (on the floor)")
ax.plot(g["x"][~st] * 1000, g["z"][~st] * 1000, "-", lw=2.5, color="tab:orange", label="swing (in the air)")
ax.axhline(-(qp.BODY_H - qp.OBSTACLE) * 1000, color="k", ls=":", label="top of a 15 mm obstacle")
ax.set_xlabel("x [mm] (relative to the hip)"); ax.set_ylabel("z [mm]")
ax.set_title("Foot path in task space (LF leg, one cycle)")
ax.set_aspect("equal"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
ax.set_ylim(-108, -65)

ax = axes[0, 1]
ax.plot(t, np.rad2deg(L["q"][:, 0]), lw=2, label="q1 hip")
ax.plot(t, np.rad2deg(L["q"][:, 1]), lw=2, label="q2 knee")
ax.fill_between(t, -130, 60, where=~st, color="tab:orange", alpha=0.12, step="mid", label="LF in the air")
ax.set_ylim(-130, 60)
ax.set_xlabel("t [s]"); ax.set_ylabel("joint angle [deg]")
ax.set_title("Joint trajectories q(t) from the IK"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[1, 0]
ax.plot(t, L["qd"][:, 0], lw=2, label="hip")
ax.plot(t, L["qd"][:, 1], lw=2, label="knee")
ax.axhline(w_lim, color="crimson", ls="--", label="70 % of no-load speed (MG90S, 6 V)")
ax.axhline(-w_lim, color="crimson", ls="--")
ax.set_xlabel("t [s]"); ax.set_ylabel("joint speed [rad/s]")
ax.set_title("Joint speeds: the knee is the fastest joint"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[1, 1]
ax.plot(Tsw, peak_ratio, "o-", label="peak speed / allowed speed (all legs)")
ax.axhline(1, color="crimson", ls="--")
ax.axvline(d0["T_swing"], color="k", ls=":", label=f"our swing time {d0['T_swing']:.2f} s")
ax.set_xlabel("swing time T_swing [s]"); ax.set_ylabel("speed ratio [-]")
ax2 = ax.twinx()
ax2.plot(Tsw, speeds * 100, "s--", color="tab:green", label="walking speed")
ax2.axhline(qp.SPEED_REQ * 100, color="tab:green", ls=":", lw=1)
ax2.set_ylabel("walking speed [cm/s]", color="tab:green")
ax.set_title("Time scaling: faster swing = faster walking, but faster servos")
h1, l1_ = ax.get_legend_handles_labels(); h2, l2_ = ax2.get_legend_handles_labels()
ax.legend(h1 + h2, l1_ + l2_, fontsize=8, loc="upper right"); ax.grid(True, alpha=0.3)
plt.tight_layout()
plt.savefig("figures/07_foot_trajectory.png", dpi=200)

json.dump({"qd_peak": np.abs(L["qd"]).max(0).tolist(), "T_swing_min": float(T_min),
           "swing_top_mm": float((g["z"].max() + qp.BODY_H) * 1000)},
          open("results/07_trajectory.json", "w"), indent=2)
plt.show()
