"""
02_leg_length_study.py  (Lessons 1, 5, 6, 10)
Design study for the leg lengths x_d = (l1 thigh, l2 shank).

Step 1 (kinematics): sample the required foot region, solve the IK with our knee-back branch
        and check joint limits + knee bend >= 20 deg  ->  coverage must be 100 % (R1, R2).
Step 2 (whole robot): for every leg that passes step 1 we run the full walking cycle
        (gait + statics + dynamics) and compute
        Phi(x_d) = max(servo torque ratio, servo speed ratio)    (R5, must be <= 1)
        and the static stability margin (R6, must be >= 5 mm).
We choose the feasible design with the smallest Phi (the servos work the least).
Links must be >= 40 mm so the servo and its horn fit (packaging).
"""
import os, json, time
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import quadruped as qp

os.makedirs("figures", exist_ok=True)
os.makedirs("results", exist_ok=True)

X, Z = qp.region_grid(0.005)
x, z = X.ravel(), Z.ravel()

def coverage(l1, l2):
    q1, q2, ok = qp.ik_leg(x, z, l1, l2)
    good = ok & qp.joint_ok(q1, q2, use_margin=True)
    reach = ok & qp.joint_ok(q1, q2, use_margin=False)
    sin_min = np.min(np.abs(np.sin(q2[reach]))) if reach.any() else 0.0
    return 100 * good.mean(), sin_min, good

L = np.round(np.arange(qp.MIN_LINK, 0.1001, 0.005), 3)
n = len(L)
COV = np.zeros((n, n)); PHI = np.full((n, n), np.nan); MARG = np.full((n, n), np.nan)
base = dict(qp.DESIGNS["v2"])
t0 = time.time()
for i, l1 in enumerate(L):
    for j, l2 in enumerate(L):
        COV[j, i] = coverage(l1, l2)[0]
        if COV[j, i] >= 100.0 - 1e-9:
            qp.DESIGNS["v2"] = dict(base, l1=l1, l2=l2)
            r = qp.analyze("v2", dt=4e-3)
            c = qp.servo_check(r, "v2")
            PHI[j, i] = max(c["torque_ratio"], c["speed_ratio"])
            MARG[j, i] = 1000 * r["margin"].min()
qp.DESIGNS["v2"] = base
print(f"evaluated {np.sum(~np.isnan(PHI))} legs with the full walking cycle in {time.time()-t0:.1f} s")

feas = (COV >= 100 - 1e-9) & (PHI <= 1.0) & (MARG >= qp.MARGIN_REQ * 1000)
PHI_f = np.where(feas, PHI, np.inf)
j, i = np.unravel_index(np.argmin(PHI_f), PHI_f.shape)
best = (L[i], L[j])
print(f"\nbest design: l1 = {best[0]*1000:.0f} mm, l2 = {best[1]*1000:.0f} mm, Phi = {PHI[j, i]:.3f}, "
      f"margin = {MARG[j, i]:.1f} mm")
print("\n5 best feasible designs:")
print("  l1 [mm]  l2 [mm]   Phi    margin [mm]")
order = np.argsort(PHI_f, axis=None)[:5]
top = []
for k in order:
    jj, ii = np.unravel_index(k, PHI_f.shape)
    top.append(dict(l1=float(L[ii]), l2=float(L[jj]), phi=float(PHI[jj, ii]), margin=float(MARG[jj, ii])))
    print(f"   {L[ii]*1000:5.0f}    {L[jj]*1000:5.0f}   {PHI[jj, ii]:.3f}     {MARG[jj, ii]:5.1f}")

res = {"best": {"l1": float(best[0]), "l2": float(best[1]), "phi": float(PHI[j, i])}, "top5": top}
for name in ["v1", "v2"]:
    d = qp.DESIGNS[name]
    cov, smin, _ = coverage(d["l1"], d["l2"])
    res[name] = dict(l1=d["l1"], l2=d["l2"], coverage=float(cov), sin_min=float(smin),
                     q2_min_deg=float(np.rad2deg(np.arcsin(min(smin, 1.0)))))
    print(f"\n{name}: l1={d['l1']*1000:.0f} mm, l2={d['l2']*1000:.0f} mm -> coverage {cov:.1f} %, "
          f"min |sin q2| = {smin:.3f} (need >= {np.sin(qp.Q2_MARGIN):.3f})")
assert abs(best[0] - qp.DESIGNS["v2"]["l1"]) < 1e-9 and abs(best[1] - qp.DESIGNS["v2"]["l2"]) < 1e-9, \
    "update DESIGNS['v2'] in quadruped.py with the best legs"

# ---------------- figure 1: design maps ----------------
L1g, L2g = np.meshgrid(L, L)
fig, axes = plt.subplots(1, 2, figsize=(13, 5.5))
ax = axes[0]
im = ax.contourf(L1g * 1000, L2g * 1000, COV, levels=np.linspace(0, 100, 21), cmap="viridis")
ax.contour(L1g * 1000, L2g * 1000, (COV >= 99.99).astype(float), levels=[0.5], colors="white", linewidths=2)
plt.colorbar(im, ax=ax, label="coverage of the foot region [%]")
ax.set_title("Step 1: kinematic coverage (white line = 100 %)")
ax = axes[1]
im = ax.pcolormesh(L1g * 1000, L2g * 1000, np.ma.masked_invalid(PHI), cmap="magma_r", vmin=0.8, vmax=1.3,
                   shading="nearest")
plt.colorbar(im, ax=ax, label="Phi = max(torque ratio, speed ratio)")
bad = ~np.isnan(PHI) & ~feas
ax.scatter(L1g[bad] * 1000, L2g[bad] * 1000, marker="x", c="cyan", s=25,
           label="fails R5 (Phi > 1) or R6 (margin < 5 mm)")
ax.set_title("Step 2: full walking cycle with MG90S servos")
for ax in axes:
    ax.scatter([qp.DESIGNS["v1"]["l1"] * 1000], [qp.DESIGNS["v1"]["l2"] * 1000], c="crimson", s=90, marker="X",
               label="v1 first guess (55, 55)")
    ax.scatter([best[0] * 1000], [best[1] * 1000], c="gold", s=160, marker="*", edgecolor="k",
               label=f"v2 chosen ({best[0]*1000:.0f}, {best[1]*1000:.0f})")
    ax.set_xlabel("thigh l1 [mm]"); ax.set_ylabel("shank l2 [mm]")
    ax.legend(fontsize=8, loc="upper right")
plt.tight_layout()
plt.savefig("figures/02_leg_design_map.png", dpi=200)

# ---------------- figure 2: foot workspace of v1 and v2 ----------------
fig, axes = plt.subplots(1, 2, figsize=(12, 5.2))
rng = np.random.default_rng(3)
Q = np.c_[rng.uniform(*qp.Q1_LIM, 30000), rng.uniform(*qp.Q2_LIM, 30000)]
for ax, name in zip(axes, ["v1", "v2"]):
    d = qp.DESIGNS[name]
    fx, fz = qp.foot_rel(Q[:, 0], Q[:, 1], d["l1"], d["l2"])
    marg = np.abs(Q[:, 1]) >= qp.Q2_MARGIN
    ax.scatter(fx[marg] * 1000, fz[marg] * 1000, s=1, c="tab:green", alpha=0.25)
    ax.scatter(fx[~marg] * 1000, fz[~marg] * 1000, s=1, c="0.6", alpha=0.3)
    cov, _, good = coverage(d["l1"], d["l2"])
    ax.scatter(x[~good] * 1000, z[~good] * 1000, s=12, c="crimson", label="region point NOT covered")
    ax.add_patch(Rectangle((qp.REGION_X[0] * 1000, qp.REGION_Z[0] * 1000), (qp.REGION_X[1] - qp.REGION_X[0]) * 1000,
                           (qp.REGION_Z[1] - qp.REGION_Z[0]) * 1000, fc="none", ec="k", ls="--", lw=1.8,
                           label="required foot region"))
    ax.plot(0, 0, "ks", ms=8, label="hip")
    ax.set_aspect("equal"); ax.grid(True, alpha=0.3)
    ax.set_xlim(-160, 160); ax.set_ylim(-160, 60)
    ax.set_xlabel("x [mm] (forward)"); ax.set_ylabel("z [mm]")
    ax.set_title(f"{name}: l1={d['l1']*1000:.0f}, l2={d['l2']*1000:.0f} mm -> coverage {cov:.1f} %")
    ax.legend(fontsize=8, loc="upper right")
fig.suptitle("Foot workspace W = f(Q_lim)  (green: knee bent >= 20 deg, grey: too close to a straight leg)")
plt.tight_layout()
plt.savefig("figures/02_foot_workspace.png", dpi=200)

json.dump(res, open("results/02_design.json", "w"), indent=2)
plt.show()
