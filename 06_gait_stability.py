"""
06_gait_stability.py  (Lessons 7-8)
Crawl gait and static stability. With 2-DOF legs the feet can not move sideways, so the
body can not sway left/right. The center of mass (COM) must stay inside the triangle of the
3 feet on the ground every time a leg is in the air.

v1: continuous crawl (body moves all the time, one leg in the air at a time).
v2: discontinuous crawl: the body only moves when all 4 feet are down
    (shift -> LH -> LF -> shift -> RH -> RF), wider stance, sensor mounted at the front.
"""
import os, json
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import quadruped as qp

os.makedirs("figures", exist_ok=True)
os.makedirs("results", exist_ok=True)

res = {}
R = {}
for name in ["v1", "v2"]:
    r = qp.analyze(name)
    R[name] = r
    g = r["gait"]
    k = np.argmin(r["margin"])
    Fz = max(np.max(r["legs"][leg]["F"][:, 1]) for leg in qp.LEGS)
    res[name] = dict(T=g["T"], speed=g["speed"], margin_min=float(r["margin"].min()), t_worst=float(r["t"][k]),
                     Fz_max=float(Fz), mass=r["m"])
    print(f"{name}: cycle T = {g['T']:.2f} s, speed = {g['speed']*100:.2f} cm/s "
          f"(need >= {qp.SPEED_REQ*100:.2f}), min stability margin = {r['margin'].min()*1000:.1f} mm "
          f"at t = {r['t'][k]:.2f} s (need >= {qp.MARGIN_REQ*1000:.0f}), max foot force = {Fz:.2f} N "
          f"(weight {r['m']*qp.G:.2f} N)")
print("  -> v1 has a negative margin: the COM leaves the support triangle and the robot tips over.")

# sensor position sweep for v2 (where do we mount the 50 g sensor?)
d0 = dict(qp.DESIGNS["v2"])
xb = np.arange(-0.010, 0.0301, 0.0025)
sweep = []
for x in xb:
    qp.DESIGNS["v2"] = dict(d0, x_body=x)
    r = qp.analyze("v2", dt=2e-3)
    t = r["t"]
    hind = np.zeros_like(t, dtype=bool); front = np.zeros_like(t, dtype=bool)
    for leg, mask in [("LH", hind), ("RH", hind), ("LF", front), ("RF", front)]:
        mask |= ~r["legs"][leg]["contact"]
    sweep.append((r["margin"][hind].min(), r["margin"][front].min()))
qp.DESIGNS["v2"] = d0
sweep = np.array(sweep)
best = xb[np.argmax(sweep.min(1))]
x_sensor = d0["x_body"] * qp.mass_body(d0) / qp.M_PAYLOAD
print(f"\nsensor sweep: best body COM offset = {best*1000:.1f} mm, we use {d0["x_body"]*1000:.1f} mm "
      f"-> sensor {x_sensor*1000:.0f} mm in front of the center")

# ---------------- figure 1 ----------------
fig, axes = plt.subplots(2, 2, figsize=(13, 9))
ax = axes[0, 0]
r = R["v2"]
for i, leg in enumerate(["LF", "RF", "LH", "RH"]):
    c = r["legs"][leg]["contact"]
    ax.fill_between(r["t"], i - 0.4, i + 0.4, where=c, color="tab:green", step="mid", alpha=0.8)
ax.fill_between(r["t"], -1.4, -0.6, where=np.abs(r["gait"]["body_v"]) > 1e-6, color="tab:orange", step="mid")
ax.set_yticks([-1, 0, 1, 2, 3]); ax.set_yticklabels(["body moves", "LF", "RF", "LH", "RH"])
ax.set_xlabel("t [s]"); ax.set_title("v2 gait diagram (green = foot on the ground)")
ax.grid(True, axis="x", alpha=0.3)

ax = axes[0, 1]
for name, col in [("v1", "tab:red"), ("v2", "tab:blue")]:
    ax.plot(R[name]["t"], R[name]["margin"] * 1000, color=col, lw=2,
            label=f"{name} (min {R[name]['margin'].min()*1000:.1f} mm)")
ax.axhline(qp.MARGIN_REQ * 1000, color="k", ls="--", label="requirement R6 (5 mm)")
ax.axhline(0, color="k", lw=0.8)
ax.set_ylim(-10, 40)
ax.text(0.27, 36, "4 feet down: margin > 40 mm", fontsize=8)
ax.set_xlabel("t [s]"); ax.set_ylabel("stability margin [mm]")
ax.set_title("Static stability margin during one cycle")
ax.legend(fontsize=8); ax.grid(True, alpha=0.3)

for ax, name in [(axes[1, 0], "v1"), (axes[1, 1], "v2")]:
    r = R[name]; d = qp.DESIGNS[name]; H = qp.hips(d)
    k = np.argmin(r["margin"])
    bx = r["gait"]["body_x"][k]
    feet = {leg: np.array([bx + H[leg][0] + r["gait"][leg]["x"][k], H[leg][1]]) for leg in qp.LEGS}
    st = [leg for leg in ["LF", "RF", "RH", "LH"] if r["legs"][leg]["contact"][k]]
    ax.add_patch(Polygon(np.array([feet[l] for l in st]), closed=True, fc="#d9ead3", ec="tab:green", lw=2,
                         label="support triangle"))
    for leg in qp.LEGS:
        on = r["legs"][leg]["contact"][k]
        ax.plot(*feet[leg] * 1000 / 1000, "o", ms=10, color="tab:green" if on else "white", mec="k")
        ax.text(feet[leg][0] + 0.006, feet[leg][1] + 0.006, leg + ("" if on else " (in the air)"), fontsize=8)
    c = r["com"][k]
    ax.plot(c[0], c[1], "r*", ms=15, label=f"COM, margin = {r['margin'][k]*1000:.1f} mm")
    ax.set_aspect("equal"); ax.grid(True, alpha=0.3)
    ax.set_xlim(bx - 0.16, bx + 0.16); ax.set_ylim(-0.13, 0.13)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.set_title(f"{name}: worst moment (t = {r['t'][k]:.2f} s)")
    ax.legend(fontsize=8, loc="lower right")
plt.tight_layout()
plt.savefig("figures/06_gait_stability.png", dpi=200)

# ---------------- figure 2: sensor position and foot forces ----------------
fig, axes = plt.subplots(1, 2, figsize=(13, 4.8))
ax = axes[0]
ax.plot(xb * 1000, sweep[:, 0] * 1000, "o-", label="worst margin while a hind leg swings")
ax.plot(xb * 1000, sweep[:, 1] * 1000, "s-", label="worst margin while a front leg swings")
ax.axvline(d0["x_body"] * 1000, color="k", ls=":", label=f"our choice: {d0['x_body']*1000:.1f} mm")
ax.axhline(qp.MARGIN_REQ * 1000, color="k", ls="--", lw=1)
ax.set_xlabel("COM of the body parts, x [mm] (moved by mounting the sensor at the front)")
ax.set_ylabel("min stability margin [mm]")
ax.set_title("Knee-back legs pull the COM back -> mount the sensor in front")
ax.legend(fontsize=8); ax.grid(True, alpha=0.3)
ax = axes[1]
r = R["v2"]
for leg in qp.LEGS:
    ax.plot(r["t"], r["legs"][leg]["F"][:, 1], lw=2, label=leg)
ax.axhline(r["m"] * qp.G / 4, color="k", ls=":", label="m g / 4")
ax.set_xlabel("t [s]"); ax.set_ylabel("vertical ground force [N]")
ax.set_title("v2 foot forces (Newton-Euler of the whole robot)")
ax.set_ylim(-0.1, 2.4)
ax.legend(fontsize=8, ncol=5, loc="upper center"); ax.grid(True, alpha=0.3)
plt.tight_layout()
plt.savefig("figures/06_sensor_position_forces.png", dpi=200)

json.dump(res, open("results/06_gait.json", "w"), indent=2)
plt.show()
