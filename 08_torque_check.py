"""
08_torque_check.py  (Lessons 7, 8, 10)
Servo torque and speed check for the whole walking cycle (requirement R5) and payload
robustness (R3).
  stance legs: tau = -J^T F_ground + g(q) + J_rotor qddot      (statics, Lesson 7)
  swing leg:   tau = (M(q) + J_rotor) qddot + c(q, qdot) + g(q) (dynamics, Lesson 7)
Hobby servo rules: |tau| <= 50 % of stall torque, |qdot| <= 70 % of no-load speed.
"""
import os, json
import numpy as np
import matplotlib.pyplot as plt
import quadruped as qp

os.makedirs("figures", exist_ok=True)
os.makedirs("results", exist_ok=True)

out = {}
R = {}
for name in ["v1", "v2"]:
    d = qp.DESIGNS[name]; sv = qp.SERVOS[d["servo"]]
    r = qp.analyze(name); R[name] = r
    c = qp.servo_check(r, name)
    worst_leg = max(qp.LEGS, key=lambda leg: np.max(np.abs(r["legs"][leg]["tau"])))
    j = int(np.argmax(np.abs(r["legs"][worst_leg]["tau"]).max(0)))
    out[name] = {k: float(v) for k, v in c.items()}
    print(f"{name} ({d['servo']} at {sv['volt']} V, stall {sv['tau_stall']:.3f} N*m, no-load {sv['w0']:.1f} rad/s):")
    print(f"   max |tau|  = {c['tau_max']:.3f} N*m  -> ratio {c['torque_ratio']:.2f}  "
          f"(worst: {worst_leg} {'hip' if j == 0 else 'knee'})")
    print(f"   max |qdot| = {c['w_max']:.2f} rad/s -> ratio {c['speed_ratio']:.2f}   "
          f"{'PASS' if max(c['torque_ratio'], c['speed_ratio']) <= 1 else 'FAIL'}")

# R3: payload robustness, 1.5 x payload (75 g instead of 50 g)
for name in ["v1", "v2"]:
    r = qp.analyze(name, m_pay=1.5 * qp.M_PAYLOAD)
    c = qp.servo_check(r, name)
    out[name]["torque_ratio_payload150"] = float(c["torque_ratio"])
    out[name]["margin_payload150"] = float(r["margin"].min())
    print(f"{name} with 75 g payload: torque ratio {c['torque_ratio']:.2f}, stability margin {r['margin'].min()*1000:.1f} mm")

# sensitivity to the estimated rotor inertia
J0 = qp.J_ROTOR
for f in [0.5, 2.0]:
    qp.J_ROTOR = f * J0
    c = qp.servo_check(qp.analyze("v2", dt=2e-3), "v2")
    print(f"v2 with J_rotor x{f}: torque ratio {c['torque_ratio']:.2f}, speed ratio {c['speed_ratio']:.2f}")
    out["v2"][f"torque_ratio_Jrotor_x{f}"] = float(c["torque_ratio"])
qp.J_ROTOR = J0

# where does the torque come from? stance vs swing for v2
r = R["v2"]
st_max = max(np.max(np.abs(r["legs"][l]["tau"][r["legs"][l]["contact"]])) for l in qp.LEGS)
sw_max = max(np.max(np.abs(r["legs"][l]["tau"][~r["legs"][l]["contact"]])) for l in qp.LEGS)
print(f"\nv2: max stance torque {st_max:.3f} N*m, max swing torque {sw_max:.3f} N*m")

# swing time sweep: the static (gravity) part does not go away
d0 = dict(qp.DESIGNS["v2"])
Tsw = np.arange(0.20, 0.81, 0.05)
st_part, sw_part = [], []
for T in Tsw:
    qp.DESIGNS["v2"] = dict(d0, T_swing=T)
    rr = qp.analyze("v2", dt=2e-3)
    st_part.append(max(np.max(np.abs(rr["legs"][l]["tau"][rr["legs"][l]["contact"]])) for l in qp.LEGS))
    sw_part.append(max(np.max(np.abs(rr["legs"][l]["tau"][~rr["legs"][l]["contact"]])) for l in qp.LEGS))
qp.DESIGNS["v2"] = d0

# ---------------- figure ----------------
fig, axes = plt.subplots(1, 3, figsize=(17, 5))
ax = axes[0]
sv = qp.SERVOS["MG90S"]
L = r["legs"]["LH"]
ax.plot(r["t"], L["tau"][:, 0], lw=2, label="LH hip")
ax.plot(r["t"], L["tau"][:, 1], lw=2, label="LH knee")
ax.fill_between(r["t"], -0.2, 0.2, where=~L["contact"], color="tab:orange", alpha=0.12, step="mid", label="LH in the air")
for s in [1, -1]:
    ax.axhline(s * qp.TORQUE_USE * sv["tau_stall"], color="crimson", ls="--", label="50 % stall" if s == 1 else None)
ax.set_ylim(-0.15, 0.15)
ax.set_xlabel("t [s]"); ax.set_ylabel("servo torque [N*m]")
ax.set_title("v2 torque of the LH leg (one cycle)"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[1]
for name, col in [("v1", "tab:red"), ("v2", "tab:blue")]:
    d = qp.DESIGNS[name]; s = qp.SERVOS[d["servo"]]
    w = np.concatenate([np.abs(R[name]["legs"][l]["qd"]).ravel() for l in qp.LEGS])
    tq = np.concatenate([np.abs(R[name]["legs"][l]["tau"]).ravel() for l in qp.LEGS])
    ax.scatter(w[::5], tq[::5], s=3, color=col, alpha=0.4, label=f"{name} operating points ({d['servo']})")
    ww = np.linspace(0, s["w0"], 50)
    ax.plot(ww, s["tau_stall"] * (1 - ww / s["w0"]), color=col, lw=1.5, label=f"{d['servo']} torque-speed line")
    ax.add_patch(plt.Rectangle((0, 0), qp.SPEED_USE * s["w0"], qp.TORQUE_USE * s["tau_stall"], fc="none", ec=col,
                               ls="--", lw=1.5))
ax.set_xlim(0, 18); ax.set_ylim(0, 0.25)
ax.set_xlabel("|joint speed| [rad/s]"); ax.set_ylabel("|torque| [N*m]")
ax.set_title("Operating points vs servo limits (dashed box = allowed)")
ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[2]
ax.plot(Tsw, st_part, "o-", label="max stance torque (holds the body)")
ax.plot(Tsw, sw_part, "s-", label="max swing torque (moves the leg)")
ax.axhline(qp.TORQUE_USE * sv["tau_stall"], color="crimson", ls="--", label="50 % stall MG90S")
ax.axvline(d0["T_swing"], color="k", ls=":", label="our swing time")
ax.set_xlabel("swing time [s]"); ax.set_ylabel("max |torque| [N*m]")
ax.set_title("Slower swing helps the swing leg,\nbut the weight on the stance legs stays")
ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
plt.tight_layout()
plt.savefig("figures/08_torque_check.png", dpi=200)

json.dump(out, open("results/08_torque.json", "w"), indent=2)
plt.show()
