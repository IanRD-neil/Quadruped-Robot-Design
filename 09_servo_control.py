"""
09_servo_control.py  (Lesson 9)
A hobby servo is a position controller with a DC motor inside. Our model:
    u   = clip((q_cmd - q) / e_band, -1, 1)           (P controller, saturates at full PWM)
    tau = u * tau_stall - (tau_stall / w0) * qdot      (DC motor torque-speed line, Ch. 8)
So under a load torque the servo needs a position error: e = e_band * tau / tau_stall.

We can not send torque to a hobby servo, only an angle. So in v2 we add the model torque
(gravity / foot forces / dynamics, like computed torque) as an ANGLE OFFSET:
    q_cmd = q_des + e_band * (tau_model + b * qdot_des) / tau_stall
Checks: body height error in stance (R7 <= 2 mm) and swing foot tracking (R8 <= 5 mm).
"""
import os, json
import numpy as np
import matplotlib.pyplot as plt
import quadruped as qp

os.makedirs("figures", exist_ok=True)
os.makedirs("results", exist_ok=True)

def stance_error(name, comp, m_true=None):
    """quasi-static body height error of all stance legs over one cycle [m]"""
    d = qp.DESIGNS[name]; sv = qp.SERVOS[d["servo"]]
    b = sv["tau_stall"] / sv["w0"]
    r_true = qp.analyze(name, m_pay=m_true)          # real robot (maybe heavier payload)
    r_model = qp.analyze(name)                       # what the controller thinks
    err = np.zeros(len(r_true["t"]))
    for leg in qp.LEGS:
        Lt, Lm = r_true["legs"][leg], r_model["legs"][leg]
        st = Lt["contact"]
        need = Lt["tau"] + b * Lt["qd"]                       # torque the servo must make
        ff = (Lm["tau"] + b * Lm["qd"]) if comp else 0 * need  # torque we compensate
        dq = qp.E_BAND * (ff - need) / sv["tau_stall"]        # q - q_des
        for k in np.where(st)[0]:
            dz = qp.jacobian(Lt["q"][k], d["l1"], d["l2"])[1] @ dq[k]
            err[k] = max(err[k], abs(dz))
    return r_true["t"], err

def swing_sim(name, comp, leg="LH", dt=1e-4):
    """dynamic simulation of one swing with the servo model"""
    d = qp.DESIGNS[name]; sv = qp.SERVOS[d["servo"]]
    ts, b = sv["tau_stall"], sv["tau_stall"] / sv["w0"]
    T = (1 - d["beta"]) * d["T"] if d["gait"] == "continuous" else d["T_swing"]
    t = np.arange(0, T + 0.1, dt)                     # swing + 0.1 s to settle
    s = np.clip(t / T, 0, 1)
    x, xd, xdd, z, zd, zdd = qp.swing(s, T, d["S"])
    q1, q2, _ = qp.ik_leg(x, z, d["l1"], d["l2"])
    qd_des, qdd_des = qp.joint_rates(q1, q2, dict(xd=xd, zd=zd, xdd=xdd, zdd=zdd), d["l1"], d["l2"])
    q_des = np.c_[q1, q2]
    q, qd = q_des[0].copy(), np.zeros(2)
    P = np.zeros((len(t), 2)); E = np.zeros(len(t)); U = np.zeros((len(t), 2))
    for k in range(len(t)):
        q_cmd = q_des[k].copy()
        if comp:
            tau_ff = (qp.leg_M(q_des[k], d) + qp.J_ROTOR * np.eye(2)) @ qdd_des[k] \
                     + qp.leg_C(q_des[k], qd_des[k], d) + qp.leg_G(q_des[k], d)
            q_cmd += qp.E_BAND * (tau_ff + b * qd_des[k]) / ts
        u = np.clip((q_cmd - q) / qp.E_BAND, -1, 1)
        tau = u * ts - b * qd
        M = qp.leg_M(q, d) + qp.J_ROTOR * np.eye(2)
        qdd = np.linalg.solve(M, tau - qp.leg_C(q, qd, d) - qp.leg_G(q, d))
        qd = qd + dt * qdd; q = q + dt * qd                # semi-implicit Euler (like the class scripts)
        P[k] = qp.foot_rel(q[0], q[1], d["l1"], d["l2"]); U[k] = u
        E[k] = np.hypot(P[k, 0] - x[k], P[k, 1] - z[k])
    return t, np.c_[x, z], P, E, U

cases = [("v1", False, None, "v1: plain servo"),
         ("v2", False, None, "v2 without compensation"),
         ("v2", True, None, "v2 with compensation"),
         ("v2", True, 1.5 * qp.M_PAYLOAD, "v2 with comp., payload +50 %")]
res = {}
stance = {}
print("R7 body height error in stance (max over the cycle):")
for name, comp, mt, lab in cases:
    t, e = stance_error(name, comp, mt)
    stance[lab] = (t, e)
    res[lab] = {"body_height_error_mm": float(e.max() * 1000)}
    print(f"  {lab:32s} {e.max()*1000:5.2f} mm  {'PASS' if e.max() <= qp.SAG_REQ else 'FAIL'}")

print("\nR8 swing foot tracking (worst leg = LH):")
swing = {}
for name, comp, mt, lab in cases[:3]:
    t, p_des, p, e, u = swing_sim(name, comp)
    swing[lab] = (t, p_des, p, e)
    top = (p[:, 1].max() + qp.BODY_H) * 1000
    res[lab].update(swing_error_mm=float(e.max() * 1000), swing_top_mm=float(top),
                    saturated=bool(np.any(np.abs(u) >= 1)))
    print(f"  {lab:32s} peak error {e.max()*1000:5.2f} mm, foot top {top:4.1f} mm, "
          f"servo saturates: {bool(np.any(np.abs(u) >= 1))}  {'PASS' if e.max() <= 0.005 else 'FAIL'}")

# ---------------- figure ----------------
fig, axes = plt.subplots(1, 3, figsize=(17, 5))
ax = axes[0]
for lab, (t, e) in stance.items():
    ax.plot(t, e * 1000, lw=2, label=lab)
ax.axhline(qp.SAG_REQ * 1000, color="crimson", ls="--", label="R7 limit 2 mm")
ax.set_xlabel("t [s]"); ax.set_ylabel("body height error [mm]")
ax.set_title("Stance: servos 'give way' under the weight")
ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
ax = axes[1]
for lab, (t, p_des, p, e) in swing.items():
    ax.plot(p[:, 0] * 1000, p[:, 1] * 1000, lw=2, label=lab)
for lab, ls in [("v1: plain servo", ":"), ("v2 with compensation", "--")]:
    p_des = swing[lab][1]
    ax.plot(p_des[:, 0] * 1000, p_des[:, 1] * 1000, "k", ls=ls, lw=1.5, label="planned " + lab[:2])
ax.axhline(-(qp.BODY_H - qp.OBSTACLE) * 1000, color="gray", ls="-.", lw=1, label="top of 15 mm obstacle")
ax.set_xlabel("x [mm]"); ax.set_ylabel("z [mm]")
ax.set_title("Swing: foot path (LH leg)"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
ax = axes[2]
for lab, (t, p_des, p, e) in swing.items():
    ax.plot(t, e * 1000, lw=2, label=lab)
ax.axhline(5, color="crimson", ls="--", label="R8 limit 5 mm")
ax.set_xlabel("t [s]"); ax.set_ylabel("foot position error [mm]")
ax.set_title("Swing tracking error"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
plt.tight_layout()
plt.savefig("figures/09_servo_control.png", dpi=200)

json.dump(res, open("results/09_control.json", "w"), indent=2)
plt.show()
