"""
11_velocity_acceleration.py  (Chapter 5: velocity, acceleration and the Jacobian; Lessons 6-7)
In Lesson 6 we got the Jacobian as pE_dot = J(q) qdot, J = d pE / d q, and the column formula
J_v,i = z_i x (pE - p_i). Here we also do the link-to-link propagation of the textbook
(Craig 3rd ed., sec. 5.6, 5.9 and 6.2) on the DH frames of one leg, {0} hip -> {1} thigh -> {2} shank -> {F} foot,
and check that the three ways give the same J that we used in scripts 05 and 07.

  velocity (outward):      w_{i+1}  = R w_i + qd_{i+1} Z                        Craig (5.45)
                           v_{i+1}  = R (v_i + w_i x P_{i+1})                  Craig (5.47)
  acceleration (outward):  wd_{i+1} = R wd_i + (R w_i) x qd_{i+1} Z + qdd_{i+1} Z      Craig (6.32)
                           vd_{i+1} = R (wd_i x P_{i+1} + w_i x (w_i x P_{i+1}) + vd_i)  Craig (6.34)
  static forces (inward):  f_i = R f_{i+1},   n_i = R n_{i+1} + P_{i+1} x f_i,   tau_i = n_i . Z
                                                                               Craig (5.80)-(5.83)
with R = {i+1}_R_{i} and P_{i+1} = position of frame {i+1} in frame {i}.
Questions:
  - do we get the same J as before (and the same J in frame {F} as Craig Example 5.3, eq. (5.66))?
  - is pddot = J qddot + Jdot qdot right, and how big is the Jdot qdot part?
  - does the stance foot really stand still on the floor (no slipping) when the body moves?
  - is tau = J^T F (Craig (5.96)) the same as pushing the foot force back link by link?
  - power check of Lesson 7: W^T V = tau^T qdot (the foot force does the same power as the joints)
"""
import os, json
import numpy as np
import matplotlib.pyplot as plt
import quadruped as qp

os.makedirs("figures", exist_ok=True)
os.makedirs("results", exist_ok=True)
d = qp.DESIGNS["v2"]
l1, l2 = d["l1"], d["l2"]
Z = np.array([0.0, 0.0, 1.0])


def link_frames(q):
    """(R, P) for 0->1, 1->2, 2->F, with R = {i}_R_{i+1} and P = {i}_P_{i+1} (from the DH table)"""
    Ts = [qp.mdh(*row) for row in qp.dh_table(q, l1)] + [qp.Tx(l2)]
    return [(T[:3, :3], T[:3, 3]) for T in Ts]


def outward(q, qd, qdd, v0=np.zeros(3), vd0=np.zeros(3)):
    """velocity and acceleration propagation from the hip to the foot.
    v0, vd0 = velocity / acceleration of the hip in frame {0} (zero if the body is still).
    returns w, wd, v, vd of the foot frame, written in {F}, and 0_R_F"""
    w, wd, v, vd = np.zeros(3), np.zeros(3), v0.copy(), vd0.copy()
    rates = [(qd[0], qdd[0]), (qd[1], qdd[1]), (0.0, 0.0)]   # {F} is fixed to the shank
    R0F = np.eye(3)
    for (R, P), (dq, ddq) in zip(link_frames(q), rates):
        Ri = R.T                                              # {i+1}_R_{i}
        v_n = Ri @ (v + np.cross(w, P))
        vd_n = Ri @ (np.cross(wd, P) + np.cross(w, np.cross(w, P)) + vd)
        w_n = Ri @ w + dq * Z
        wd_n = Ri @ wd + np.cross(Ri @ w, dq * Z) + ddq * Z
        w, wd, v, vd = w_n, wd_n, v_n, vd_n
        R0F = R0F @ R
    return w, wd, v, vd, R0F


def to_body(p0):
    """vector in frame {0} (x0 down, y0 back) -> (x forward, z up) like in quadruped.py"""
    return np.array([-p0[1], -p0[0]])


def from_body(xz):
    """(x forward, z up) -> vector in frame {0}"""
    return np.array([-xz[1], -xz[0], 0.0])


def joint_torques_static(q, f_F):
    """static force propagation from the foot to the hip. f_F = force of the foot ON the floor,
    written in {F}. returns the joint torques (tau1, tau2) needed to hold it"""
    (R01, P01), (R12, P12), (R2F, P2F) = link_frames(q)
    f2 = R2F @ f_F; n2 = np.cross(P2F, f2)                     # frame {2} (knee)
    f1 = R12 @ f2;  n1 = R12 @ n2 + np.cross(P12, f1)          # frame {1} (hip)
    return np.array([n1[2], n2[2]])


rng = np.random.default_rng(1)

# ---- 1. velocity propagation = J qdot ----
err_v = 0.0
for _ in range(500):
    q = np.array([rng.uniform(*qp.Q1_LIM), rng.uniform(*qp.Q2_LIM)])
    qd = rng.normal(0, 5, 2)
    _, _, vF, _, R0F = outward(q, qd, np.zeros(2))
    err_v = max(err_v, np.max(np.abs(to_body(R0F @ vF) - qp.jacobian(q, l1, l2) @ qd)))
print(f"1) velocity propagation vs J qdot, 500 random states: max error = {err_v:.1e} m/s")

# ---- 1b. geometric column formula of Lesson 6: J_v,i = z_i x (pE - p_i) ----
# (modified DH: joint i turns about Z_i of frame {i}, its origin is p_i)
err_col = 0.0
for _ in range(500):
    q = np.array([rng.uniform(*qp.Q1_LIM), rng.uniform(*qp.Q2_LIM)])
    T = np.eye(4); origins, axes = [], []
    for Ti in [qp.mdh(*row) for row in qp.dh_table(q, l1)]:
        T = T @ Ti
        origins.append(T[:3, 3]); axes.append(T[:3, 2])
    pE = (T @ qp.Tx(l2))[:3, 3]
    Jg = np.column_stack([np.cross(z, pE - p) for z, p in zip(axes, origins)])   # in frame {0}
    Jg_body = np.array([-Jg[1], -Jg[0]])                     # rows (x fwd, z up)
    err_col = max(err_col, np.max(np.abs(Jg_body - qp.jacobian(q, l1, l2))))
print(f"   column formula z_i x (pE - p_i) (Lesson 6) vs J of script 05: max error = {err_col:.1e} m")

# ---- 2. the Jacobian from the propagation, in frame {F} and in frame {0} ----
q = np.array([np.deg2rad(30), np.deg2rad(-88)])                # standing pose
FJ = np.zeros((3, 2))
for i in range(2):
    e = np.zeros(2); e[i] = 1.0
    FJ[:, i] = outward(q, e, np.zeros(2))[2]                   # column i = foot velocity for qd = e_i
_, _, _, _, R0F = outward(q, np.zeros(2), np.zeros(2))
s2, c2 = np.sin(q[1]), np.cos(q[1])
FJ_book = np.array([[l1 * s2, 0.0], [l1 * c2 + l2, l2]])      # Craig (5.66): 3J of the 2-link arm (tip frame)
J0 = (R0F @ FJ)[:2]                                            # 0_J = 0_R_F  F_J
print("\n2) Jacobian at the standing pose q = (30, -88) deg")
print("   F_J from the propagation:\n", np.round(FJ[:2], 5))
print("   F_J book formula [[l1 s2, 0], [l1 c2 + l2, l2]]:\n", np.round(FJ_book, 5))
print(f"   max difference = {np.max(np.abs(FJ[:2] - FJ_book)):.1e}")
print(f"   det(F_J) = {np.linalg.det(FJ[:2]):.6f},  det(0_J) = {np.linalg.det(J0):.6f},  "
      f"l1 l2 sin(q2) = {l1 * l2 * s2:.6f}")
print("   -> the determinant does not depend on the frame, so the singularity (sin q2 = 0) is the same.")
print(f"   0_J (rows x0, y0) vs J of script 05 (rows x fwd, z up): max difference "
      f"{np.max(np.abs(np.array([-J0[1], -J0[0]]) - qp.jacobian(q, l1, l2))):.1e}")

# ---- 3. acceleration along the walking cycle: pddot = J qddot + Jdot qdot ----
r = qp.analyze("v2")
t = r["t"]; L = r["legs"]["LF"]; g = r["gait"]["LF"]; gait = r["gait"]
n = len(t)
p_d = np.zeros((n, 2)); p_dd = np.zeros((n, 2)); Jqdd = np.zeros((n, 2)); Jdqd = np.zeros((n, 2))
v_world = np.zeros((n, 2))
for k in range(n):
    q, qd, qdd = L["q"][k], L["qd"][k], L["qdd"][k]
    _, _, vF, vdF, R0F = outward(q, qd, qdd)
    p_d[k] = to_body(R0F @ vF)
    p_dd[k] = to_body(R0F @ vdF)
    Jdqd[k] = to_body(R0F @ outward(q, qd, np.zeros(2))[3])    # qddot = 0 -> only the Jdot qdot part
    Jqdd[k] = qp.jacobian(q, l1, l2) @ qdd
    # same leg, but now the hip moves with the body (base velocity of the chain)
    vb = from_body([gait["body_v"][k], 0.0])
    _, _, vFw, _, _ = outward(q, qd, qdd, v0=vb)
    v_world[k] = to_body(R0F @ vFw)
plan_d = np.c_[g["xd"], g["zd"]]
plan_dd = np.c_[g["xdd"], g["zdd"]]
err_d = np.max(np.abs(p_d - plan_d))
err_dd = np.max(np.abs(p_dd - plan_dd))
err_sum = np.max(np.abs(p_dd - (Jqdd + Jdqd)))
sw = ~g["contact"]
print(f"\n3) LF leg, one walking cycle ({n} samples)")
print(f"   foot velocity from propagation vs planned pdot:      max error = {err_d:.1e} m/s")
print(f"   foot acceleration from propagation vs planned pddot: max error = {err_dd:.1e} m/s^2")
print(f"   pddot - (J qddot + Jdot qdot):                       max error = {err_sum:.1e} m/s^2")
print(f"   in the swing: max |J qddot| = {np.max(np.linalg.norm(Jqdd[sw], axis=1)):.2f} m/s^2, "
      f"max |Jdot qdot| = {np.max(np.linalg.norm(Jdqd[sw], axis=1)):.2f} m/s^2")
print("   -> Jdot qdot is NOT small, so qddot = J^-1 pddot (without Jdot qdot) would be wrong.")

st = g["contact"]
print(f"\n4) world velocity of the LF foot (hip moves with the body):")
print(f"   stance: max |v_foot| = {np.max(np.linalg.norm(v_world[st], axis=1)):.1e} m/s  -> no slipping")
print(f"   swing:  max |v_foot| = {np.max(np.linalg.norm(v_world[sw], axis=1)):.3f} m/s")

# ---- 5. static forces: J^T F vs inward propagation over the whole stance ----
tau_JT = np.zeros((n, 2)); tau_in = np.zeros((n, 2))
for k in np.where(st)[0]:
    q = L["q"][k]
    F_on_floor = -L["F"][k]                                    # the foot pushes the floor (Newton 3)
    _, _, _, _, R0F = outward(q, np.zeros(2), np.zeros(2))
    tau_in[k] = joint_torques_static(q, R0F.T @ from_body(F_on_floor))
    tau_JT[k] = qp.jacobian(q, l1, l2).T @ F_on_floor
err_tau = np.max(np.abs(tau_in - tau_JT))
print(f"\n5) static torques in stance: inward propagation vs J^T F, max error = {err_tau:.1e} N*m")
print(f"   max |tau| from the floor force: hip {np.abs(tau_JT[:, 0]).max():.4f}, "
      f"knee {np.abs(tau_JT[:, 1]).max():.4f} N*m")

# ---- 6. power check (Lesson 7): W^T V = tau^T qdot ----
# W = force of the foot on the floor, V = foot velocity relative to the hip
P_task = np.array([(-L["F"][k]) @ p_d[k] for k in range(n)])
P_joint = np.array([tau_JT[k] @ L["qd"][k] for k in range(n)])
err_P = np.max(np.abs(P_task[st] - P_joint[st]))
print(f"\n6) power in stance: W^T V vs tau^T qdot, max error = {err_P:.1e} W "
      f"(peak power {np.abs(P_joint[st]).max()*1000:.1f} mW)")

# ---------------- figure ----------------
fig, axes = plt.subplots(2, 2, figsize=(13, 9))
ts = t[sw]
ax = axes[0, 0]
ax.plot(ts, plan_d[sw, 0], lw=2.5, color="tab:blue", label="planned xdot (script 07)")
ax.plot(ts, plan_d[sw, 1], lw=2.5, color="tab:orange", label="planned zdot")
ax.plot(ts[::12], p_d[sw, 0][::12], "o", ms=4, mfc="none", color="k", label="velocity propagation")
ax.plot(ts[::12], p_d[sw, 1][::12], "o", ms=4, mfc="none", color="k")
ax.set_xlabel("t [s] (LF swing)"); ax.set_ylabel("foot velocity [m/s]")
ax.set_title("Foot velocity: propagation link by link = J qdot"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[0, 1]
ax.plot(ts, p_dd[sw, 0], lw=2.5, color="tab:blue", label="pddot x (propagation)")
ax.plot(ts, p_dd[sw, 1], lw=2.5, color="tab:orange", label="pddot z (propagation)")
ax.plot(ts, Jdqd[sw, 0], "--", lw=1.5, color="tab:blue", label="Jdot qdot part, x")
ax.plot(ts, Jdqd[sw, 1], "--", lw=1.5, color="tab:orange", label="Jdot qdot part, z")
ax.plot(ts[::12], plan_dd[sw, 0][::12], "o", ms=4, mfc="none", color="k", label="planned pddot")
ax.plot(ts[::12], plan_dd[sw, 1][::12], "o", ms=4, mfc="none", color="k")
ax.set_xlabel("t [s] (LF swing)"); ax.set_ylabel("foot acceleration [m/s^2]")
ax.set_title("Foot acceleration: pddot = J qddot + Jdot qdot"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[1, 0]
ax.plot(t, np.linalg.norm(v_world, axis=1) * 1000, lw=2, color="tab:purple", label="LF foot speed (world)")
ax.fill_between(t, 0, 1.05 * np.max(np.linalg.norm(v_world, axis=1)) * 1000, where=sw,
                color="tab:orange", alpha=0.12, step="mid", label="LF in the air")
ax.plot(t, gait["body_v"] * 1000, "--", color="gray", label="body speed")
ax.set_xlabel("t [s]"); ax.set_ylabel("speed [mm/s]")
ax.set_title("LF foot speed in the world frame (hip moves with the body)")
ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[1, 1]
ax.plot(t[st], tau_JT[st, 0], ".", ms=2, color="tab:blue", label="hip, J^T F")
ax.plot(t[st], tau_JT[st, 1], ".", ms=2, color="tab:orange", label="knee, J^T F")
ax.plot(t[st][::40], tau_in[st, 0][::40], "o", ms=4, mfc="none", color="k", label="inward force propagation")
ax.plot(t[st][::40], tau_in[st, 1][::40], "o", ms=4, mfc="none", color="k")
ax.set_xlabel("t [s] (LF in stance)"); ax.set_ylabel("torque from the floor force [N*m]")
ax.set_title("Static forces: tau = J^T F (stance, LF leg)"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
plt.tight_layout()
plt.savefig("figures/11_velocity_acceleration.png", dpi=200)

json.dump({"err_velocity": err_v, "err_column_formula": float(err_col), "err_power": float(err_P),
           "FJ_standing": FJ[:2].tolist(),
           "err_FJ_book": float(np.max(np.abs(FJ[:2] - FJ_book))),
           "err_pdot_cycle": float(err_d), "err_pddot_cycle": float(err_dd),
           "max_Jqdd_swing": float(np.max(np.linalg.norm(Jqdd[sw], axis=1))),
           "max_Jdqd_swing": float(np.max(np.linalg.norm(Jdqd[sw], axis=1))),
           "max_foot_speed_stance": float(np.max(np.linalg.norm(v_world[st], axis=1))),
           "max_foot_speed_swing": float(np.max(np.linalg.norm(v_world[sw], axis=1))),
           "err_static_tau": float(err_tau)},
          open("results/11_velocity.json", "w"), indent=2)
plt.show()
