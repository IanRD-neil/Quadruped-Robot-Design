"""
12_dynamics.py  (Chapter 6: dynamics; Lesson 7)
Dynamics of one leg (planar 2R with gravity). Equation of motion of Lesson 7:
    M(q) qddot + C(q, qdot) qdot + g(q) + F(q, qdot) = tau + J^T W_ext
(Craig 3rd ed. (6.59): tau = M qdd + V(q, qdot) + G(q), so C(q, qdot) qdot = V and g(q) = G)
  1. mass properties: mass, COM and inertia tensor of the thigh and the shank,
     parallel-axis shift I_O = I_C + m (|r|^2 I - r r^T) (Craig (6.26)) and frame rotation R I R^T
  2. iterative Newton-Euler (Craig sec. 6.5, (6.46)-(6.53)): outward pass (velocities and accelerations of every link
     and its COM), inward pass (forces and torques). Gravity with the trick vd_0 = -g.
  3. Euler-Lagrange (Lesson 7, Craig sec. 6.9): K = 1/2 qdot^T M(q) qdot with M = sum(m Jv^T Jv + Jw^T I Jw),
     C from the Christoffel symbols of M, g(q) = dU/dq. Numerical, so it does not use the closed form.
  4. check: Newton-Euler = Lagrange = closed form leg_M, leg_C, leg_G of quadruped.py;
     mass matrix as a kinetic-energy metric: eigenvalues and kappa(M) over the walking postures
  5. inverse dynamics along our swing: inertia, Coriolis, gravity, friction and rotor terms
  6. stance with the full dynamics (moving hip + floor wrench J^T W_ext) vs the quasi-static
     model of script 08
  7. forward dynamics (Craig (6.115)) and simulation check (RK4): energy must stay constant without friction
     and go down with friction
  8. Cartesian dynamics (Craig (6.99)): effective mass at the foot M_x = J^-T M J^-1
"""
import os, json
import numpy as np
import matplotlib.pyplot as plt
import quadruped as qp

os.makedirs("figures", exist_ok=True)
os.makedirs("results", exist_ok=True)
d = qp.DESIGNS["v2"]
l1, l2 = d["l1"], d["l2"]
m1, lc1, I1, m2, lc2, I2 = qp.leg_params(d)
Z = np.array([0.0, 0.0, 1.0])
G_VEC = np.array([qp.G, 0.0, 0.0])          # gravity in frame {0}: x0 points down

# ---- 1. mass distribution ----
# link frame {i}: x_i along the link. A thin bar has (almost) no inertia about its own axis,
# so in the link frame the inertia tensor about the COM is diag(~0, I, I).
# For a planar leg only Izz matters, but we write the full tensor like in the book.
IC = [np.diag([1e-9, I1, I1]), np.diag([1e-9, I2, I2])]
PC = [np.array([lc1, 0, 0]), np.array([lc2, 0, 0])]          # COM of link i in frame {i}
MASS = [m1, m2]
print("1) mass distribution (design v2, MG90S knee servo on the thigh, rubber foot on the shank)")
print(f"   thigh: m1 = {m1*1000:.1f} g, COM at lc1 = {lc1*1000:.1f} mm from the hip, Izz_C1 = {I1:.3e} kg m^2")
print(f"   shank: m2 = {m2*1000:.1f} g, COM at lc2 = {lc2*1000:.1f} mm from the knee, Izz_C2 = {I2:.3e} kg m^2")
# parallel-axis shift (Lesson 7): inertia of the thigh about the hip, in frame {1}
r = PC[0]
I_O1 = IC[0] + m1 * ((r @ r) * np.eye(3) - np.outer(r, r))
print(f"   thigh about the hip (parallel axis): Izz_O1 = {I_O1[2, 2]:.3e} kg m^2 "
      f"(= Izz_C1 + m1 lc1^2 = {I1 + m1 * lc1**2:.3e})")
# same tensor expressed in frame {0} at the standing pose: R I R^T (Lesson 7)
R01 = qp.mdh(0, 0, 0, np.deg2rad(30))[:3, :3]
I_O1_in0 = R01 @ I_O1 @ R01.T
print(f"   in frame {{0}} at q1 = 30 deg: R I R^T has Izz = {I_O1_in0[2, 2]:.3e} (rotation about z keeps Izz), "
      f"Ixx = {I_O1_in0[0, 0]:.3e}, Ixy = {I_O1_in0[0, 1]:.3e}")
print("   -> an inertia tensor always needs its reference point AND its frame (Lesson 7).")


def link_frames(q):
    """(R, P) for 0->1, 1->2, 2->F with R = {i}_R_{i+1}, P = {i}_P_{i+1} (DH table)"""
    Ts = [qp.mdh(*row) for row in qp.dh_table(q, l1)] + [qp.Tx(l2)]
    return [(T[:3, :3], T[:3, 3]) for T in Ts]


def newton_euler(q, qd, qdd, vd0=-G_VEC, f_tip=np.zeros(3)):
    """iterative Newton-Euler. vd0 = acceleration of the hip in {0} (-g puts gravity in).
    f_tip = force of the foot ON the floor, written in {F}. returns joint torques (2,)"""
    fr = link_frames(q)
    w, wd, vd = np.zeros(3), np.zeros(3), vd0.copy()
    F, N = [], []
    # outward: i = 0 -> 1 -> 2
    for i in range(2):
        R, P = fr[i]; Ri = R.T
        w_n = Ri @ w + qd[i] * Z
        wd_n = Ri @ wd + np.cross(Ri @ w, qd[i] * Z) + qdd[i] * Z
        vd_n = Ri @ (np.cross(wd, P) + np.cross(w, np.cross(w, P)) + vd)
        w, wd, vd = w_n, wd_n, vd_n
        vdc = np.cross(wd, PC[i]) + np.cross(w, np.cross(w, PC[i])) + vd     # COM acceleration
        F.append(MASS[i] * vdc)                                               # Newton
        N.append(IC[i] @ wd + np.cross(w, IC[i] @ w))                         # Euler
    # inward: link 2 (shank), then link 1 (thigh). The foot frame {F} is the "next frame" of
    # link 2, and the force on it is f_tip (like the force of the hand on the environment in the book)
    f_next, n_next = f_tip.copy(), np.zeros(3)
    tau = np.zeros(2)
    for i in [1, 0]:
        R, P = fr[i + 1]                                       # {i}_R_{i+1}, {i}_P_{i+1}
        f_i = R @ f_next + F[i]
        n_i = N[i] + R @ n_next + np.cross(PC[i], F[i]) + np.cross(P, R @ f_next)
        tau[i] = n_i @ Z
        f_next, n_next = f_i, n_i
    return tau


# ---- 3. Lagrange, numerically from the energies ----
def com_pos(q):
    """COM positions of thigh and shank in frame {0} (x0 down, y0 back), planar"""
    c1, s1, c12, s12 = np.cos(q[0]), np.sin(q[0]), np.cos(q[0] + q[1]), np.sin(q[0] + q[1])
    return [np.array([lc1 * c1, lc1 * s1]),
            np.array([l1 * c1 + lc2 * c12, l1 * s1 + lc2 * s12])]

def num_jac(fun, q, h=1e-6):
    cols = []
    for i in range(2):
        e = np.zeros(2); e[i] = h
        cols.append((fun(q + e) - fun(q - e)) / (2 * h))
    return np.stack(cols, axis=-1)

def M_lagrange(q):
    """kinetic energy K = 1/2 qdot^T M qdot, with M = sum(m Jv^T Jv + Izz Jw^T Jw)"""
    Jw = [np.array([[1.0, 0.0]]), np.array([[1.0, 1.0]])]
    M = np.zeros((2, 2))
    for i in range(2):
        Jv = num_jac(lambda x: com_pos(x)[i], q)
        M += MASS[i] * Jv.T @ Jv + IC[i][2, 2] * Jw[i].T @ Jw[i]
    return M

def V_potential(q):
    """potential energy U(q) = sum m g^T pC. x0 points down, so height = -x0"""
    p = com_pos(q)
    return -qp.G * (MASS[0] * p[0][0] + MASS[1] * p[1][0])

def c_lagrange(q, qd, h=1e-4):
    """c_k = sum_ij Gamma_kij qd_i qd_j, Gamma_kij = 1/2 (dM_kj/dq_i + dM_ki/dq_j - dM_ij/dq_k)"""
    dM = [(M_lagrange(q + h * e) - M_lagrange(q - h * e)) / (2 * h) for e in np.eye(2)]
    c = np.zeros(2)
    for k in range(2):
        for i in range(2):
            for j in range(2):
                c[k] += 0.5 * (dM[i][k, j] + dM[j][k, i] - dM[k][i, j]) * qd[i] * qd[j]
    return c

def g_lagrange(q, h=1e-4):
    return np.array([(V_potential(q + h * e) - V_potential(q - h * e)) / (2 * h) for e in np.eye(2)])


# ---- 4. the three models give the same torque ----
rng = np.random.default_rng(2)
e_ne_cf, e_lag_cf, e_M = 0.0, 0.0, 0.0
for _ in range(300):
    q = np.array([rng.uniform(*qp.Q1_LIM), rng.uniform(*qp.Q2_LIM)])
    qd = rng.normal(0, 8, 2); qdd = rng.normal(0, 200, 2)
    tau_cf = qp.leg_M(q, d) @ qdd + qp.leg_C(q, qd, d) + qp.leg_G(q, d)
    tau_ne = newton_euler(q, qd, qdd)
    tau_lag = M_lagrange(q) @ qdd + c_lagrange(q, qd) + g_lagrange(q)
    e_ne_cf = max(e_ne_cf, np.max(np.abs(tau_ne - tau_cf)))
    e_lag_cf = max(e_lag_cf, np.max(np.abs(tau_lag - tau_cf)))
    e_M = max(e_M, np.max(np.abs(M_lagrange(q) - qp.leg_M(q, d))))
print("\n4) 300 random states (q, qdot, qddot):")
print(f"   Newton-Euler vs closed form (leg_M, leg_C, leg_G): max error = {e_ne_cf:.1e} N*m")
print(f"   Lagrange (numerical) vs closed form:               max error = {e_lag_cf:.1e} N*m")
print(f"   M(q) from the kinetic energy vs leg_M:              max error = {e_M:.1e} kg m^2")
q_t = np.array([0.4, -1.2])
Mt = qp.leg_M(q_t, d)
print(f"   M is symmetric and positive definite, e.g. eigenvalues at q = (0.4, -1.2): "
      f"{np.linalg.eigvalsh(Mt)}")
# mass matrix as a kinetic-energy metric (Lesson 7): eigenvalues and kappa(M) vs knee angle
q2_m = np.deg2rad(np.linspace(-150, -20, 200))
eigM = np.array([np.linalg.eigvalsh(qp.leg_M(np.array([0.5, a]), d)) for a in q2_m])
eigMr = np.array([np.linalg.eigvalsh(qp.leg_M(np.array([0.5, a]), d) + qp.J_ROTOR * np.eye(2)) for a in q2_m])
kap, kap_r = eigM[:, 1] / eigM[:, 0], eigMr[:, 1] / eigMr[:, 0]
print(f"   kappa(M) for q2 in [-150, -20] deg: {kap.min():.1f} .. {kap.max():.1f} (leg only), "
      f"{kap_r.min():.2f} .. {kap_r.max():.2f} (with the servo rotors)")
print("   -> the light leg alone is very anisotropic, the rotor inertia makes M almost round.")

# ---- 5. structure of the swing torque ----
r = qp.analyze("v2")
t = r["t"]; L = r["legs"]["LF"]; gait = r["gait"]
sw = ~L["contact"]; st = L["contact"]
idx = np.where(sw)[0]
B_VISC = 2e-4                              # viscous friction of the gearbox [N*m*s/rad], estimate, Craig (6.110)
parts = {k: np.zeros((len(idx), 2)) for k in ["inertia", "coriolis", "gravity", "rotor"]}
fric = np.zeros((len(idx), 2))
for j, k in enumerate(idx):
    q, qd, qdd = L["q"][k], L["qd"][k], L["qdd"][k]
    parts["inertia"][j] = qp.leg_M(q, d) @ qdd
    parts["coriolis"][j] = qp.leg_C(q, qd, d)
    parts["gravity"][j] = qp.leg_G(q, d)
    parts["rotor"][j] = qp.J_ROTOR * qdd
    fric[j] = B_VISC * qd                  # F(q, qdot) of Lesson 7, not in script 08
tot = sum(parts.values())
print("\n5) LF swing, peak |torque| of every term [N*m]   (hip, knee)")
for k, v in parts.items():
    print(f"   {k:9s}: {np.abs(v).max(0).round(4)}")
print(f"   total    : {np.abs(tot).max(0).round(4)}   (same as script 08: "
      f"{np.abs(L['tau'][sw]).max(0).round(4)})")
print(f"   friction : {np.abs(fric).max(0).round(4)}   (b = {B_VISC:g} N*m*s/rad, estimate, not in script 08)")

# ---- 6. stance with the full dynamics ----
tau_full = np.zeros((len(t), 2))
for k in np.where(st)[0]:
    q, qd, qdd = L["q"][k], L["qd"][k], L["qdd"][k]
    a_body = np.array([0.0, -gait["body_a"][k], 0.0])     # body accelerates forward = -y0
    F_on_floor = -L["F"][k]                                # body directions (x fwd, z up)
    R0F = np.eye(3)
    for R, _ in link_frames(q):
        R0F = R0F @ R
    f_tip = R0F.T @ np.array([-F_on_floor[1], -F_on_floor[0], 0.0])
    tau_full[k] = newton_euler(q, qd, qdd, vd0=-G_VEC + a_body, f_tip=f_tip) + qp.J_ROTOR * qdd
diff_st = np.abs(tau_full[st] - L["tau"][st]).max()
print(f"\n6) stance, full dynamics M qdd + C qd + g = tau + J^T W_ext (Newton-Euler, hip accelerates "
      f"with the body, W_ext = floor force on the foot)")
print(f"   vs quasi-static model of script 08: max difference = {diff_st*1000:.3f} mN*m "
      f"({diff_st / np.abs(L['tau'][st]).max() * 100:.2f} % of the peak stance torque)")
print("   -> the quasi-static stance assumption is OK for our slow crawl.")

# ---- 7. dynamic simulation: leg falls with the servo off (tau = 0) ----
# the leg hangs from a fixed hip (robot held in the air), so this is the double pendulum of the book
def M_servo(q):
    """leg inertia + the servo rotors (they turn with the joints even with the servo off)"""
    return qp.leg_M(q, d) + qp.J_ROTOR * np.eye(2)

def qdd_fd(q, qd, b=0.0):
    """forward dynamics qddot = M^-1 (tau - c - g - b qdot), tau = 0"""
    return np.linalg.solve(M_servo(q), -qp.leg_C(q, qd, d) - qp.leg_G(q, d) - b * qd)

def energy(q, qd):
    return 0.5 * qd @ M_servo(q) @ qd + V_potential(q)

def simulate(b, T=1.0, dt=1e-4):
    x = np.array([np.deg2rad(30), np.deg2rad(-88), 0.0, 0.0])     # standing pose, at rest
    f = lambda x: np.r_[x[2:], qdd_fd(x[:2], x[2:], b)]
    n = int(T / dt)
    X = np.zeros((n, 4)); E = np.zeros(n)
    for k in range(n):
        X[k] = x; E[k] = energy(x[:2], x[2:])
        k1 = f(x); k2 = f(x + dt / 2 * k1); k3 = f(x + dt / 2 * k2); k4 = f(x + dt * k3)
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return np.arange(n) * dt, X, E

ts, X0, E0 = simulate(b=0.0)
_, X1, E1 = simulate(b=B_VISC)
drift = np.max(np.abs(E0 - E0[0]))
U0 = np.array([V_potential(x[:2]) for x in X0]); K0 = E0 - U0
rel_drift = drift / abs(E0[0])           # largest relative drift over the run
print(f"\n7) leg falls from the standing pose (hip fixed, servos off, joint limits ignored), RK4, dt = 0.1 ms")
print(f"   no friction: energy drift over 1 s = {drift:.1e} J  (energy at the start {E0[0]*1000:.2f} mJ), "
      f"max relative drift = {rel_drift:.1e}")
print(f"   with viscous friction b = {B_VISC:g} N*m*s/rad: energy after 1 s = {E1[-1]*1000:.2f} mJ "
      f"(it goes down, as it should)")

# ---- 8. Cartesian dynamics: effective mass at the foot ----
q2s = np.deg2rad(np.linspace(-150, -3, 300))
mx_min, mx_max = [], []
for q2 in q2s:
    q = np.array([np.deg2rad(30), q2])
    J = qp.jacobian(q, l1, l2)
    Jinv = np.linalg.inv(J)
    Mx = Jinv.T @ (qp.leg_M(q, d) + qp.J_ROTOR * np.eye(2)) @ Jinv
    ev = np.linalg.eigvalsh(Mx)
    mx_min.append(ev[0]); mx_max.append(ev[1])
mx_min, mx_max = np.array(mx_min), np.array(mx_max)
k20 = np.argmin(np.abs(q2s - np.deg2rad(-20)))
k88 = np.argmin(np.abs(q2s - np.deg2rad(-88)))
print("\n8) Cartesian dynamics M_x = J^-T (M + J_rotor) J^-1 (effective mass felt at the foot), q1 = 30 deg")
print(f"   q2 = -88 deg: {mx_min[k88]*1000:.0f} .. {mx_max[k88]*1000:.0f} g")
print(f"   q2 = -20 deg: {mx_min[k20]*1000:.0f} .. {mx_max[k20]*1000:.0f} g")
print(f"   q2 =  -3 deg: {mx_min[-1]*1000:.0f} .. {mx_max[-1]*1000:.0f} g  -> blows up at the singularity")
print("   (most of it is the servo rotor inertia J_rotor seen through J^-1)")

# ---------------- figure ----------------
fig, axes = plt.subplots(2, 3, figsize=(18, 10))
tsw = t[idx]
colors = {"inertia": "tab:blue", "coriolis": "tab:green", "gravity": "tab:red", "rotor": "tab:purple"}
labels = {"inertia": "M(q) qddot", "coriolis": "C(q, qdot) qdot (Coriolis + centrifugal)",
          "gravity": "g(q)", "rotor": "rotor inertia J_r qddot"}
for j, name in enumerate(["hip", "knee"]):
    ax = axes[0, j]
    for k, v in parts.items():
        ax.plot(tsw, v[:, j] * 1000, lw=1.8, color=colors[k], label=labels[k])
    ax.plot(tsw, fric[:, j] * 1000, ":", lw=1.8, color="gray", label="friction b qdot (estimate)")
    ax.plot(tsw, tot[:, j] * 1000, "k", lw=2.5, label="total servo torque (script 08)")
    ax.set_xlabel("t [s] (LF swing)"); ax.set_ylabel("torque [mN*m]")
    ax.set_title(f"Inverse dynamics in the swing, {name}"); ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)

ax = axes[0, 2]
for j, (name, c) in enumerate([("hip", "tab:blue"), ("knee", "tab:orange")]):
    ax.plot(t[st], L["tau"][st, j] * 1000, ".", ms=2, color=c, label=f"{name}, quasi-static (script 08)")
    ax.plot(t[st][::40], tau_full[st, j][::40] * 1000, "o", ms=4, mfc="none", color="k",
            label="full Newton-Euler" if j == 0 else None)
ax.set_xlabel("t [s] (LF in stance)"); ax.set_ylabel("torque [mN*m]")
ax.set_title("Stance: full dynamics with J^T W_ext vs quasi-static"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[1, 0]
ax.semilogy(np.rad2deg(q2_m), eigM[:, 0], lw=2, color="tab:blue", label="lambda_min(M), leg only")
ax.semilogy(np.rad2deg(q2_m), eigM[:, 1], lw=2, color="tab:orange", label="lambda_max(M), leg only")
ax.semilogy(np.rad2deg(q2_m), eigMr[:, 0], "--", lw=1.5, color="tab:blue", label="lambda_min, with rotors")
ax.semilogy(np.rad2deg(q2_m), eigMr[:, 1], "--", lw=1.5, color="tab:orange", label="lambda_max, with rotors")
ax.set_xlabel("knee angle q2 [deg] (M does not depend on q1)"); ax.set_ylabel("eigenvalue of M(q) [kg m^2]")
ax2 = ax.twinx()
ax2.plot(np.rad2deg(q2_m), kap, ":", lw=2, color="k", label="kappa(M), leg only")
ax2.set_ylabel("kappa(M) = lambda_max / lambda_min (leg only)")
ax.set_title("Mass matrix as a kinetic-energy metric")
h1, l1_ = ax.get_legend_handles_labels(); h2, l2_ = ax2.get_legend_handles_labels()
ax.legend(h1 + h2, l1_ + l2_, fontsize=7, loc="center right"); ax.grid(True, which="both", alpha=0.3)

ax = axes[1, 1]
ax.plot(ts, K0 * 1000, lw=1.8, label="kinetic K, no friction")
ax.plot(ts, (U0 - U0.min()) * 1000, lw=1.8, label="potential U (shifted), no friction")
ax.plot(ts, (E0 - U0.min()) * 1000, lw=2.8, color="k", label="total E, no friction")
ax.plot(ts, (E1 - U0.min()) * 1000, "--", lw=2, color="crimson", label="total E, viscous friction")
ax.set_xlabel("t [s]"); ax.set_ylabel("energy [mJ]")
ax.set_title("Simulation check: leg falls with the servos off"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

ax = axes[1, 2]
ax.semilogy(np.rad2deg(q2s), mx_min * 1000, lw=2, label="smallest effective mass")
ax.semilogy(np.rad2deg(q2s), mx_max * 1000, lw=2, label="largest effective mass")
ax.axvspan(-20, 0, color="crimson", alpha=0.12, label="not allowed (R2: |q2| >= 20 deg)")
ax.set_xlabel("knee angle q2 [deg] (q1 = 30 deg)"); ax.set_ylabel("effective mass at the foot [g]")
ax.set_title("Cartesian dynamics: M_x = J^-T M J^-1"); ax.grid(True, which="both", alpha=0.3)
ax.legend(fontsize=8)
plt.tight_layout()
plt.savefig("figures/12_dynamics.png", dpi=200)

json.dump({"m1": m1, "lc1": lc1, "I1": I1, "m2": m2, "lc2": lc2, "I2": I2,
           "err_NE_vs_closed_form": e_ne_cf, "err_Lagrange_vs_closed_form": e_lag_cf,
           "swing_peak": {k: np.abs(v).max(0).tolist() for k, v in parts.items()},
           "swing_total_peak": np.abs(tot).max(0).tolist(),
           "stance_full_vs_quasistatic_Nm": float(diff_st),
           "energy_drift_J": float(drift), "energy_start_J": float(E0[0]), "energy_rel_drift": float(rel_drift),
           "kappa_M_leg": [float(kap.min()), float(kap.max())], "kappa_M_rotor": [float(kap_r.min()), float(kap_r.max())],
           "swing_friction_peak": np.abs(fric).max(0).tolist(),
           "Mx_q2_88_g": [float(mx_min[k88] * 1000), float(mx_max[k88] * 1000)],
           "Mx_q2_20_g": [float(mx_min[k20] * 1000), float(mx_max[k20] * 1000)]},
          open("results/12_dynamics.json", "w"), indent=2)
plt.show()
