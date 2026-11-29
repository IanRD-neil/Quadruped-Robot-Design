"""
quadruped.py
Model of our 4-legged walking robot. Every leg has 2 joints (hip pitch q1, knee pitch q2)
moved by hobby servos, so each leg is the planar 2R robot from the homeworks.
All numbered scripts import this file, so they all use the same numbers.

Units: m, kg, s, rad, N, N*m
"""
import numpy as np

G = 9.81
LEGS = ["LF", "RF", "LH", "RH"]          # left/right, front/hind

# ------------------------------------------------------------------
# 1. Body and task numbers (fixed by the task)
# ------------------------------------------------------------------
# body length/width and stride are design variables -> they are in DESIGNS below
def hips(d):
    """hip positions (x, y) in the body frame for one design"""
    return {"LF": (+d["HX"], +d["FY"]), "RF": (+d["HX"], -d["FY"]),
            "LH": (-d["HX"], +d["FY"]), "RH": (-d["HX"], -d["FY"])}

BODY_H = 0.100      # nominal hip height above the floor
STEP_H = 0.025      # step height (to step over a 15 mm cable or edge)
OBSTACLE = 0.015

# required foot region relative to the hip (x forward, z up), requirement R1:
# strides up to 70 mm (+-35 mm) + 10 mm margin, body height 100 +-10 mm, plus the step height
REGION_X = (-0.045, 0.045)
REGION_Z = (-0.110, -0.065)

M_PAYLOAD = 0.050   # payload on top of the body (e.g. ultrasonic sensor or ESP32-CAM), R3
M_CORE = 0.160      # 3D printed body (~80 g) + ESP32 + PCA9685 + 2S 500 mAh LiPo + regulator + wires
SPEED_REQ = 1.0 / 30.0   # walk 1 m in 30 s (R4)
MARGIN_REQ = 0.005       # static stability margin >= 5 mm (R6)
SAG_REQ = 0.002          # body height error in stance <= 2 mm (R7)
CLEAR_REQ = 0.020        # swing foot must lift >= 20 mm (15 mm obstacle + 5 mm) (R8)

# ------------------------------------------------------------------
# 2. Leg constants
# ------------------------------------------------------------------
Q1_LIM = (np.deg2rad(-60), np.deg2rad(120))   # hip servo range (180 deg, mounted with offset)
Q2_LIM = (np.deg2rad(-150), np.deg2rad(0))    # knee can not bend the other way
Q2_MARGIN = np.deg2rad(20)                     # knee always bent >= 20 deg (singularity margin, R2)
KNEE = -1                                      # IK branch q2 < 0: knee points backward on all legs
MIN_LINK = 0.040                               # a link must be >= 40 mm to fit the servo and horn

RHO_THIGH = 0.12    # PLA thigh, mass per length [kg/m]
RHO_SHANK = 0.08    # PLA shank [kg/m]
M_FOOT = 0.003      # rubber foot pad

# hobby servos (typical datasheet values, check with the real part)
#   tau_stall [N*m], w0 = no-load speed [rad/s]
SERVOS = {
    "SG90":  dict(mass=0.009, volt=4.8, tau_stall=1.8 * 0.0981, w0=(np.pi / 3) / 0.10, gears="plastic"),
    "MG90S": dict(mass=0.0134, volt=6.0, tau_stall=2.2 * 0.0981, w0=(np.pi / 3) / 0.08, gears="metal"),
}
TORQUE_USE = 0.50   # rule of thumb for hobby servos: use at most 50 % of stall torque
SPEED_USE = 0.70    # and at most 70 % of the no-load speed
E_BAND = np.deg2rad(10)   # servo gives full torque at 10 deg position error (proportional band)
J_ROTOR = 1e-4      # reflected motor inertia at the servo output, estimated: 12 mm motor
                    # rotor ~6e-9 kg m^2 times gear ratio^2 (~120^2)  [kg m^2]

# ------------------------------------------------------------------
# 3. Design versions (design variables x_d)
#    v1 = first guess, v2 = final design after the verification loop
# ------------------------------------------------------------------
DESIGNS = {
    "v1": dict(l1=0.055, l2=0.055, servo="SG90", HX=0.080, FY=0.065, S=0.060,
               gait="continuous", T=0.80, beta=0.75, compensation=False),
    "v2": dict(l1=0.085, l2=0.050, servo="MG90S", HX=0.080, FY=0.090, S=0.070,
               gait="discontinuous", T_shift=0.25, T_swing=0.30, x_body=0.0125, compensation=True),
}


# ------------------------------------------------------------------
# 4. Elementary transforms and modified DH (Lessons 2-4)
# ------------------------------------------------------------------
def Rx(a):
    c, s = np.cos(a), np.sin(a)
    T = np.eye(4); T[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]]; return T

def Ry(a):
    c, s = np.cos(a), np.sin(a)
    T = np.eye(4); T[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]; return T

def Rz(t):
    c, s = np.cos(t), np.sin(t)
    T = np.eye(4); T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]; return T

def Trans(x, y, z):
    T = np.eye(4); T[:3, 3] = [x, y, z]; return T

def Tx(a):
    return Trans(a, 0, 0)

def mdh(a_prev, alpha_prev, d_i, theta_i):
    """Modified DH block (Craig): Rx(alpha) Tx(a) Rz(theta) Tz(d)"""
    return Rx(alpha_prev) @ Tx(a_prev) @ Rz(theta_i) @ Trans(0, 0, d_i)

# leg base frame {0} at the hip: x0 points down, y0 points backward, z0 = hip axis (body y)
R_B0 = np.array([[0, -1, 0],
                 [0, 0, 1],
                 [-1, 0, 0]], dtype=float)

def T_B0(leg, d):
    """pose of the leg base frame {0} of one leg in the body frame {B}"""
    hx, hy = hips(d)[leg]
    T = np.eye(4); T[:3, :3] = R_B0; T[:3, 3] = [hx, hy, 0.0]
    return T

def dh_table(q, l1):
    """rows (a_{i-1}, alpha_{i-1}, d_i, theta_i) of one leg, tool = Tx(l2) to the foot"""
    return [(0.0, 0.0, 0.0, q[0]),
            (l1, 0.0, 0.0, q[1])]


# ------------------------------------------------------------------
# 5. Leg kinematics (written relative to the hip, in body directions x fwd, z up)
# ------------------------------------------------------------------
def fk_chain(q, d, leg="LF"):
    """foot pose in {B}: B_T_0 * 0_T_1 * 1_T_2 * Tx(l2)"""
    T = T_B0(leg, d)
    for row in dh_table(q, d["l1"]):
        T = T @ mdh(*row)
    return T @ Tx(d["l2"])

def foot_rel(q1, q2, l1, l2):
    """foot position relative to the hip: x (forward), z (up). Works with arrays."""
    x = -(l1 * np.sin(q1) + l2 * np.sin(q1 + q2))
    z = -(l1 * np.cos(q1) + l2 * np.cos(q1 + q2))
    return x, z

def knee_rel(q1, l1):
    return -l1 * np.sin(q1), -l1 * np.cos(q1)

def ik_leg(x, z, l1, l2, branch=KNEE):
    """analytical IK of the leg (planar 2R in frame {0}: x0 = -z, y0 = -x)."""
    x0, y0 = -z, -x
    c2 = (x0**2 + y0**2 - l1**2 - l2**2) / (2 * l1 * l2)
    ok = np.abs(c2) <= 1.0
    c2 = np.clip(c2, -1.0, 1.0)
    s2 = branch * np.sqrt(1 - c2**2)
    q2 = np.arctan2(s2, c2)
    q1 = np.arctan2(y0, x0) - np.arctan2(l2 * s2, l1 + l2 * c2)
    return q1, q2, ok

def joint_ok(q1, q2, use_margin=True):
    ok = (q1 >= Q1_LIM[0]) & (q1 <= Q1_LIM[1]) & (q2 >= Q2_LIM[0]) & (q2 <= Q2_LIM[1])
    if use_margin:
        ok = ok & (np.abs(q2) >= Q2_MARGIN)
    return ok

def jacobian(q, l1, l2):
    """J = d(x, z)/d(q1, q2) of the foot, relative to the hip. det J = -l1 l2 sin(q2)"""
    q1, q2 = q
    s1, c1, s12, c12 = np.sin(q1), np.cos(q1), np.sin(q1 + q2), np.cos(q1 + q2)
    return np.array([[-(l1 * c1 + l2 * c12), -l2 * c12],
                     [l1 * s1 + l2 * s12, l2 * s12]])

def region_grid(step=0.005):
    xs = np.arange(REGION_X[0], REGION_X[1] + 1e-9, step)
    zs = np.arange(REGION_Z[0], REGION_Z[1] + 1e-9, step)
    return np.meshgrid(xs, zs)


# ------------------------------------------------------------------
# 6. Mass properties (Lesson 7)
# ------------------------------------------------------------------
def leg_params(d):
    """masses and COM distances of thigh (+ knee servo at the knee) and shank (+ foot pad)"""
    l1, l2 = d["l1"], d["l2"]
    ms = SERVOS[d["servo"]]["mass"]
    m_th = RHO_THIGH * l1 + ms
    lc1 = (RHO_THIGH * l1 * l1 / 2 + ms * l1) / m_th
    I1 = RHO_THIGH * l1 * l1**2 / 12 + RHO_THIGH * l1 * (l1 / 2 - lc1)**2 + ms * (l1 - lc1)**2
    m_sh = RHO_SHANK * l2 + M_FOOT
    lc2 = (RHO_SHANK * l2 * l2 / 2 + M_FOOT * l2) / m_sh
    I2 = RHO_SHANK * l2 * l2**2 / 12 + RHO_SHANK * l2 * (l2 / 2 - lc2)**2 + M_FOOT * (l2 - lc2)**2
    return m_th, lc1, I1, m_sh, lc2, I2

def mass_body(d, m_pay=None):
    """everything that does not move with the legs: core, payload and the 4 hip servos"""
    m_pay = M_PAYLOAD if m_pay is None else m_pay
    return M_CORE + m_pay + 4 * SERVOS[d["servo"]]["mass"]

def mass_total(d, m_pay=None):
    m_th, _, _, m_sh, _, _ = leg_params(d)
    return mass_body(d, m_pay) + 4 * (m_th + m_sh)

def com(d, qs, m_pay=None):
    """center of mass in {B} as a weighted average (Lesson 7). qs = {leg: (q1, q2)}"""
    m_th, lc1, _, m_sh, lc2, _ = leg_params(d)
    l1 = d["l1"]
    m_sum = mass_body(d, m_pay)
    num = m_sum * np.array([d.get("x_body", 0.0), 0.0, 0.0])   # body parts COM (battery position sets x)
    H = hips(d)
    for leg in LEGS:
        q1, q2 = qs[leg]
        hx, hy = H[leg]
        c_th = np.array([hx - lc1 * np.sin(q1), hy, -lc1 * np.cos(q1)])
        c_sh = np.array([hx - l1 * np.sin(q1) - lc2 * np.sin(q1 + q2), hy,
                         -l1 * np.cos(q1) - lc2 * np.cos(q1 + q2)])
        num += m_th * c_th + m_sh * c_sh
        m_sum += m_th + m_sh
    return num / m_sum


# ------------------------------------------------------------------
# 7. Leg dynamics in the vertical plane, with gravity (Lesson 7)
# ------------------------------------------------------------------
def leg_M(q, d):
    m1, lc1, I1, m2, lc2, I2 = leg_params(d)
    l1 = d["l1"]
    c2 = np.cos(q[1])
    M11 = I1 + m1 * lc1**2 + I2 + m2 * (l1**2 + lc2**2 + 2 * l1 * lc2 * c2)
    M12 = I2 + m2 * (lc2**2 + l1 * lc2 * c2)
    M22 = I2 + m2 * lc2**2
    return np.array([[M11, M12], [M12, M22]])

def leg_C(q, qd, d):
    _, _, _, m2, lc2, _ = leg_params(d)
    h = m2 * d["l1"] * lc2 * np.sin(q[1])
    return np.array([-h * (2 * qd[0] * qd[1] + qd[1]**2), h * qd[0]**2])

def leg_G(q, d):
    """gravity torque. In frame {0} gravity points along +x0 (down), so q = 0 is hanging."""
    m1, lc1, _, m2, lc2, _ = leg_params(d)
    l1 = d["l1"]
    s1, s12 = np.sin(q[0]), np.sin(q[0] + q[1])
    return G * np.array([m1 * lc1 * s1 + m2 * (l1 * s1 + lc2 * s12), m2 * lc2 * s12])


# ------------------------------------------------------------------
# 8. Gait (Lesson 8): foot path relative to the hip for every leg
# ------------------------------------------------------------------
def quintic_s(s):
    """s in [0,1] -> (h, h', h'') of the quintic 10s^3 - 15s^4 + 6s^5"""
    return (10 * s**3 - 15 * s**4 + 6 * s**5, 30 * s**2 - 60 * s**3 + 30 * s**4,
            60 * s - 180 * s**2 + 120 * s**3)

def bump_s(s):
    """lift profile 64 s^3 (1-s)^3: 0 at both ends, 1 in the middle, zero slope at the ends"""
    return (64 * s**3 * (1 - s)**3, 192 * s**2 * (1 - s)**2 * (1 - 2 * s),
            384 * s * (1 - s) * (1 - 5 * s + 5 * s**2))

def swing(s, T, S):
    """foot moves from -S/2 to +S/2 and lifts STEP_H. returns x, xd, xdd, z, zd, zdd"""
    h, h1, h2 = quintic_s(s)
    b, b1, b2 = bump_s(s)
    return (-S / 2 + S * h, S * h1 / T, S * h2 / T**2,
            -BODY_H + STEP_H * b, STEP_H * b1 / T, STEP_H * b2 / T**2)

def gait(design, dt=1e-3):
    """returns t, body x / v / a, and per leg: x, z, xd, zd, xdd, zdd, contact.
    continuous crawl (v1): body moves at constant speed, one leg in the air at a time.
    discontinuous crawl (v2): body only moves when all 4 feet are on the ground."""
    d = DESIGNS[design]
    STRIDE = d["S"]
    out = {}
    if d["gait"] == "continuous":
        T, beta = d["T"], d["beta"]
        t = np.arange(0, T, dt)
        v = STRIDE / (beta * T)
        out["body_x"], out["body_v"], out["body_a"] = v * t, v * np.ones_like(t), np.zeros_like(t)
        phase0 = {"LH": 0.0, "LF": 0.25, "RH": 0.5, "RF": 0.75}   # lift order of the crawl
        for leg in LEGS:
            ph = ((t / T) - phase0[leg]) % 1.0
            sw = ph < (1 - beta)
            s_sw = np.clip(ph / (1 - beta), 0, 1)
            x, xd, xdd, z, zd, zdd = swing(s_sw, (1 - beta) * T, STRIDE)
            s_st = np.clip((ph - (1 - beta)) / beta, 0, 1)
            x = np.where(sw, x, STRIDE / 2 - STRIDE * s_st)
            xd = np.where(sw, xd, -v); xdd = np.where(sw, xdd, 0.0)
            z = np.where(sw, z, -BODY_H); zd = np.where(sw, zd, 0.0); zdd = np.where(sw, zdd, 0.0)
            out[leg] = dict(x=x, z=z, xd=xd, zd=zd, xdd=xdd, zdd=zdd, contact=~sw)
    else:
        Ts, Tw = d["T_shift"], d["T_swing"]
        fr = d.get("shifts", [0.5, 0.0, 0.5, 0.0])      # body shift (fraction of S) before each swing
        order = d.get("order", ["LH", "LF", "RH", "RF"])
        seq = []
        for f, leg in zip(fr, order):
            if abs(f) > 0:
                seq.append(("shift", Ts * abs(f) / 0.5, f * STRIDE))
            seq.append((leg, Tw, 0.0))
        # foot positions at the start of the cycle, so that each foot is at -S/2 just before
        # its swing (the shifts of one cycle add up to one stride S)
        pos = {}
        for i, leg in enumerate(order):
            pos[leg] = -STRIDE / 2 + sum(fr[j] for j in range(i + 1)) * STRIDE
        ts, bx, bv, ba = [], [], [], []
        legs = {leg: {k: [] for k in ["x", "z", "xd", "zd", "xdd", "zdd", "contact"]} for leg in LEGS}
        t0, body = 0.0, 0.0
        for name, Tseg, dx in seq:
            tt = np.arange(0, Tseg, dt)
            s = tt / Tseg
            h, h1, h2 = quintic_s(s)
            if name == "shift":
                bx.append(body + dx * h); bv.append(dx * h1 / Tseg); ba.append(dx * h2 / Tseg**2)
            else:
                bx.append(body * np.ones_like(tt)); bv.append(0 * tt); ba.append(0 * tt)
            for leg in LEGS:
                L = legs[leg]
                if name == "shift":
                    L["x"].append(pos[leg] - dx * h); L["xd"].append(-dx * h1 / Tseg)
                    L["xdd"].append(-dx * h2 / Tseg**2)
                    for k, val in [("z", -BODY_H), ("zd", 0.0), ("zdd", 0.0)]:
                        L[k].append(val * np.ones_like(tt))
                    L["contact"].append(np.ones_like(tt, dtype=bool))
                elif name == leg:
                    x, xd, xdd, z, zd, zdd = swing(s, Tseg, STRIDE)
                    for k, val in zip(["x", "xd", "xdd", "z", "zd", "zdd"], [x, xd, xdd, z, zd, zdd]):
                        L[k].append(val)
                    L["contact"].append(np.zeros_like(tt, dtype=bool))
                else:
                    L["x"].append(pos[leg] * np.ones_like(tt))
                    for k, val in [("xd", 0.0), ("xdd", 0.0), ("z", -BODY_H), ("zd", 0.0), ("zdd", 0.0)]:
                        L[k].append(val * np.ones_like(tt))
                    L["contact"].append(np.ones_like(tt, dtype=bool))
            if name == "shift":
                body += dx
                for leg in LEGS:
                    pos[leg] -= dx
            else:
                pos[name] = STRIDE / 2
            ts.append(t0 + tt); t0 += Tseg
        t = np.concatenate(ts)
        out["body_x"], out["body_v"], out["body_a"] = map(np.concatenate, (bx, bv, ba))
        for leg in LEGS:
            out[leg] = {k: np.concatenate(v) for k, v in legs[leg].items()}
    out["t"] = t
    out["T"] = t[-1] + dt
    out["speed"] = STRIDE / out["T"]
    return out


# ------------------------------------------------------------------
# 9. Support polygon, stability margin and foot forces (Lesson 7 statics)
# ------------------------------------------------------------------
def stability_margin(feet_xy, p):
    """smallest distance from point p to the edges of the support polygon (negative = outside)"""
    c = feet_xy.mean(0)
    P = feet_xy[np.argsort(np.arctan2(feet_xy[:, 1] - c[1], feet_xy[:, 0] - c[0]))]
    m = []
    for i in range(len(P)):
        a, b = P[i], P[(i + 1) % len(P)]
        e = b - a
        n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        m.append((p - a) @ n)
    return min(m)

def foot_forces(feet_xy, c, m, ax):
    """vertical ground forces from Newton-Euler of the whole robot (feet on the floor, z = 0):
    sum f = m g,  sum f x = m g xc - m ax hc,  sum f y = m g yc.
    3 feet: exact. 4 feet: minimum-norm solution (statically indeterminate)."""
    A = np.vstack([np.ones(len(feet_xy)), feet_xy[:, 0], feet_xy[:, 1]])
    b = np.array([m * G, m * G * c[0] - m * ax * c[2], m * G * c[1]])
    return A.T @ np.linalg.solve(A @ A.T, b)

def joint_rates(q1, q2, f, l1, l2):
    """qdot = J^-1 pdot  and  qddot = J^-1 (pddot - Jdot qdot)  (Lessons 6 and 8)"""
    n = len(q1)
    qd = np.zeros((n, 2)); qdd = np.zeros((n, 2))
    for k in range(n):
        q = (q1[k], q2[k])
        J = jacobian(q, l1, l2)
        qd[k] = np.linalg.solve(J, [f["xd"][k], f["zd"][k]])
        w1, w12 = qd[k, 0], qd[k, 0] + qd[k, 1]
        s1, c1, s12, c12 = np.sin(q[0]), np.cos(q[0]), np.sin(q[0] + q[1]), np.cos(q[0] + q[1])
        Jd = np.array([[l1 * s1 * w1 + l2 * s12 * w12, l2 * s12 * w12],
                       [l1 * c1 * w1 + l2 * c12 * w12, l2 * c12 * w12]])
        qdd[k] = np.linalg.solve(J, np.array([f["xdd"][k], f["zdd"][k]]) - Jd @ qd[k])
    return qd, qdd

def analyze(design, m_pay=None, dt=1e-3):
    """runs the full cycle: IK, COM, stability, foot forces and joint torques of every leg"""
    d = DESIGNS[design]
    l1, l2 = d["l1"], d["l2"]
    g = gait(design, dt)
    H = hips(d)
    t = g["t"]; n = len(t)
    m = mass_total(d, m_pay)
    res = {"t": t, "gait": g, "m": m}
    Q = {}
    for leg in LEGS:
        q1, q2, ok = ik_leg(g[leg]["x"], g[leg]["z"], l1, l2)
        qd, qdd = joint_rates(q1, q2, g[leg], l1, l2)
        Q[leg] = dict(q=np.c_[q1, q2], qd=qd, qdd=qdd, reach=ok,
                      contact=g[leg]["contact"], tau=np.zeros((n, 2)), F=np.zeros((n, 2)))
    margin = np.zeros(n); C = np.zeros((n, 3))
    for k in range(n):
        qs = {leg: Q[leg]["q"][k] for leg in LEGS}
        c_B = com(d, qs, m_pay)
        c_W = np.array([g["body_x"][k] + c_B[0], c_B[1], BODY_H + c_B[2]])
        C[k] = c_W
        st = [leg for leg in LEGS if Q[leg]["contact"][k]]
        feet = np.array([[g["body_x"][k] + H[leg][0] + g[leg]["x"][k], H[leg][1]] for leg in st])
        margin[k] = stability_margin(feet, c_W[:2])
        fz = foot_forces(feet, c_W, m, g["body_a"][k])
        fx = m * g["body_a"][k] / len(st)        # horizontal force shared by the stance feet
        for i, leg in enumerate(st):
            Q[leg]["F"][k] = [fx, fz[i]]
    for leg in LEGS:
        L = Q[leg]
        for k in range(n):
            q, qd, qdd = L["q"][k], L["qd"][k], L["qdd"][k]
            if L["contact"][k]:
                # stance: tau = -J^T F_ground + own gravity (statics, Lesson 7)
                L["tau"][k] = -jacobian(q, l1, l2).T @ L["F"][k] + leg_G(q, d) + J_ROTOR * qdd
            else:
                # swing: inverse dynamics of the free leg (Lesson 7) + servo rotor inertia
                L["tau"][k] = (leg_M(q, d) + J_ROTOR * np.eye(2)) @ qdd + leg_C(q, qd, d) + leg_G(q, d)
    res["legs"] = Q; res["margin"] = margin; res["com"] = C
    return res

def servo_check(res, design):
    """worst ratios over all legs, must be <= 1 (R5)"""
    sv = SERVOS[DESIGNS[design]["servo"]]
    tau = max(np.max(np.abs(res["legs"][leg]["tau"])) for leg in LEGS)
    w = max(np.max(np.abs(res["legs"][leg]["qd"])) for leg in LEGS)
    return dict(tau_max=tau, w_max=w,
                torque_ratio=tau / (TORQUE_USE * sv["tau_stall"]),
                speed_ratio=w / (SPEED_USE * sv["w0"]))
