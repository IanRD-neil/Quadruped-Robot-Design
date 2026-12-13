"""
10_verification_matrix.py  (Lesson 10)
Every requirement must close with evidence: requirement -> method -> metric -> result -> status.
We compare the first guess (v1) with the final design (v2) and write the redesign actions.
Run scripts 02, 06, 08 and 09 first (or 00_run_all.py), they write the results/*.json files.
"""
import os, json
import numpy as np
import matplotlib.pyplot as plt
import quadruped as qp

os.makedirs("figures", exist_ok=True)
J = {k: json.load(open(f"results/{f}.json")) for k, f in
     [("design", "02_design"), ("gait", "06_gait"), ("torque", "08_torque"), ("ctrl", "09_control")]}

# (id, requirement, method, unit, threshold, direction, value v1, value v2, fix category, redesign action)
rows = [
    ("R1", "Foot reaches the whole region (stride 70 mm, height 100+-10 mm, lift 25 mm)", "IK over region, script 02",
     "%", 100.0, ">=", J["design"]["v1"]["coverage"], J["design"]["v2"]["coverage"],
     "geometry", "longer legs chosen by the design study: l1 = 85 mm, l2 = 50 mm"),
    ("R2", "Knee never close to straight (|q2| >= 20 deg)", "min |sin q2| over region, script 02",
     "-", float(np.sin(qp.Q2_MARGIN)), ">=", J["design"]["v1"]["sin_min"], J["design"]["v2"]["sin_min"],
     "geometry", "same new legs: the region is reached with the knee bent"),
    ("R3", "Carries 50 g payload, still OK with +50 % (75 g)", "torque ratio with 75 g, script 08",
     "-", 1.0, "<=", J["torque"]["v1"]["torque_ratio_payload150"], J["torque"]["v2"]["torque_ratio_payload150"],
     "-", "-"),
    ("R4", "Walking speed >= 3.33 cm/s (1 m in 30 s)", "gait timing, script 06",
     "cm/s", 100 * qp.SPEED_REQ, ">=", 100 * J["gait"]["v1"]["speed"], 100 * J["gait"]["v2"]["speed"],
     "-", "-"),
    ("R5", "Servo torque <= 50 % stall and speed <= 70 % no-load", "statics + dynamics, script 08",
     "-", 1.0, "<=", max(J["torque"]["v1"]["torque_ratio"], J["torque"]["v1"]["speed_ratio"]),
     max(J["torque"]["v2"]["torque_ratio"], J["torque"]["v2"]["speed_ratio"]),
     "timing + actuation", "swing 0.20 s -> 0.30 s, SG90 (4.8 V) -> MG90S (6 V)"),
    ("R6", "Static stability margin >= 5 mm", "COM vs support triangle, script 06",
     "mm", 1000 * qp.MARGIN_REQ, ">=", 1000 * J["gait"]["v1"]["margin_min"], 1000 * J["gait"]["v2"]["margin_min"],
     "timing + geometry", "discontinuous crawl, wider stance (65 -> 90 mm), sensor mounted at the front"),
    ("R7", "Body height error in stance <= 2 mm (payload +50 %)", "servo model, script 09",
     "mm", 1000 * qp.SAG_REQ, "<=", J["ctrl"]["v1: plain servo"]["body_height_error_mm"],
     J["ctrl"]["v2 with comp., payload +50 %"]["body_height_error_mm"],
     "control", "add the load torque (J^T F) to the servo command as an angle offset"),
    ("R8", "Swing foot tracking error <= 5 mm", "servo simulation, script 09",
     "mm", 5.0, "<=", J["ctrl"]["v1: plain servo"]["swing_error_mm"], J["ctrl"]["v2 with compensation"]["swing_error_mm"],
     "control", "feedforward of the leg dynamics (computed-torque idea) as an angle offset"),
]

def passes(val, thr, direction):
    return val >= thr - 1e-9 if direction == ">=" else val <= thr + 1e-9

def score(val, thr, direction):
    """>= 1 means pass (like the Lesson 10 script)"""
    if direction == ">=":
        return val / thr
    return thr / max(val, 1e-9)

lines = ["| Req. | Requirement | Method | Threshold | v1 result | v1 | v2 result | v2 | Fix type | Redesign action (v1 -> v2) |",
         "|---|---|---|---|---|---|---|---|---|---|"]
print(f"{'':4s} {'threshold':>12s} {'v1':>10s} {'':7s} {'v2':>10s}")
S = np.zeros((len(rows), 2))
for i, (rid, req, method, unit, thr, dr, v1, v2, fix, action) in enumerate(rows):
    p1, p2 = passes(v1, thr, dr), passes(v2, thr, dr)
    S[i] = score(v1, thr, dr), score(v2, thr, dr)
    st1, st2 = ("PASS" if p1 else "REVISE"), ("PASS" if p2 else "REVISE")
    fmt = {"-": (lambda v: f"{v:.3f}"), "%": (lambda v: f"{v:.1f}")}.get(unit, lambda v: f"{v:.2f}")
    print(f"{rid:4s} {dr} {fmt(thr):>8s} {unit:4s} {fmt(v1):>8s} {st1:7s} {fmt(v2):>8s} {st2}")
    lines.append(f"| {rid} | {req} | {method} | {dr} {fmt(thr)} {unit} | {fmt(v1)} | {st1} | {fmt(v2)} | {st2} | "
                 f"{fix if not p1 else '-'} | {action if not p1 else '-'} |")
open("results/verification_matrix.md", "w").write("\n".join(lines) + "\n")
print("\nmarkdown table saved in results/verification_matrix.md")
n1, n2 = int((S[:, 0] >= 1 - 1e-9).sum()), int((S[:, 1] >= 1 - 1e-9).sum())
print(f"v1 passes {n1}/8 requirements, v2 passes {n2}/8")

# ---------------- figure ----------------
fig, axes = plt.subplots(1, 2, figsize=(14, 5.5), sharey=True)
y = np.arange(len(rows))
labels = [f"{r[0]}  {r[1][:38]}{'...' if len(r[1]) > 38 else ''}" for r in rows]
for ax, k, name in [(axes[0], 0, "v1 first guess"), (axes[1], 1, "v2 final design")]:
    s = np.clip(S[:, k], -0.5, 3.0)
    ok = S[:, k] >= 1 - 1e-9
    ax.barh(y, s, color=np.where(ok, "#2ca25f", "#de2d26"), alpha=0.85)
    ax.axvline(1, color="k", lw=1.5)
    for i in range(len(rows)):
        ax.text(3.08, i, "PASS" if ok[i] else "REVISE", va="center", fontsize=9, weight="bold",
                color="#1a7a43" if ok[i] else "#b01c1c")
    ax.set_xlim(-0.5, 3.7)
    ax.set_title(f"{name}: {int(ok.sum())}/8 pass")
    ax.set_xlabel("normalized metric (>= 1 means the requirement is met, capped at 3)")
    ax.grid(True, axis="x", alpha=0.3)
axes[0].set_yticks(y); axes[0].set_yticklabels(labels, fontsize=8)
axes[0].invert_yaxis()
fig.suptitle("Verification matrix: requirement -> metric -> decision")
plt.tight_layout()
plt.savefig("figures/10_verification_matrix.png", dpi=200)
plt.show()
