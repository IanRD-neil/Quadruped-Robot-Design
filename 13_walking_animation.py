"""
13_walking_animation.py  (puts everything together)
Animation of the final design (v2) walking. It uses the same models as the other scripts:
the gait (script 06), the inverse kinematics of every leg (script 04), the forward kinematics
to draw the legs (script 03) and the center of mass and stability margin (scripts 01 and 06).

    python 13_walking_animation.py          -> figures/13_walking.gif  (small, for the README)
    python 13_walking_animation.py --hq     -> also figures/13_walking.mp4 (1920x1080, needs ffmpeg)

Colors: orange leg = in the air (swing), blue legs = on the floor (stance),
green polygon = support polygon, red star = center of mass (COM).
"""
import os, sys
import numpy as np
import matplotlib
if "--hq" in sys.argv or not os.environ.get("DISPLAY"):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter, FFMpegWriter
from matplotlib.patches import Polygon, Rectangle
import quadruped as qp

os.makedirs("figures", exist_ok=True)
HQ = "--hq" in sys.argv

d = qp.DESIGNS["v2"]
l1, l2 = d["l1"], d["l2"]
H = qp.hips(d)
r = qp.analyze("v2", dt=1e-3)
g = r["gait"]
T = g["T"]
t_cyc = r["t"]
print(f"v2: cycle {T:.2f} s, speed {g['speed']*100:.2f} cm/s, min margin {r['margin'].min()*1000:.1f} mm")

N_CYC = 2           # two gait cycles
SLOW = 0.25         # slow motion: 0.25 = 4 times slower than real time


def state(t):
    """robot state at time t (several cycles: the body keeps moving forward one stride per cycle)"""
    n, tc = divmod(t, T)
    k = min(int(round(tc / 1e-3)), len(t_cyc) - 1)
    bx = g["body_x"][k] + n * d["S"]
    legs = {}
    for leg in qp.LEGS:
        q1, q2 = r["legs"][leg]["q"][k]
        hx, hy = H[leg]
        kx, kz = qp.knee_rel(q1, l1)
        fx, fz = qp.foot_rel(q1, q2, l1, l2)
        hip = np.array([bx + hx, qp.BODY_H])
        legs[leg] = dict(hip=hip, knee=hip + [kx, kz], foot=hip + [fx, fz], y=hy,
                         contact=bool(r["legs"][leg]["contact"][k]))
    com = r["com"][k] + np.array([n * d["S"], 0, 0])
    return bx, legs, com, r["margin"][k], k


def frames(fps):
    return np.arange(0, N_CYC * T, SLOW / fps)


def build(dpi_scale=1.0):
    fig = plt.figure(figsize=(16, 9))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1], height_ratios=[1, 1.1], hspace=0.35, wspace=0.18)
    ax_side = fig.add_subplot(gs[0, 0]); ax_top = fig.add_subplot(gs[1, 0]); ax_m = fig.add_subplot(gs[:, 1])
    fig.suptitle("Quadruped walking robot, final design v2: discontinuous crawl (slow motion x4)", fontsize=15)

    # side view
    ax_side.axhline(0, color="k", lw=1.5)
    ax_side.set_aspect("equal"); ax_side.set_ylim(-0.02, 0.16); ax_side.grid(True, alpha=0.3)
    ax_side.set_xlabel("x [m] (walking direction)"); ax_side.set_ylabel("z [m]")
    ax_side.set_title("Side view (left legs solid, right legs light)")
    body_side = Rectangle((0, qp.BODY_H), 0.18, 0.03, fc="#cfe2f3", ec="tab:blue")
    ax_side.add_patch(body_side)
    side_lines = {leg: ax_side.plot([], [], "-o", lw=4, ms=6,
                                    alpha=1.0 if leg[0] == "L" else 0.35)[0] for leg in qp.LEGS}

    # top view
    ax_top.set_aspect("equal"); ax_top.set_ylim(-0.16, 0.12); ax_top.grid(True, alpha=0.3)
    ax_top.set_xlabel("x [m]"); ax_top.set_ylabel("y [m]")
    ax_top.set_title("Top view: COM must stay inside the support polygon")
    body_top = Rectangle((0, -d["FY"] + 0.02), 0.18, 2 * d["FY"] - 0.04, fc="#cfe2f3", ec="tab:blue", alpha=0.7)
    ax_top.add_patch(body_top)
    poly = Polygon(np.zeros((3, 2)), closed=True, fc="tab:green", ec="tab:green", alpha=0.25, lw=2,
                   label="support polygon")
    ax_top.add_patch(poly)
    feet_st, = ax_top.plot([], [], "o", color="tab:blue", ms=10, label="foot on the floor")
    feet_sw, = ax_top.plot([], [], "o", color="tab:orange", ms=12, label="foot in the air")
    com_pt, = ax_top.plot([], [], "r*", ms=18, label="COM")
    ax_top.legend(loc="lower left", fontsize=8, ncol=4, columnspacing=0.8, handletextpad=0.3)

    # margin plot (whole animation)
    ts = np.linspace(0, N_CYC * T, 1200)
    mm = np.array([state(t)[3] for t in ts]) * 1000
    ax_m.plot(ts, mm, color="tab:blue", lw=2, label="stability margin")
    ax_m.axhline(qp.MARGIN_REQ * 1000, color="crimson", ls="--", lw=2, label="requirement R6 (5 mm)")
    ax_m.set_xlim(0, N_CYC * T); ax_m.set_ylim(0, max(mm) * 1.1)
    ax_m.set_xlabel("t [s] (real time)"); ax_m.set_ylabel("margin [mm]")
    ax_m.set_title(f"Stability margin (min {r['margin'].min()*1000:.1f} mm)")
    ax_m.grid(True, alpha=0.3); ax_m.legend(loc="upper right")
    cursor = ax_m.axvline(0, color="k", lw=1.5)
    cur_pt, = ax_m.plot([], [], "ko", ms=8)
    info = ax_m.text(0.03, 0.40, "", transform=ax_m.transAxes, fontsize=12,
                     bbox=dict(fc="white", ec="0.7"))

    def draw(t):
        bx, legs, com, marg, k = state(t)
        x0 = bx - 0.03
        for ax in (ax_side, ax_top):
            ax.set_xlim(x0 - 0.18, x0 + 0.24)
        body_side.set_x(bx - 0.09); body_top.set_x(bx - 0.09)
        st, sw = [], []
        for leg, L in legs.items():
            col = "tab:blue" if L["contact"] else "tab:orange"
            side_lines[leg].set_data([L["hip"][0], L["knee"][0], L["foot"][0]],
                                     [L["hip"][1], L["knee"][1], L["foot"][1]])
            side_lines[leg].set_color(col)
            (st if L["contact"] else sw).append([L["foot"][0], L["y"]])
        st, sw = np.array(st), np.array(sw).reshape(-1, 2)
        c = st.mean(0)
        poly.set_xy(st[np.argsort(np.arctan2(st[:, 1] - c[1], st[:, 0] - c[0]))])
        feet_st.set_data(st[:, 0], st[:, 1]); feet_sw.set_data(sw[:, 0], sw[:, 1])
        com_pt.set_data([com[0]], [com[1]])
        cursor.set_xdata([t, t]); cur_pt.set_data([t], [marg * 1000])
        phase = "body moves (4 feet down)" if len(sw) == 0 and abs(g["body_v"][k]) > 1e-6 else \
                ("all 4 feet down" if len(sw) == 0 else
                 [leg for leg, L in legs.items() if not L["contact"]][0] + " in the air")
        info.set_text(f"t = {t:4.2f} s   margin = {marg*1000:5.1f} mm\n{phase}")
        return []

    return fig, draw


if __name__ == "__main__":
    # GIF for the README (small)
    fig, draw = build()
    fps = 12
    tt = frames(fps)[::2]                                   # every second frame: 6 fps of animation time
    anim = FuncAnimation(fig, lambda i: draw(tt[i]), frames=len(tt), blit=False)
    anim.save("figures/13_walking.gif", writer=PillowWriter(fps=fps // 2), dpi=55)
    print(f"saved figures/13_walking.gif ({len(tt)} frames)")
    draw(0.70)                                              # one still image (LF in the air)
    fig.savefig("figures/13_walking_still.png", dpi=120)
    plt.close(fig)

    if HQ:
        fig, draw = build()
        fps = 30
        tt = frames(fps)
        anim = FuncAnimation(fig, lambda i: draw(tt[i]), frames=len(tt), blit=False)
        anim.save("figures/13_walking.mp4", writer=FFMpegWriter(fps=fps, bitrate=8000,
                  extra_args=["-pix_fmt", "yuv420p", "-preset", "veryfast"]), dpi=120)   # 16x9 in * 120 = 1920x1080
        print(f"saved figures/13_walking.mp4 ({len(tt)} frames, {len(tt)/fps:.1f} s, 1920x1080)")
        plt.close(fig)
