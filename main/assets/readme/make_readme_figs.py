"""README concept figures from real VDSim runs (fidelity ladder, control ladder, sweep)."""
import json, math, sys, time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
import vdsim
from vdsim_plant import VDSimPlant

OUT = sys.argv[1]
plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.alpha": 0.25, "figure.facecolor": "white"})
COL = {"L1": "#9aa5b1", "L2": "#3b82c4", "L3": "#e07b39", "L5": "#2e9e6a"}
NAME = {"L1": "L1 bicycle", "L2": "L2 7-DOF", "L3": "L3 14-DOF ride", "L5": "L5 free 3D body"}
meta = {"vdsim": getattr(vdsim, "__version__", "?")}

def lane_change(t, A, t0=1.0, T=2.5):
    return A * math.sin(2 * math.pi * (t - t0) / T) if t0 <= t <= t0 + T else 0.0

# ---------- 1. fidelity ladder: same input, four model levels ----------
fid = {}
for L in ["L1", "L2", "L3", "L5"]:
    p = VDSimPlant(level=L, control_dt=0.01, base_mu=0.6)
    s = p.reset([0, 0, 0, 20.0, 0, 0])
    rec = {k: [] for k in ("t", "r", "roll", "beta", "X", "Y")}
    n = 700
    w0 = time.perf_counter()
    for i in range(n):
        t = i * 0.01
        s = p.step([lane_change(t, 0.07), 0.0])
        rec["t"].append(t + 0.01); rec["r"].append(math.degrees(s["r"]))
        rec["roll"].append(math.degrees(s["roll"])); rec["beta"].append(math.degrees(s["beta"]))
        rec["X"].append(s["X"]); rec["Y"].append(s["Y"])
    wall = time.perf_counter() - w0
    p.close()
    rec["rt_factor"] = (n * 0.01) / wall
    fid[L] = rec
meta["fidelity_rt"] = {L: round(fid[L]["rt_factor"], 1) for L in fid}

fig, ax = plt.subplots(1, 4, figsize=(17, 4.2), gridspec_kw={"width_ratios": [1, 1, 1, 0.8]})
for L in ["L1", "L2", "L3"]:
    r = fid[L]
    ax[0].plot(r["t"], r["r"], color=COL[L], lw=2, label=NAME[L])
    ax[1].plot(r["t"], r["beta"], color=COL[L], lw=2, label=NAME[L])
    ax[2].plot(r["t"], r["roll"], color=COL[L], lw=2, label=NAME[L])
ax[0].set(title="Yaw rate", xlabel="time [s]", ylabel="yaw rate [deg/s]")
ax[1].set(title="Body slip angle (grip use)", xlabel="time [s]", ylabel="beta [deg]")
ax[2].set(title="Body roll", xlabel="time [s]", ylabel="roll angle [deg]")
ax[0].legend(frameon=False, fontsize=10)
ax[2].annotate("L1: no roll\n(not modelled)", xy=(5.5, 0), xytext=(4.3, -2.0), fontsize=9,
               color="#5b6570", arrowprops=dict(arrowstyle="->", color="#9aa5b1"))
ax = list(ax); ax[2], ax_bar = ax[2], ax[3]
Ls = list(fid)
bars = ax_bar.barh([NAME[L] for L in Ls], [fid[L]["rt_factor"] for L in Ls], color=[COL[L] for L in Ls])
ax_bar.set_xscale("log"); ax_bar.invert_yaxis()
ax_bar.set(title="Speed, one CPU core", xlabel="x real time (log)")
for b, L in zip(bars, Ls):
    ax_bar.text(b.get_width() * 1.08, b.get_y() + b.get_height() / 2, f"{fid[L]['rt_factor']:.0f}x",
               va="center", fontsize=10)
ax_bar.grid(axis="y", visible=False)
fig.suptitle("One string changes the model: planar response agrees across levels, higher levels add roll / pitch / ride  "
             "(same u = [steer, Fx], 20 m/s lane change on mu 0.6)", fontsize=13, x=0.01, ha="left")
fig.tight_layout(rect=(0, 0, 1, 0.93))
fig.savefig(f"{OUT}/fidelity_ladder.png", dpi=110)
plt.close(fig)

# ---------- 2. control ladder: plug in at the level of your controller ----------
vp, tp = vdsim.VehicleParams(), vdsim.TireParams()
def run_cmd(make_cmd, v0=10.0, T=12.0, dt=0.005):
    s = vdsim.make_sim_session(vp, tp, "L3", nominal_dt=dt)
    s.reset(vdsim.make_init_state(v=v0, wheel_radius=vp.wheel_radius_nominal))
    out = {"t": [], "v": [], "x": [], "y": []}
    for i in range(int(T / dt)):
        s.set_input(make_cmd(i * dt)); s.tick(dt)
        if i % 10 == 0:
            st = s.output().state; pos = np.array(st.position).ravel()
            out["t"].append((i + 1) * dt); out["v"].append(st.vx())
            out["x"].append(float(pos[0])); out["y"].append(float(pos[1]))
    return out
def c4(t):
    c = vdsim.CmdL4(); c.throttle = 0.25; return c
def c5(t):
    c = vdsim.CmdL5(); c.ax_target = 1.0 if t < 8 else 0.0; return c
def c6(t):
    c = vdsim.CmdL6(); c.v_target = 20.0; return c
def c7(t):
    c = vdsim.CmdL7(); c.v_target = 15.0; c.kappa = 1 / 40.0; return c
lad = {"Lc4 pedal: throttle 0.25": run_cmd(c4), "Lc5 accel target: 1 m/s^2 for 8 s": run_cmd(c5),
       "Lc6 speed target: 20 m/s": run_cmd(c6), "Lc7 speed + curvature: 15 m/s, R 40 m": run_cmd(c7)}
r7 = lad["Lc7 speed + curvature: 15 m/s, R 40 m"]
xs, ys = np.array(r7["x"]), np.array(r7["y"])
k = len(xs) // 2
A_ = np.c_[2 * xs[k:], 2 * ys[k:], np.ones(len(xs) - k)]
cx, cy, c0 = np.linalg.lstsq(A_, xs[k:] ** 2 + ys[k:] ** 2, rcond=None)[0]
meta["lc7_radius_m"] = round(float(math.sqrt(c0 + cx ** 2 + cy ** 2)), 2)
meta["lc6_v_end"] = round(lad["Lc6 speed target: 20 m/s"]["v"][-1], 2)

fig = plt.figure(figsize=(15, 5.4))
gd = fig.add_axes([0.0, 0.02, 0.40, 0.88]); gd.axis("off"); gd.set_xlim(0, 10); gd.set_ylim(0, 9)
rungs = [("Lc8", "path / waypoints", "planner (C++)"), ("Lc7", "speed + curvature", "Pure Pursuit, Stanley"),
         ("Lc6", "speed target", "cruise, speed planner"), ("Lc5", "accel target", "ACC, longitudinal MPC"),
         ("Lc4", "throttle / brake / steer", "driver, CARLA-style stack"), ("Lc3", "total Fx + steer", "MPC  (the README loop)"),
         ("Lc2", "axle torque", "drivetrain control"), ("Lc1", "per-wheel torque", "torque vectoring, ESC")]
shade = ["#1f4e79", "#2a6497", "#3b82c4", "#5b9bd5", "#e07b39", "#7aaee0", "#9cc3ea", "#bcd7f2"]
for i, (lv, what, who) in enumerate(rungs):
    y = 8.0 - i * 1.0
    gd.add_patch(FancyBboxPatch((0.2, y - 0.38), 6.0, 0.76, boxstyle="round,pad=0.02,rounding_size=0.15",
                                fc=shade[i], ec="none"))
    tc = "white" if i < 5 else "#1b2a3a"
    gd.text(0.45, y, lv, color=tc, fontsize=12, weight="bold", va="center")
    gd.text(1.45, y, what, color=tc, fontsize=11, va="center")
    gd.text(6.45, y, who, color="#3d4752", fontsize=10, va="center")
gd.annotate("", xy=(0.05, 0.6), xytext=(0.05, 8.4), arrowprops=dict(arrowstyle="->", lw=2, color="#5b6570"))
gd.text(0.0, 8.75, "abstract (planner)", fontsize=10, color="#5b6570")
gd.text(0.0, 0.05, "physical (actuator)", fontsize=10, color="#5b6570")
gd.text(3.2, 8.75, "VDSim lowers every rung to the actuators", fontsize=10, color="#5b6570")
a1 = fig.add_axes([0.47, 0.13, 0.27, 0.72])
pal = ["#e07b39", "#5b9bd5", "#3b82c4", "#1f4e79"]
for (lab, r), c in zip(lad.items(), pal):
    a1.plot(r["t"], r["v"], color=c, lw=2, label=lab)
a1.set(title="Same L3 car, four command levels", xlabel="time [s]", ylabel="speed vx [m/s]")
a1.legend(frameon=False, fontsize=9, loc="lower right")
a2 = fig.add_axes([0.80, 0.13, 0.19, 0.72])
a2.plot(xs, ys, color="#1f4e79", lw=2)
a2.set_aspect("equal", adjustable="datalim")
a2.set(title=f"Lc7 path: R 40 m asked,\n{meta['lc7_radius_m']:.1f} m driven", xlabel="X [m]", ylabel="Y [m]")
fig.suptitle("Control ladder: send the command your controller already speaks", fontsize=13, x=0.01, ha="left")
fig.savefig(f"{OUT}/control_ladder.png", dpi=110)
plt.close(fig)

# ---------- 3. sweep: 72 runs, mu x speed ----------
mus = [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
vs = [10.0, 12.5, 15.0, 17.5, 20.0, 22.5, 25.0, 27.5, 30.0]
beta = np.zeros((len(mus), len(vs))); fan = {}
w0 = time.perf_counter()
for i, mu in enumerate(mus):
    for j, v in enumerate(vs):
        p = VDSimPlant(level="L3", base_mu=mu, control_dt=0.02)
        s = p.reset([0, 0, 0, v, 0, 0])
        pk, X, Y = 0.0, [], []
        for n in range(300):
            s = p.step([lane_change(n * 0.02, 0.06), 0.0])
            pk = max(pk, abs(math.degrees(s["beta"])))
            X.append(s["X"]); Y.append(s["Y"])
        p.close()
        beta[i, j] = pk
        if v == 20.0:
            fan[mu] = (X, Y)
sweep_wall = time.perf_counter() - w0
meta["sweep"] = {"runs": len(mus) * len(vs), "sim_s_each": 6.0, "wall_s": round(sweep_wall, 1),
                 "beta_peak_deg": beta.round(2).tolist(), "mus": mus, "vs": vs}

fig, ax = plt.subplots(1, 2, figsize=(15, 5), gridspec_kw={"width_ratios": [1.15, 1]})
ax[0].grid(False)
im = ax[0].imshow(np.clip(beta, 0, 20), origin="lower", aspect="auto", cmap="magma_r", vmin=0, vmax=20)
ax[0].set_xticks(range(len(vs))); ax[0].set_xticklabels([f"{v:g}" for v in vs])
ax[0].set_yticks(range(len(mus))); ax[0].set_yticklabels([f"{m:.1f}" for m in mus])
ax[0].set(xlabel="entry speed [m/s]", ylabel="road friction mu",
          title=f"{len(mus)*len(vs)} runs at L3, peak body slip angle ({sweep_wall:.0f} s total, one core)")
for i in range(len(mus)):
    for j in range(len(vs)):
        b = beta[i, j]
        ax[0].text(j, i, "spin" if b > 20 else f"{b:.0f}", ha="center", va="center", fontsize=8,
                   color="white" if b > 9 else "#1b2a3a")
cb = fig.colorbar(im, ax=ax[0], fraction=0.04); cb.set_label("peak |beta| [deg] (clipped at 20)")
cmap = plt.get_cmap("viridis")
for k, mu in enumerate(sorted(fan)):
    X, Y = fan[mu]
    ax[1].plot(X, Y, color=cmap(k / (len(fan) - 1)), lw=2, label=f"mu {mu:.1f}")
ax[1].set(title="Row at 20 m/s: same steering; low mu runs wide", xlabel="X [m]", ylabel="Y [m]")
ax[1].legend(frameon=False, fontsize=9, ncol=2)
ax[1].set_ylim(-2, 12)
fig.suptitle("Parameter sweeps: 72 cases in seconds -> how much grip each case uses",
             fontsize=13, x=0.01, ha="left")
fig.tight_layout(rect=(0, 0, 1, 0.93))
fig.savefig(f"{OUT}/sweep_mu_speed.png", dpi=110)
plt.close(fig)

json.dump(meta, open(f"{OUT}/meta.json", "w"), indent=1)
print(json.dumps({k: v for k, v in meta.items() if k != "sweep"}), "sweep_wall", round(sweep_wall, 1))
