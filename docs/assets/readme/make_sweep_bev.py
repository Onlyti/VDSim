"""README fig 3: BEV animation. 8 cars, one per road friction (mu 0.3..1.0), same pure-pursuit
driver on the same double lane change, VDSim L3 (14-DOF), no throttle/brake. Usage: OUT V0 [probe]"""
import json, math, sys, time
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.patches import Polygon
from vdsim_plant import VDSimPlant
OUT = sys.argv[1]; V0 = float(sys.argv[2]); PROBE = len(sys.argv) > 3
DT, N = 0.02, 300
mus = [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
OFF, HALF = 3.5, 1.5            # lane offset [m], half lane width drawn with cones [m]
def ramp(x, a, b): return 0.0 if x <= a else 1.0 if x >= b else 0.5 - 0.5 * math.cos(math.pi * (x - a) / (b - a))
def ref_y(x): return OFF * (ramp(x, 25, 50) - ramp(x, 70, 95))
PX = np.linspace(-10, 200, 2101); PY = np.array([ref_y(x) for x in PX])
WB, LR = 2.8, 1.4
def driver(s):
    Ld = max(6.0, 0.5 * s["vx"])
    xr, yr = s["X"] - LR * math.cos(s["psi"]), s["Y"] - LR * math.sin(s["psi"])
    d = np.hypot(PX - xr, PY - yr); i0 = int(np.argmin(d)); ahead = np.nonzero(d[i0:] >= Ld)[0]
    j = i0 + int(ahead[0]) if len(ahead) else len(PX) - 1
    al = math.atan2(PY[j] - yr, PX[j] - xr) - s["psi"]
    return max(-0.5, min(0.5, math.atan2(2 * WB * math.sin(al), Ld)))
runs = {}; w0 = time.perf_counter()
for mu in mus:
    p = VDSimPlant(level="L3", base_mu=mu, control_dt=DT); s = p.reset([0, 0, 0, V0, 0, 0])
    rec = {k: [] for k in ("X", "Y", "psi", "beta", "vx", "u")}
    for k in range(N):
        uk = driver(s); s = p.step([uk, 0.0])
        for kk in ("X", "Y", "psi", "beta", "vx"): rec[kk].append(float(s[kk]))
        rec["u"].append(uk)
    p.close(); runs[mu] = {k: np.array(v) for k, v in rec.items()}
wall = time.perf_counter() - w0
summ = {}
for mu, r in runs.items():
    m = r["X"] < 130
    summ[mu] = (round(float(np.max(np.abs(np.degrees(r["beta"])))), 1),
                round(float(np.max(np.abs(r["Y"][m] - np.interp(r["X"][m], PX, PY)))), 2))
print("V0", V0, "wall", round(wall, 2), "mu: (peak_beta_deg, peak_path_err_m)", summ)
if PROBE: sys.exit()
json.dump({"V0": V0, "wall_s": round(wall, 2), "summary": {str(k): v for k, v in summ.items()}},
          open(f"{OUT}/sweep_bev_meta.json", "w"))

cmap = plt.get_cmap("viridis"); col = {mu: cmap(i / (len(mus) - 1)) for i, mu in enumerate(mus)}
allX = np.concatenate([r["X"] for r in runs.values()]); allY = np.concatenate([r["Y"] for r in runs.values()])
x0, x1 = -3, 112; y0, y1 = -8, 11
fig = plt.figure(figsize=(10, 4.0), dpi=90); fig.patch.set_facecolor("white")
ax = fig.add_axes([0.06, 0.38, 0.78, 0.50]); axs = fig.add_axes([0.06, 0.11, 0.78, 0.17]); axl = fig.add_axes([0.86, 0.22, 0.14, 0.70])
ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal", adjustable="box", anchor="W")
ax.set_facecolor("#eceef1"); ax.grid(False); ax.tick_params(labelsize=8)
ax.set_xlabel("X [m]", fontsize=9, labelpad=1); ax.set_ylabel("Y [m]", fontsize=9)
for sp in ("top", "right"): ax.spines[sp].set_visible(False)
cx = np.arange(0, 125, 5.0); cy = np.array([ref_y(x) for x in cx])
ax.plot(cx, cy + HALF, "^", color="#f28c28", ms=4, zorder=2); ax.plot(cx, cy - HALF, "^", color="#f28c28", ms=4, zorder=2)
ax.plot(PX, PY, "--", color="#888", lw=0.8, zorder=1)
t = np.arange(N) * DT
for sp in ("top", "right"): axs.spines[sp].set_visible(False)
steer_lines = {mu: axs.plot([], [], color=col[mu], lw=1.2)[0] for mu in mus}
axs.set_xlim(0, t[-1]); allu = np.degrees(np.concatenate([r["u"] for r in runs.values()]))
axs.set_ylim(allu.min() - 1, allu.max() + 1); axs.tick_params(labelsize=8)
axs.set_ylabel("steer [deg]", fontsize=9); axs.set_xlabel("time [s]   (each car's own steering from the same pure-pursuit driver)", fontsize=9, labelpad=1)
axl.axis("off"); axl.text(0, 1.0, "road friction", fontsize=10, weight="bold", va="top", transform=axl.transAxes)
for i, mu in enumerate(mus):
    axl.add_patch(plt.Rectangle((0, 0.86 - i * 0.11), 0.18, 0.06, color=col[mu], transform=axl.transAxes))
    axl.text(0.25, 0.89 - i * 0.11, f"mu {mu:.1f}", fontsize=9, va="center", transform=axl.transAxes)
fig.text(0.06, 0.93, f"Same driver, same lane change, 8 road frictions: 14-DOF (L3) at {V0:g} m/s",
         fontsize=12, weight="bold")
clock = ax.text(0.01, 0.96, "", transform=ax.transAxes, fontsize=10, va="top", family="monospace")
ax.text(0.99, 0.03, f"8 runs computed in {wall:.1f} s on one CPU core", transform=ax.transAxes, ha="right", fontsize=9, color="#555")
L, W = 4.6, 1.9
box = np.array([[L/2, W/2], [L/2, -W/2], [-L/2, -W/2], [-L/2, W/2]])
trails, cars = {}, {}
for mu in reversed(mus):
    trails[mu], = ax.plot([], [], color=col[mu], lw=1.4, alpha=0.85, zorder=3)
    cars[mu] = Polygon(box, closed=True, fc=col[mu], ec="black", lw=0.6, zorder=5); ax.add_patch(cars[mu])
kmax = N - 1
for r in runs.values():   # stop the clip when every car has left the view
    out = np.nonzero(r["X"] > x1 + 3)[0]
kend = min(kmax, max((int(np.nonzero(r["X"] > x1 + 3)[0][0]) if np.any(r["X"] > x1 + 3) else kmax) for r in runs.values()))
frames = list(range(0, kend + 1, 2)) + [kend] * 25
def draw(k):
    for mu, r in runs.items():
        trails[mu].set_data(r["X"][:k + 1], r["Y"][:k + 1])
        c, s_ = math.cos(r["psi"][k]), math.sin(r["psi"][k])
        cars[mu].set_xy(box @ np.array([[c, -s_], [s_, c]]).T + [r["X"][k], r["Y"][k]])
        steer_lines[mu].set_data(t[:k + 1], np.degrees(r["u"][:k + 1]))
    clock.set_text(f"t = {t[k]:4.2f} s")
ani = animation.FuncAnimation(fig, draw, frames=frames, blit=False)
ani.save(f"{OUT}/sweep_bev.gif", writer=animation.PillowWriter(fps=25))
draw(kend); fig.savefig(f"{OUT}/sweep_bev_last.png", dpi=90)
draw(int(3.2 / DT)); fig.savefig(f"{OUT}/sweep_bev_mid.png", dpi=90)
print("saved frames", len(frames), "kend", kend)
