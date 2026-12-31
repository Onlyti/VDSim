"""README hero animation: an L5 VDSim car (double-wishbone front, 5-link rear, hardpoints
from the solver every tick) drives over a left-side hump, a lane change and a stop.
Camera starts on the whole car, then sits behind the front-left wheel.

Stage 1 (sim) records every frame's state and hardpoints to hero_l5.npz.
Stage 2 (render) draws them with Open3D's headless renderer and writes PNG frames + GIF.

usage: python3 make_hero_l5.py OUTDIR [--frames i,j,k] [--size 800x450]
"""
import math, sys, json, time
from pathlib import Path
import numpy as np

WT = Path(__file__).resolve().parents[3]  # repository root
sys.path.insert(0, str(WT / "build-validation/python"))
import vdsim  # noqa: E402

OUT = Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True)
args = sys.argv[2:]
ONLY = None
SIZE = (800, 450)
for i, a in enumerate(args):
    if a == "--frames": ONLY = [int(x) for x in args[i + 1].split(",")]
    if a == "--size": SIZE = tuple(int(x) for x in args[i + 1].split("x"))

DT = 1e-3
V0 = 12.0
HUMP_X, HUMP_L, HUMP_H = 33.0, 2.0, 0.07          # left-side hump [m]
T_LC0, T_LC1, LC_AMP = 3.6, 5.6, 0.055             # lane change: one sine of wheel angle [rad]
T_BRK0, T_BRK1, BRK = 5.9, 7.3, 0.85               # braking window, brake command
T_END = 7.4

# ---------------- road heightmap ----------------
dx = 0.05
xs = np.arange(-20.0, 140.0, dx); ys = np.arange(-8.0, 8.0, dx)
X, Y = np.meshgrid(xs, ys)
u = np.clip((X - HUMP_X) / HUMP_L + 0.5, 0, 1)
H = HUMP_H * np.sin(np.pi * u) ** 2 * (np.abs(X - HUMP_X) < HUMP_L / 2) * (Y > 0.15) * (Y < 3.0)


def ground_h(x, y):
    if abs(x - HUMP_X) >= HUMP_L / 2 or not (0.15 < y < 3.0):
        return 0.0
    return HUMP_H * math.sin(math.pi * ((x - HUMP_X) / HUMP_L + 0.5)) ** 2


def steer(t):
    if T_LC0 <= t <= T_LC1:
        return -LC_AMP * math.sin(2 * math.pi * (t - T_LC0) / (T_LC1 - T_LC0))  # right first
    return 0.0


# frame schedule: 20 fps, 0.4x slow motion around the hump
FPS = 20
FSCALE = 1.0 / 8000.0   # arrow length [m] per newton
times, rate = [], []
t = 0.0
while t <= T_END:
    slow = 2.35 <= t <= 3.05
    times.append(round(t, 4)); rate.append(0.4 if slow else 1.0)
    t += (0.4 if slow else 1.0) / FPS
NF = len(times)


def cv(v):
    return v() if callable(v) else v


def simulate():
    vp = vdsim.VehicleParams.from_yaml(str(WT / "configs/vehicles/generic_sedan.yaml"))
    sp = vdsim.SolverParams(); sp.stunt_physics = True; sp.max_substep_dt = 2e-4
    sp.max_substeps = 16; sp.l5_spatial_suspension = True
    tp = vdsim.TireParams()
    s = vdsim.make_sim_session_heightmap(vp, vdsim.TireSetup(tp, tp), "L5", H, x0=xs[0], y0=ys[0],
                                         dx=dx, dy=dx, mu=1.0, nominal_dt=DT, solver=sp)
    K = WT / "configs/parts/susp_kinematics/kin"
    assert vdsim.attach_l5_hardpoints(s.dynamics(), front_yaml=str(K / "dw_front_sports.yaml"),
                                      rear_yaml=str(K / "5link_rear_sports.yaml"))
    lay = vdsim.free_3d_hardpoint_layout(s.dynamics())
    st = vdsim.State()
    st.position = np.array([0.0, 0.0, vp.cg_height]); st.velocity = np.array([V0, 0, 0])
    st.wheel_spin = [V0 / vp.wheel_radius_nominal] * 4
    s.reset_settled(st)
    cand = [a for a in dir(vp) if not a.startswith("_")]
    lf = None
    for name in ("lf", "a", "cg_to_front", "front_axle_to_cg", "dist_front"):
        if name in cand:
            lf = float(getattr(vp, name)); break
    rec = {k: [] for k in ("t", "pos", "yaw", "roll", "pitch", "hp0", "hp1", "hp2", "hp3",
                           "toe", "camber", "spin", "vx", "Fz", "F", "cp", "cpv")}
    spin_ang = np.zeros(4)
    k = 0; n = int(round(T_END / DT)) + 1
    w0 = time.perf_counter()
    for i in range(n):
        tt = i * DT
        if k < NF and tt >= times[k] - 1e-9:
            o = s.output(); x = s.state()
            rec["t"].append(tt); rec["pos"].append(np.array(cv(x.position), float))
            rec["yaw"].append(float(cv(x.yaw))); rec["roll"].append(float(cv(o.roll))); rec["pitch"].append(float(cv(o.pitch)))
            for c in range(4):
                rec["hp%d" % c].append(np.array(o.hardpoints[c]))
            rec["toe"].append(list(o.wheel_toe)); rec["camber"].append(list(o.wheel_camber))
            rec["spin"].append(spin_ang.copy()); rec["vx"].append(x.vx() if callable(x.vx) else x.vx); rec["Fz"].append(list(o.Fz))
            rec["F"].append(np.array([np.array(o.tire_forces[c], float) for c in range(4)]))
            rec["cp"].append(np.array([np.array(o.contacts[c].position, float) for c in range(4)]))
            rec["cpv"].append([bool(o.contacts[c].is_valid) for c in range(4)])
            k += 1
        x = s.state()
        vx = x.vx() if callable(x.vx) else x.vx
        c = vdsim.CmdL4()
        if T_BRK0 <= tt <= T_BRK1:
            c.brake = BRK; c.throttle = 0.0
        else:
            c.throttle = float(np.clip(0.06 + 0.4 * (V0 - vx), 0, 1)); c.brake = 0.0
        c.steer_angle_wheel = steer(tt)
        s.set_input(c); s.tick(DT)
        spin_ang += np.array(s.state().wheel_spin) * DT
    wall = time.perf_counter() - w0
    out = {k2: np.array(v) for k2, v in rec.items()}
    meta = dict(lf=lf, cg_height=vp.cg_height, wheelbase=vp.wheelbase, r_wheel=vp.wheel_radius_nominal,
                names0=list(lay.names[0]), names1=list(lay.names[1]), wall_s=wall, sim_s=T_END,
                vdsim=str(getattr(vdsim, "__git_sha__", "?")), vp_attrs=cand,
                times=times, rate=rate)
    np.savez(OUT / "hero_l5.npz", **out)
    (OUT / "hero_meta.json").write_text(json.dumps(meta, indent=1))
    return out, meta


def Rmat(yaw, pitch, roll):
    cy, sy, cp, sp_, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp_], [0, 1, 0], [-sp_, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def to_world(rec, meta, f, pts, roll_sign=1.0, pitch_sign=1.0):
    R = Rmat(rec["yaw"][f], pitch_sign * rec["pitch"][f], roll_sign * rec["roll"][f])
    cb = np.array([-meta["lf"], 0.0, meta["cg_height"]])
    return rec["pos"][f] + (R @ (np.asarray(pts) - cb).T).T


def pick_signs(rec, meta):
    """Choose roll/pitch sign so the wheels sit on the road (data check, not tuning)."""
    best = None
    for rs in (1.0, -1.0):
        for ps in (1.0, -1.0):
            gaps = []
            for f in range(len(rec["t"])):
                for c in range(4):
                    wc = to_world(rec, meta, f, [rec["hp%d" % c][f][-1]], rs, ps)[0]
                    gaps.append(wc[2] - ground_h(wc[0], wc[1]))
            g = np.array(gaps)
            score = float(np.std(g))
            if best is None or score < best[0]:
                best = (score, rs, ps, float(g.min()), float(g.max()))
    return best


# ---------------- rendering ----------------
def render(rec, meta):
    import open3d as o3d
    import open3d.visualization.rendering as rendering
    from PIL import Image, ImageDraw, ImageFont

    score, RS, PS, gmin, gmax = pick_signs(rec, meta)
    meta.update(sign_check=dict(roll_sign=RS, pitch_sign=PS, wc_height_std=score, wc_min=gmin, wc_max=gmax))
    TM = o3d.geometry.TriangleMesh
    W, Hh = SIZE
    r = rendering.OffscreenRenderer(W, Hh)
    sc = r.scene
    sc.set_background([0.80, 0.86, 0.93, 1.0])
    sc.scene.set_sun_light([-0.4, 0.5, -0.8], [1.0, 0.98, 0.94], 90000)
    sc.scene.enable_sun_light(True)
    try:
        sc.scene.enable_indirect_light(True); sc.scene.set_indirect_light_intensity(30000)
    except Exception:
        pass

    def mat(rgb, rough=0.6, metal=0.0, alpha=1.0):
        m = rendering.MaterialRecord()
        m.shader = "defaultLitTransparency" if alpha < 1 else "defaultLit"
        m.base_color = [rgb[0], rgb[1], rgb[2], alpha]
        m.base_roughness = rough; m.base_metallic = metal
        return m

    M = dict(asphalt=mat([0.23, 0.24, 0.26], 0.95), grass=mat([0.36, 0.52, 0.30], 1.0),
             paint=mat([0.95, 0.95, 0.92], 0.7), hump=mat([0.95, 0.75, 0.10], 0.6),
             tire=mat([0.05, 0.05, 0.06], 0.85), tread=mat([0.12, 0.12, 0.13], 0.9), rim=mat([0.78, 0.80, 0.83], 0.25, 1.0),
             lca=mat([0.20, 0.22, 0.25], 0.4, 0.8), uca=mat([0.30, 0.45, 0.70], 0.35, 0.6),
             knuckle=mat([0.70, 0.72, 0.75], 0.3, 0.9), tierod=mat([0.10, 0.55, 0.85], 0.35, 0.5),
             spring=mat([0.85, 0.15, 0.12], 0.4, 0.3), damper=mat([0.15, 0.15, 0.16], 0.3, 0.8),
             joint=mat([1.0, 0.55, 0.10], 0.4, 0.2), frame=mat([0.32, 0.33, 0.35], 0.5, 0.6),
             link5=mat([0.55, 0.35, 0.75], 0.4, 0.5), post=mat([0.92, 0.92, 0.92], 0.6))

    # static world -------------------------------------------------------
    def box(xmin, xmax, ymin, ymax, zmin, zmax):
        b = TM.create_box(xmax - xmin, ymax - ymin, zmax - zmin); b.translate([xmin, ymin, zmin])
        b.compute_vertex_normals(); return b
    sc.add_geometry("asphalt", box(-30, 150, -4.0, 4.0, -0.02, 0.0), M["asphalt"])
    sc.add_geometry("grassL", box(-30, 150, 4.0, 40, -0.03, -0.005), M["grass"])
    sc.add_geometry("grassR", box(-30, 150, -40, -4.0, -0.03, -0.005), M["grass"])
    paint = TM()
    for y0 in (3.75, -3.75):
        paint += box(-30, 150, y0 - 0.06, y0 + 0.06, 0.0, 0.003)
    for x0 in np.arange(-30, 150, 6.0):
        paint += box(x0, x0 + 3.0, -1.8 - 0.06, -1.8 + 0.06, 0.0, 0.003)
    paint.compute_vertex_normals(); sc.add_geometry("paint", paint, M["paint"])
    posts = TM()
    for x0 in np.arange(-30, 150, 8.0):
        for y0 in (4.6, -4.6):
            p = TM.create_cylinder(0.05, 0.9, 8); p.translate([x0, y0, 0.45]); posts += p
    posts.compute_vertex_normals(); sc.add_geometry("posts", posts, M["post"])
    # hump mesh from the same heightmap rows
    hx = np.arange(HUMP_X - HUMP_L / 2, HUMP_X + HUMP_L / 2 + 1e-9, 0.05)
    hy = np.array([0.15, 3.0])
    verts, tris = [], []
    for i, x in enumerate(hx):
        for y in hy:
            verts.append([x, y, ground_h(x, 0.5) + 0.002])
    for i in range(len(hx) - 1):
        a, b, c, d = 2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 3
        tris += [[a, c, b], [b, c, d]]
    hm = TM(o3d.utility.Vector3dVector(np.array(verts)), o3d.utility.Vector3iVector(np.array(tris)))
    hm.compute_vertex_normals(); sc.add_geometry("hump", hm, M["hump"])

    # dynamic car ----------------------------------------------------------
    def cyl(p, q, rad, res=12):
        p, q = np.asarray(p, float), np.asarray(q, float)
        d = q - p; L = float(np.linalg.norm(d))
        m = TM.create_cylinder(rad, max(L, 1e-4), res)
        z = np.array([0, 0, 1.0]); v = d / max(L, 1e-9)
        ax = np.cross(z, v); s_ = np.linalg.norm(ax); c_ = float(np.dot(z, v))
        if s_ > 1e-9:
            ax = ax / s_; ang = math.atan2(s_, c_)
            m.rotate(o3d.geometry.get_rotation_matrix_from_axis_angle(ax * ang), center=[0, 0, 0])
        elif c_ < 0:
            m.rotate(o3d.geometry.get_rotation_matrix_from_axis_angle([math.pi, 0, 0]), center=[0, 0, 0])
        m.translate((p + q) / 2); return m

    def sph(p, rad):
        m = TM.create_sphere(rad, 10); m.translate(p); return m

    def wheel(center, axis, up, spin, out):
        """tyre + rim + 5 spokes around axis (unit, pointing outboard)."""
        tire = cyl(center - axis * 0.11, center + axis * 0.11, 0.33, 40)
        out["tire"].append(tire)
        side = cyl(center + axis * 0.105, center + axis * 0.112, 0.215, 32); out["rim"].append(side)
        e1 = up - axis * np.dot(up, axis); e1 /= np.linalg.norm(e1); e2 = np.cross(axis, e1)
        hub = center + axis * 0.115
        for k in range(5):
            a = spin + 2 * math.pi * k / 5
            dvec = math.cos(a) * e1 + math.sin(a) * e2
            out["rim"].append(cyl(hub, hub + dvec * 0.2, 0.022, 8))
        # tread blocks so rotation reads even at grazing angles
        for k in range(18):
            a = spin + 2 * math.pi * k / 18
            dvec = math.cos(a) * e1 + math.sin(a) * e2
            pc = center + dvec * 0.333
            out["tread"].append(cyl(pc - axis * 0.1, pc + axis * 0.1, 0.012, 6))
        out["rim"].append(cyl(hub - axis * 0.01, hub + axis * 0.01, 0.06, 16))

    def helix(p, q, rad, turns, wire, out_list):
        p, q = np.asarray(p, float), np.asarray(q, float)
        d = q - p; L = np.linalg.norm(d); v = d / L
        e1 = np.cross(v, [1, 0, 0]);
        if np.linalg.norm(e1) < 1e-3: e1 = np.cross(v, [0, 1, 0])
        e1 /= np.linalg.norm(e1); e2 = np.cross(v, e1)
        N = int(turns * 14); prev = None
        for i in range(N + 1):
            a = 2 * math.pi * turns * i / N
            pt = p + v * (L * i / N) + rad * (math.cos(a) * e1 + math.sin(a) * e2)
            if prev is not None:
                out_list.append(cyl(prev, pt, wire, 6))
            prev = pt

    lf = meta["lf"]
    zhat = np.array([0, 0, 1.0])

    def car_meshes(f, shell_alpha):
        out = {k: [] for k in ("tire", "rim", "tread", "lca", "uca", "knuckle", "tierod", "spring",
                               "damper", "joint", "frame", "link5")}
        R = Rmat(rec["yaw"][f], PS * rec["pitch"][f], RS * rec["roll"][f])
        W_ = lambda pts: to_world(rec, meta, f, pts, RS, PS)
        hp = [W_(rec["hp%d" % c][f]) for c in range(4)]
        for c in (0, 1):  # double wishbone front
            P = hp[c]
            lcf, lcr, lk, ucf, ucr, uk, trr, trk, sdc, sdl, wc = P
            for a, b in ((lcf, lk), (lcr, lk)): out["lca"].append(cyl(a, b, 0.018))
            for a, b in ((ucf, uk), (ucr, uk)): out["uca"].append(cyl(a, b, 0.015))
            out["knuckle"] += [cyl(lk, uk, 0.022), cyl(lk, trk, 0.016), cyl(uk, trk, 0.014),
                               cyl((lk + uk) / 2, wc, 0.03)]
            out["tierod"].append(cyl(trr, trk, 0.011))
            dvec = (sdc - sdl); L = np.linalg.norm(dvec); v = dvec / L
            out["damper"].append(cyl(sdl, sdl + v * L * 0.62, 0.022))
            out["damper"].append(cyl(sdl + v * L * 0.5, sdc, 0.012))
            helix(sdl + v * L * 0.18, sdc - v * 0.03, 0.045, 6.5, 0.007, out["spring"])
            for pnt in (lcf, lcr, ucf, ucr, trr, sdc):
                out["joint"].append(sph(pnt, 0.026))
            for pnt in (lk, uk, trk, sdl):
                out["joint"].append(sph(pnt, 0.022))
        for c in (2, 3):  # five-link rear
            P = hp[c]; wc = P[10]
            for j in range(5):
                out["link5"].append(cyl(P[2 * j], P[2 * j + 1], 0.013))
                out["joint"].append(sph(P[2 * j], 0.02)); out["joint"].append(sph(P[2 * j + 1], 0.018))
                out["knuckle"].append(cyl(P[2 * j + 1], wc, 0.014))
        # subframes and rack (chassis-fixed)
        F0, F1 = hp[0], hp[1]
        out["frame"] += [cyl(F0[0], F1[0], 0.025), cyl(F0[1], F1[1], 0.025), cyl(F0[0], F0[1], 0.02),
                         cyl(F1[0], F1[1], 0.02), cyl(F0[8], F1[8], 0.02),
                         cyl(F0[3], F0[8], 0.018), cyl(F1[3], F1[8], 0.018)]
        out["tierod"].append(cyl(F0[6], F1[6], 0.02))
        R0, R1 = hp[2], hp[3]
        out["frame"] += [cyl(R0[0], R1[0], 0.022), cyl(R0[4], R1[4], 0.022), cyl(R0[8], R1[8], 0.018)]
        # wheels
        for c in range(4):
            wc = hp[c][-1]; sgn = 1.0 if c in (0, 2) else -1.0
            toe = rec["toe"][f][c]; cam = rec["camber"][f][c]
            a_b = np.array([0.0, sgn * math.cos(cam), -math.sin(cam)])
            Rt = Rmat(toe, 0, 0); a_b = Rt @ a_b
            axis = R @ a_b; axis /= np.linalg.norm(axis)
            wheel(wc, axis, R @ zhat, sgn * rec["spin"][f][c] * -1.0, out)
        meshes = {}
        for k, lst in out.items():
            if not lst: continue
            m = TM()
            for x in lst: m += x
            m.compute_vertex_normals(); meshes[k] = m
        if shell_alpha > 0.01:
            # ghost body shell (box with a cabin) in the body frame
            Lb, Wb = 4.7, 1.84
            x_front = 0.95; z0, z1 = 0.32, 0.95
            shell = TM.create_box(Lb, Wb, z1 - z0); shell.translate([x_front - Lb, -Wb / 2, z0])
            cab = TM.create_box(2.4, Wb * 0.86, 0.48); cab.translate([-2.9, -Wb * 0.43, z1])
            shell += cab
            v = np.asarray(shell.vertices); shell.vertices = o3d.utility.Vector3dVector(W_(v))
            shell.compute_vertex_normals(); meshes["shell"] = shell
        return meshes

    shell_mat = lambda a: mat([0.85, 0.88, 0.95], 0.2, 0.0, a)

    # camera keyframes, in the car-yaw frame, relative to the FL design wheel centre
    wc_design = rec["hp0"][0][-1]

    def cam_at(f):
        t = rec["t"][f]
        wide_eye, wide_tgt = np.array([3.4, 4.6, 2.1]), np.array([-1.3, -0.6, 0.35])
        near_eye, near_tgt = np.array([-1.30, -0.34, 0.58]), np.array([0.10, -0.12, 0.27])
        s = np.clip((t - 1.0) / 1.2, 0, 1); s = s * s * (3 - 2 * s)
        eye = (1 - s) * wide_eye + s * near_eye; tgt = (1 - s) * wide_tgt + s * near_tgt
        fov = 42 * (1 - s) + 54 * s
        yaw = rec["yaw"][f]; Rz = Rmat(yaw, 0, 0)
        base = rec["pos"][f] + Rz @ (np.array([lf, 0, 0]) + np.array([0, wc_design[1], 0]))
        base[2] = 0.0
        return base + Rz @ eye, base + Rz @ tgt, fov, 1.0 - s

    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", int(H_ * 0.036))
        fontb = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", int(H_ * 0.044))
    except Exception:
        font = fontb = ImageFont.load_default()

    def draw_arrow(d, a, b, col, w):
        a, b = np.array(a), np.array(b); v = b - a; L = float(np.linalg.norm(v))
        if L < 3: return
        u = v / L; n = np.array([-u[1], u[0]]); hl = min(16.0, 0.4 * L); hw = hl * 0.55
        base = b - u * hl
        for ww, cc in ((w + 3, (20, 20, 25, 220)), (w, col)):
            d.line([tuple(a), tuple(base)], fill=cc, width=ww)
        d.polygon([tuple(b + u * 2), tuple(base + n * (hw + 2)), tuple(base - n * (hw + 2))], fill=(20, 20, 25, 220))
        d.polygon([tuple(b), tuple(base + n * hw), tuple(base - n * hw)], fill=col)
        d.ellipse([a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4], fill=col, outline=(20, 20, 25, 220))

    frames = []
    names = []
    fl = range(len(rec["t"])) if ONLY is None else ONLY
    for f in fl:
        eye, tgt, fov, wide = cam_at(f)
        dyn = car_meshes(f, 0.2 * wide)
        for k, m in dyn.items():
            sc.add_geometry("d_" + k, m, shell_mat(0.2 * wide) if k == "shell" else M[k])
        r.setup_camera(fov, tgt, eye, [0, 0, 1])
        img = Image.fromarray(np.asarray(r.render_to_image()))
        for k in dyn:
            sc.remove_geometry("d_" + k)
        # HUD
        d = ImageDraw.Draw(img, "RGBA")
        t = rec["t"][f]
        travel = (rec["hp0"][f][-1][2] - wc_design[2]) * 1000
        toe = math.degrees(rec["toe"][f][0]); cam = math.degrees(rec["camber"][f][0])
        d.rectangle([0, 0, W, int(Hh * 0.085)], fill=(15, 20, 28, 170))
        d.text((int(W * 0.015), int(Hh * 0.018)), "VDSim  L5", font=fontb, fill=(255, 255, 255, 255))
        d.text((int(W * 0.17), int(Hh * 0.024)),
               "double-wishbone front · 5-link rear · every joint position comes from the solver",
               font=font, fill=(220, 228, 238, 255))
        bx, by, bw, bh = int(W * 0.015), int(Hh * 0.64), int(W * 0.40), int(Hh * 0.34)
        d.rounded_rectangle([bx, by, bx + bw, by + bh], radius=10, fill=(15, 20, 28, 175))
        # contact-force overlay: projected 3D arrows (x-ray, always on top)
        V = np.asarray(sc.camera.get_view_matrix()); P = np.asarray(sc.camera.get_projection_matrix())
        def proj(p):
            c = P @ V @ np.array([p[0], p[1], p[2], 1.0])
            if c[3] <= 1e-6: return None
            return ((c[0] / c[3] + 1) * 0.5 * W, (1 - c[1] / c[3]) * 0.5 * Hh)
        Rb = Rmat(rec["yaw"][f], PS * rec["pitch"][f], RS * rec["roll"][f])
        # tyre-frame components (ISO-like): x = wheel heading on the road plane, z = road up, y = z cross x
        XYZ_COL = ((235, 55, 45, 255), (60, 205, 85, 255), (70, 140, 255, 255))
        comp0 = None
        for c in range(4):
            if not rec["cpv"][f][c]: continue
            p0 = rec["cp"][f][c]
            Fw = Rb @ rec["F"][f][c]
            ex = Rb @ (Rmat(rec["toe"][f][c], 0, 0) @ np.array([1.0, 0, 0]))
            ez = np.array([0, 0, 1.0]); ex = ex - ez * ex[2]; ex /= np.linalg.norm(ex); ey = np.cross(ez, ex)
            comp = [float(Fw @ e) for e in (ex, ey, ez)]
            if c == 0: comp0 = comp
            a = proj(p0)
            if a is None: continue
            for e, Fc, col in sorted(zip((ex, ey, ez), comp, XYZ_COL), key=lambda z: -abs(z[1])):
                b = proj(p0 + e * Fc * FSCALE)
                if b is None: continue
                draw_arrow(d, a, b, col if c == 0 else col[:3] + (205,), 5 if c == 0 else 4)
        comp0 = comp0 or [0.0, 0.0, 0.0]
        rows = [("speed", "%5.1f km/h" % (rec["vx"][f] * 3.6)),
                ("front-left travel", "%+5.0f mm" % travel),
                ("front-left toe", "%+5.2f deg" % toe),
                ("front-left camber", "%+5.2f deg" % cam),
                ("front-left Fx / Fy / Fz", "%+.1f / %+.1f / %.1f kN" % tuple(v / 1e3 for v in comp0))]
        for i, (k, v) in enumerate(rows):
            yy = by + int(bh * 0.06) + i * int(bh * 0.185)
            d.text((bx + 12, yy), k, font=font, fill=(170, 182, 196, 255))
            d.text((bx + int(bw * 0.62), yy), v, font=font, fill=(255, 255, 255, 255))
        segs = [("tyre force  ", (220, 228, 238, 255)), ("Fx ", XYZ_COL[0]), ("Fy ", XYZ_COL[1]), ("Fz", XYZ_COL[2]),
                ("   tyre frame, 1 m = %d kN" % round(1 / FSCALE / 1e3), (220, 228, 238, 255))]
        fnt = lambda t_: fontb if t_.strip() in ("Fx", "Fy", "Fz") else font
        lw = int(sum(d.textlength(t_, font=fnt(t_)) for t_, _ in segs)) + 20; ly = int(Hh * 0.925)
        d.rounded_rectangle([W - lw - 12, ly, W - 12, ly + int(Hh * 0.06)], radius=7, fill=(15, 20, 28, 185))
        xx = W - lw - 2
        for t_, col in segs:
            d.text((xx, ly + int(Hh * 0.007)), t_, font=fnt(t_), fill=col)
            xx += int(d.textlength(t_, font=fnt(t_)))
        # event caption
        rt = rate[f] if f < len(rate) else 1.0
        cap = None
        if 2.35 <= t <= 3.05: cap = "left-side hump  ·  slow motion 0.4x"
        elif T_LC0 <= t <= T_LC1: cap = "lane change"
        elif T_BRK0 <= t <= T_BRK1: cap = "braking"
        elif t < 1.0: cap = "free 3D body + hardpoint suspension at 12 m/s"
        if cap:
            tw = d.textlength(cap, font=fontb)
            d.rounded_rectangle([W - tw - 34, int(Hh * 0.11), W - 12, int(Hh * 0.11) + int(Hh * 0.075)],
                                radius=8, fill=(240, 160, 30, 215))
            d.text((W - tw - 23, int(Hh * 0.118)), cap, font=fontb, fill=(20, 20, 20, 255))
        p = OUT / ("f%03d.png" % f); img.save(p); names.append(p); frames.append(img)
    return frames, meta



def encode(out, gif, fps=15, width=640, colors=96, dither="bayer:bayer_scale=4"):
    """ffmpeg two-pass palette: frames f%03d.png (20 fps) -> GIF. diff-mode keeps unchanged pixels."""
    import subprocess
    vf = "fps=%d,scale=%d:-1:flags=lanczos" % (fps, width)
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", str(FPS), "-i", str(out / "f%03d.png"),
                    "-vf", vf + ",palettegen=max_colors=%d:stats_mode=diff" % colors, str(out / "pal.png")], check=True)
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", str(FPS), "-i", str(out / "f%03d.png"),
                    "-i", str(out / "pal.png"), "-lavfi",
                    vf + "[x];[x][1:v]paletteuse=dither=%s:diff_mode=rectangle" % dither, "-loop", "0", str(gif)], check=True)
    print("gif", gif, gif.stat().st_size)


if __name__ == "__main__":
    from PIL import Image
    H_ = SIZE[1]
    npz = OUT / "hero_l5.npz"
    if npz.exists() and (OUT / "hero_meta.json").exists() and "--resim" not in args:
        d = np.load(npz); rec = {k: d[k] for k in d.files}
        meta = json.loads((OUT / "hero_meta.json").read_text())
    else:
        rec, meta = simulate()
    print("frames", len(rec["t"]), "lf", meta["lf"], "sim wall", round(meta.get("wall_s", 0), 2))
    frames, meta = render(rec, meta)
    (OUT / "hero_meta.json").write_text(json.dumps(meta, indent=1))
    print("sign_check", meta["sign_check"])
    trav = (rec["hp0"][:, -1, 2] - rec["hp0"][0, -1, 2]) * 1000
    print("FL travel mm min/max %.1f %.1f" % (trav.min(), trav.max()),
          "toe deg min/max %.2f %.2f" % (np.degrees(rec["toe"][:, 0]).min(), np.degrees(rec["toe"][:, 0]).max()),
          "roll deg max %.2f" % np.degrees(np.abs(rec["roll"])).max(), "vx end %.1f" % rec["vx"][-1])
    if ONLY is None:
        # animated WebP: ~1.5 MB vs ~7 MB GIF for the same 720x405 frames (GIF palette cannot
        # compress a moving camera); keep 3 of every 4 frames -> 15 fps, same total duration
        keep = [fr.convert("RGB") for i, fr in enumerate(frames) if i % 4 != 3]
        wp = OUT / "hero_l5_suspension.webp"
        keep[0].save(wp, save_all=True, append_images=keep[1:], duration=[round(4000 / (3 * FPS))] * len(keep),
                     loop=0, quality=75, method=6)
        print("webp", wp.stat().st_size)

