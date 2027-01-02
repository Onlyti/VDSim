#!/usr/bin/env python3
"""0.9.1 Plant API PR-B judgement tests (work order 61, PR-B definition v3.1).

R1 external body load (analytic first-substep response, ramp), R2 impulse
equivalence, R5 named state (including E1 numeric angle round-trip), H3
explicit rejection.

Every number here is a PO-fixed value of ``definition_b3.1.md`` (sha256 frozen
before run; PO mail 4fefa81528b7455d9b50ebfc4d8d13bf B3-1/B3-2/B3-3 and PO mail
5c759aa9a7684d46be570c63977e7036 B3-4 Option 1 SUB_L5 = 2e-4 s). Do not edit a
number to make a run pass; a miss is a stop-and-report.

Negative control: ``VDSIM_091_SITE=<dir>`` runs the same file against a
pre-change install in ``<dir>`` (v0.9.0 wheel). The new-API tests fail there
for lack of the API; ``test_r2_negative_controls`` and
``test_r5_angle_negative_controls`` must pass on any build.
"""
import math
import os
import sys
import traceback
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
_SITE = os.environ.get("VDSIM_091_SITE")
if _SITE:
    sys.path.insert(0, _SITE)
else:
    sys.path.insert(0, str(REPO / "build" / "python"))
    sys.path.insert(0, str(REPO / "python"))

import vdsim  # noqa: E402
import vdsim_plant  # noqa: E402
from vdsim_plant import VDSimPlant  # noqa: E402

SUB = 5e-4
SUB_L5 = 2e-4                         # [s] L5 R1 only (PO B3-4 Option 1)
G = 9.80665                           # [m/s^2] matches free_3d_dynamics.cpp kGravity
SEDAN = "generic_sedan.yaml"
M, M_SPRUNG = 1500.0, 1350.0          # [kg]
IXX, IYY, IZZ = 500.0, 2000.0, 2500.0  # [kg m^2]
V0 = 20.0                             # [m/s]
COAST = [0.0, 0.0]
ZERO = (0.0, 0.0, 0.0)


def _plant(level, dt=SUB):
    """Plant at control_dt = substep_dt = dt, straight coast start at V0."""
    p = VDSimPlant(config=SEDAN, level=level, control_dt=dt, substep_dt=dt,
                   longitudinal="force")
    p.reset([0.0, 0.0, 0.0, V0, 0.0, 0.0])
    return p


def _sess(p):
    """The plant's SimSession (public ``session`` since 0.9.1, else private)."""
    s = getattr(p, "session", None)
    return s if s is not None else p._sess


def _chan(p, name):
    """Body velocity / rate channel of the true state."""
    st = _sess(p).state()
    idx = {"vx": (0, 0), "vy": (0, 1), "vz": (0, 2), "p": (1, 0), "q": (1, 1), "r": (1, 2)}[name]
    vec = st.velocity if idx[0] == 0 else st.angular_velocity
    return float(vec[idx[1]])


# ---------------------------------------------------------------- R1
R1_TOL_PLANAR, R1_TOL_SPATIAL = 0.01, 0.02
R1_PLANAR = (  # (label, force, moment, point, channel, expected)
    ("Fx", (1000.0, 0.0, 0.0), ZERO, ZERO, "vx", 1000.0 / M),
    ("Fy", (0.0, 1000.0, 0.0), ZERO, ZERO, "vy", 1000.0 / M),
    ("Mz", ZERO, (0.0, 0.0, 1000.0), ZERO, "r", 1000.0 / IZZ),
    ("Fy@x1", (0.0, 1000.0, 0.0), ZERO, (1.0, 0.0, 0.0), "r", 1000.0 * 1.0 / IZZ),
)
R1_SPATIAL_L3 = (
    ("Fz", (0.0, 0.0, -2000.0), ZERO, ZERO, "vz", -2000.0 / M_SPRUNG),
    ("Mx", ZERO, (500.0, 0.0, 0.0), ZERO, "p", 500.0 / IXX),
    ("My", ZERO, (0.0, 500.0, 0.0), ZERO, "q", 500.0 / IYY),
)
RAMP_S = 0.2
RAMP_TOL = SUB / RAMP_S
L5_SETTLE_BAND = 0.05                 # |sum(Fz) - m*g| <= 5 % (B3-3)
L5_SETTLE_HOLD_S = 0.5
L5_SETTLE_LIMIT_S = 8.0


def _settled_l5_plant(dt=SUB_L5):
    """Return (plant, snap, m_cfg) for L5 after dynamic settling (B3-3/B3-4).

    Settled condition: sum(Fz) > 0 and |sum(Fz) - m_cfg*g| <= 5% continuously
    for 0.5 s within 8.0 s. Zero-load start is forbidden by assertion.
    """
    p = _plant("L5", dt=dt)
    s = _sess(p)
    s.reset_settled(s.state())
    m_cfg = float(p._vp.mass)
    weight = m_cfg * G
    hold_steps = int(round(L5_SETTLE_HOLD_S / dt))
    max_steps = int(round(L5_SETTLE_LIMIT_S / dt))
    consec = 0
    settled_step = None
    last_sum_fz = 0.0
    for k in range(1, max_steps + 1):
        p.step(COAST)
        last_sum_fz = float(sum(s.output().Fz))
        if last_sum_fz > 0.0 and abs(last_sum_fz - weight) <= L5_SETTLE_BAND * weight:
            consec += 1
            if consec >= hold_steps:
                settled_step = k
                break
        else:
            consec = 0
    assert settled_step is not None, (
        f"L5 did not settle within {L5_SETTLE_LIMIT_S}s "
        f"(last sumFz={last_sum_fz:.2f} N, m*g={weight:.2f} N)"
    )
    assert last_sum_fz > 0.0 and abs(last_sum_fz - weight) <= L5_SETTLE_BAND * weight, (
        f"L5 settled load check failed: sumFz={last_sum_fz:.2f} N vs m*g={weight:.2f} N"
    )
    print(f"  INFO R1 L5 settled: dt={dt:.1e}s step={settled_step} t={settled_step * dt:.4f}s "
          f"sumFz={last_sum_fz:.2f}N m*g={weight:.2f}N "
          f"rel={(last_sum_fz / weight - 1.0) * 100:+.3f}% m_cfg={m_cfg:.1f}kg",
          flush=True)
    return p, s.snapshot(), m_cfg


def _first_substep(level, force, moment, point, chan, base=None, dt=SUB):
    """a = (x_B - x_A)/dt after one step, A without load, B with the load.

    Returns (a, out_a, out_b). When ``base`` is ``(p, snap)``, both runs branch
    from ``snap`` (used for settled L5 in B3-3/B3-4).
    """
    if base is None:
        a, b = _plant(level, dt=dt), _plant(level, dt=dt)
        b.set_external_load(force=force, moment=moment, point=point, ramp_s=0.0)
        a.step(COAST)
        b.step(COAST)
        return (_chan(b, chan) - _chan(a, chan)) / dt, _sess(a).output(), _sess(b).output()
    p, snap = base
    s = _sess(p)
    s.restore(snap)
    p.clear_external_load(ramp_s=0.0)
    p.step(COAST)
    xa, out_a = _chan(p, chan), s.output()
    s.restore(snap)
    p.set_external_load(force=force, moment=moment, point=point, ramp_s=0.0)
    p.step(COAST)
    xb, out_b = _chan(p, chan), s.output()
    return (xb - xa) / dt, out_a, out_b


def _branch_response(level, k, base=None, dt=SUB):
    """Snapshot-branch first-substep response D at tick k of a Fy ramp run."""
    if base is None:
        p = _plant(level, dt=dt)
        s = _sess(p)
    else:
        p, snap0 = base
        s = _sess(p)
        s.restore(snap0)
        p.clear_external_load(ramp_s=0.0)
    p.set_external_load(force=(0.0, 1000.0, 0.0), moment=ZERO, point=ZERO, ramp_s=RAMP_S)
    for _ in range(k):
        p.step(COAST)
    snap = s.snapshot()
    v0 = _chan(p, "vy")
    p.step(COAST)
    a_on = (_chan(p, "vy") - v0) / dt
    s.restore(snap)
    p.clear_external_load(ramp_s=0.0)
    v0 = _chan(p, "vy")
    p.step(COAST)
    a_off = (_chan(p, "vy") - v0) / dt
    return a_on - a_off


def _r1(level):
    bad = []
    base = None
    dt = SUB_L5 if level == "L5" else SUB
    ramp_tol = dt / RAMP_S
    cases = [(c, R1_TOL_PLANAR) for c in R1_PLANAR]
    if level == "L3":
        cases += [(c, R1_TOL_SPATIAL) for c in R1_SPATIAL_L3]
    elif level == "L5":
        p5, snap5, m_cfg = _settled_l5_plant(dt=dt)
        base = (p5, snap5)
        r1_spatial_l5 = (
            ("Fz", (0.0, 0.0, -2000.0), ZERO, ZERO, "vz", -2000.0 / m_cfg),
            ("Mx", ZERO, (500.0, 0.0, 0.0), ZERO, "p", 500.0 / IXX),
            ("My", ZERO, (0.0, 500.0, 0.0), ZERO, "q", 500.0 / IYY),
        )
        cases += [(c, R1_TOL_SPATIAL) for c in r1_spatial_l5]
    for (lab, f, m, pt, ch, exp), tol in cases:
        a, out_a, out_b = _first_substep(level, f, m, pt, ch, base=base, dt=dt)
        rel = a / exp - 1.0
        print(f"  R1 {level} {lab:6s} a={a:+.6f} exp={exp:+.6f} rel={rel * 100:+.4f}% (<= {tol * 100:.0f} %)",
              flush=True)
        if level == "L3" and lab == "Fz":
            daz = float(out_b.az) - float(out_a.az)
            rel_az = daz / exp - 1.0
            print(f"  INFO R1 L3 Fz cross-check output.az: daz={daz:+.6f} exp={exp:+.6f} "
                  f"rel={rel_az * 100:+.4f}%", flush=True)
        if level == "L5":
            sfz = float(sum(out_a.Fz))
            w = float(base[0]._vp.mass) * G
            assert sfz > 0.0 and abs(sfz - w) <= L5_SETTLE_BAND * w, (
                f"R1 L5 {lab}: base sumFz={sfz:.2f}N outside m*g +- 5% ({w:.2f}N)"
            )
        if not abs(rel) <= tol:
            bad.append((lab, round(rel, 6)))
    k1, k3 = int(round(0.1 / dt)), int(round(0.3 / dt))
    d1 = _branch_response(level, k1, base=base, dt=dt)
    d3 = _branch_response(level, k3, base=base, dt=dt)
    frac = d1 / d3
    print(f"  R1 {level} ramp D(0.1)={d1:+.6f} D(0.3)={d3:+.6f} frac={frac:.6f} (|frac-0.5| <= {ramp_tol})",
          flush=True)
    if not abs(frac - 0.5) <= ramp_tol:
        bad.append(("ramp", round(frac, 6)))
    assert not bad, f"R1 {level}: {bad}"


def test_r1_external_L1():
    _r1("L1")


def test_r1_external_L2():
    _r1("L2")


def test_r1_external_L3():
    _r1("L3")


def test_r1_external_L5():
    _r1("L5")


# ---------------------------------------------------------------- R2
R2_POS_TOL, R2_YAW_TOL = 2e-3, 2e-4   # [m], [rad]
T_IMP_TICK, N_TICKS = int(round(1.0 / SUB)), int(round(3.0 / SUB))
R2_CASES = (  # (label, state field, delta, impulse force, impulse moment)
    ("dvy", "vy", 0.5, (0.0, M * 0.5 / SUB, 0.0), ZERO),
    ("dr", "r", 0.1, ZERO, (0.0, 0.0, IZZ * 0.1 / SUB)),
)
_BLOB_SLOT = {"vy": 2 + 8, "r": 2 + 12}   # format header (2) + put_state order


def _traj(p, hook):
    """Run N_TICKS coast steps; ``hook(p)`` runs before the step at T_IMP_TICK."""
    out = []
    for k in range(N_TICKS):
        if k == T_IMP_TICK:
            hook(p)
        o = p.step(COAST)
        out.append((o["X"], o["Y"], o["psi"]))
    return out


def _max_diff(t1, t2):
    dp = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(t1, t2))
    dy = max(abs(a[2] - b[2]) for a, b in zip(t1, t2))
    return dp, dy


def _r2(level):
    bad = []
    for lab, field, d, f, m in R2_CASES:
        def ga(p, field=field, d=d):
            cur = p.get_state()[field]
            p.set_state(**{field: cur + d})

        def na(p, f=f, m=m):
            p.set_external_load(force=f, moment=m, point=ZERO, ramp_s=0.0)

        t_ga = _traj(_plant(level), ga)
        p = _plant(level)
        out = []
        for k in range(N_TICKS):
            if k == T_IMP_TICK:
                na(p)
            o = p.step(COAST)
            if k == T_IMP_TICK:
                p.clear_external_load(ramp_s=0.0)
            out.append((o["X"], o["Y"], o["psi"]))
        dp, dy = _max_diff(t_ga, out)
        print(f"  R2 {level} {lab} max|dXY|={dp:.3e} m (<= {R2_POS_TOL}) max|dpsi|={dy:.3e} rad "
              f"(<= {R2_YAW_TOL})", flush=True)
        if not (dp <= R2_POS_TOL and dy <= R2_YAW_TOL):
            bad.append((lab, dp, dy))
    assert not bad, f"R2 {level}: {bad}"


def test_r2_equivalence_L2():
    _r2("L2")


def test_r2_equivalence_L3():
    _r2("L3")


def _blob_kick(field, d):
    """Hook: add d to the true-state slot of the snapshot blob and restore."""
    def hook(p):
        s = _sess(p)
        snap = s.snapshot()
        data = list(snap.data)
        slot = _BLOB_SLOT[field]
        st = s.state()
        ref = float(st.velocity[1]) if field == "vy" else float(st.angular_velocity[2])
        assert data[slot] == ref, f"blob slot {slot} != state {field}"
        data[slot] += d
        snap.data = data
        s.restore(snap)
    return hook


def test_r2_negative_controls():
    """(ga) with d vs (ga) with 0.9*d must exceed the R2 lines (discrimination)."""
    bad = []
    for level in ("L2", "L3"):
        for lab, field, d, _f, _m in R2_CASES:
            t_full = _traj(_plant(level), _blob_kick(field, d))
            t_90 = _traj(_plant(level), _blob_kick(field, 0.9 * d))
            dp, dy = _max_diff(t_full, t_90)
            need = dp > R2_POS_TOL if field == "vy" else dy > R2_YAW_TOL
            print(f"  R2-NC {level} {lab} d vs 0.9d: max|dXY|={dp:.3e} m max|dpsi|={dy:.3e} rad "
                  f"-> {'discriminates' if need else 'NO DISCRIMINATION'}", flush=True)
            if not need:
                bad.append((level, lab, dp, dy))
        t0a = _traj(_plant(level), lambda p: None)
        t0b = _traj(_plant(level), lambda p: None)
        print(f"  INFO {level} twin without load max diff = {_max_diff(t0a, t0b)}", flush=True)
    assert not bad, f"R2 negative control has no discrimination: {bad}"


# ---------------------------------------------------------------- R5
_WHEELS = ("FL", "FR", "RL", "RR")
_LISTS = ("wheel_spin", "susp_compression", "susp_velocity")
_SCALARS = ("X", "Y", "Z", "vx", "vy", "vz", "p", "q", "r", "rack_travel", "rack_velocity")
_ANGLES = ("roll", "pitch", "psi")
R5_ANGLE_TOL = 1e-12   # [rad] PO E1 decision (mail 6404ac28)
R5_ANGLE_SEQ = (       # avoids gimbal lock (pitch +-pi/2), exercises +-pi boundary
    ("psi", 3.1),
    ("roll", 0.031),
    ("pitch", -0.017),
    ("psi", -3.1),
)
_QUAT_SLOTS = (2 + 3, 2 + 4, 2 + 5, 2 + 6)   # format header (2) + qw, qx, qy, qz


def _quat_from_euler_zyx(roll, pitch, yaw):
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _euler_from_quat_zyx(qw, qx, qy, qz):
    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    psi = math.atan2(siny, cosy)
    return {"roll": roll, "pitch": pitch, "psi": psi}


def _ang_diff(a, b):
    """Shortest signed angular difference a - b in (-pi, pi]."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _check_angle_writes(getter, setter, tag):
    """Check E1 numeric verdict for roll/pitch/psi writes; return list of failures."""
    bad = []
    for ang, v in R5_ANGLE_SEQ:
        before = getter()
        setter(ang, v)
        after = getter()
        err_self = abs(_ang_diff(after[ang], v))
        err_others = {o: abs(_ang_diff(after[o], before[o])) for o in _ANGLES if o != ang}
        max_other = max(err_others.values())
        print(f"  R5 {tag} angle {ang:5s}={v:+.3f} rad: |err_self|={err_self:.3e} "
              f"max|err_other|={max_other:.3e} (<= {R5_ANGLE_TOL:.0e})", flush=True)
        if not (err_self <= R5_ANGLE_TOL and max_other <= R5_ANGLE_TOL):
            bad.append((ang, v, err_self, err_others))
    return bad


def _blob_value(p, name):
    """True-state blob slot named ``name`` via vdsim.state_field_names()."""
    names = list(vdsim.state_field_names())
    return float(_sess(p).snapshot().data[2 + names.index(name)])


def _r5(level):
    p = _plant(level)
    for _ in range(5):
        p.step(COAST)
    names = list(vdsim.state_field_names())
    assert len(names) == 51 and names[:3] == ["X", "Y", "Z"] and names[-1] == "rack_velocity", names

    bad = []
    writes = [(k, 0.1357 * (i + 1)) for i, k in enumerate(_SCALARS)]
    for name, v in writes:
        before = p.get_state()
        p.set_state(**{name: v})
        after = p.get_state()
        got, blob = after[name], _blob_value(p, name)
        others = [k for k in before if k != name and after[k] != before[k]]
        if not (got == v and blob == v and not others):
            bad.append((name, got == v, blob == v, others))
    for i, name in enumerate(_LISTS):
        v = [0.21 * (i + 1) + 0.03 * w for w in range(4)]
        before = p.get_state()
        p.set_state(**{name: v})
        after = p.get_state()
        got = after[name]
        blob = [_blob_value(p, f"{name}_{w}") for w in _WHEELS]
        others = [k for k in before if k != name and after[k] != before[k]]
        if not (got == v and blob == v and not others):
            bad.append((name, i, got == v, blob == v, others))
    for badname in ("no_such_field", "unsprung_pos"):
        snap = p.get_state()
        try:
            p.set_state(**{badname: 1.0})
            bad.append((badname, "no KeyError"))
        except KeyError:
            pass
        if p.get_state() != snap:
            bad.append((badname, "state changed after KeyError"))
    s = _sess(p)
    sd, pd = s.state_dict(), p.get_state()
    shared = [k for k in pd if k in sd and sd[k] != pd[k]]
    if shared:
        bad.append(("state_dict != get_state", shared))
    s.set_state_fields({"vy": 0.4242})
    if not (p.get_state()["vy"] == 0.4242 and _blob_value(p, "vy") == 0.4242):
        bad.append(("set_state_fields", "vy"))
    bad += _check_angle_writes(
        p.get_state,
        lambda ang, v: p.set_state(**{ang: v}),
        level,
    )
    print(f"  R5 {level}: {len(writes)} scalar/list writes + {len(R5_ANGLE_SEQ)} angle writes checked, bad={bad}",
          flush=True)
    assert not bad, f"R5 {level}: {bad}"


def test_r5_angle_negative_controls():
    """Deliberate bug (zeroing the other two angles on write) must fail the E1 check."""
    bad_nc = []
    for level in ("L2", "L3"):
        p = _plant(level)
        s = _sess(p)

        def blob_angles(sess=s):
            d = sess.snapshot().data
            return _euler_from_quat_zyx(d[_QUAT_SLOTS[0]], d[_QUAT_SLOTS[1]],
                                        d[_QUAT_SLOTS[2]], d[_QUAT_SLOTS[3]])

        def buggy_zero_others(ang, v, sess=s):
            snap = sess.snapshot()
            data = list(snap.data)
            e = {"roll": 0.0, "pitch": 0.0, "psi": 0.0}
            e[ang] = v
            q = _quat_from_euler_zyx(e["roll"], e["pitch"], e["psi"])
            for slot, qv in zip(_QUAT_SLOTS, q):
                data[slot] = qv
            snap.data = data
            sess.restore(snap)

        caught = _check_angle_writes(blob_angles, buggy_zero_others, f"NC-bug-{level}")
        caught_angs = {c[0] for c in caught}
        print(f"  R5-E1-NC {level} deliberate zero-others bug caught={len(caught)} ({sorted(caught_angs)})",
              flush=True)
        if not {"roll", "pitch", "psi"}.issubset(caught_angs):
            bad_nc.append((level, caught_angs))
    assert not bad_nc, f"R5 angle negative control missed deliberate bug: {bad_nc}"


def test_r5_named_state_L2():
    _r5("L2")


def test_r5_named_state_L3():
    _r5("L3")


def test_r5_named_state_L5():
    _r5("L5")


# ---------------------------------------------------------------- H3
def _h3_level(level, bad):
    rejected = (
        ("Fz", (0.0, 0.0, 100.0), ZERO, ZERO),
        ("Mx", ZERO, (10.0, 0.0, 0.0), ZERO),
        ("My", ZERO, (0.0, 10.0, 0.0), ZERO),
        ("point z", (100.0, 0.0, 0.0), ZERO, (0.0, 0.0, 0.5)),
    )
    for lab, f, m, pt in rejected:
        a, b = _plant(level), _plant(level)
        try:
            b.set_external_load(force=f, moment=m, point=pt, ramp_s=0.0)
            bad.append((level, lab, "accepted"))
            continue
        except ValueError:
            pass
        ta = [a.step(COAST) for _ in range(3)]
        tb = [b.step(COAST) for _ in range(3)]
        if [(o["X"], o["vx"], o["vy"], o["r"]) for o in ta] != [(o["X"], o["vx"], o["vy"], o["r"]) for o in tb]:
            bad.append((level, lab, "state changed after rejection"))


def test_h3_rejects():
    bad = []
    for level in ("L1", "L2"):
        _h3_level(level, bad)
    ref = _plant("L2")
    vp, tp = ref._vp, ref._ts   # the same vehicle and tyre the plant built
    ks = vdsim.make_sim_session(vp, tp, "L0")
    try:
        ks.set_external_load((100.0, 0.0, 0.0), ZERO, ZERO, 0.0)
        bad.append(("L0", "accepted"))
    except ValueError:
        pass
    for level in ("L3", "L5"):
        p = _plant(level)
        try:
            p.set_external_load(force=(10.0, 20.0, -30.0), moment=(1.0, 2.0, 3.0), point=(0.1, 0.0, 0.2))
        except Exception as e:  # noqa: BLE001
            bad.append((level, "six components rejected", repr(e)))
    print(f"  H3 bad={bad}", flush=True)
    assert not bad, f"H3: {bad}"


# ---------------------------------------------------------------- runner
def main(argv):
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    if argv:
        tests = [t for t in tests if t[0] in argv]
    failed = []
    for n, f in tests:
        try:
            f()
            print(f"PASS {n}", flush=True)
        except Exception:  # noqa: BLE001
            print(f"FAIL {n}", flush=True)
            traceback.print_exc()
            failed.append(n)
    print(f"{len(tests) - len(failed)}/{len(tests)} passed; failed={failed}", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
