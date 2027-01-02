#!/usr/bin/env python3
"""0.9.1 Plant API PR-A judgement tests (work order 61, S1 definition).

R1b force input gain, R1c L5 accel path, R3 steady-turn start and steer0,
R4 wheel mu reading, R6 provenance header, A1 public names.

Every number here is a PO-fixed value of the S1 definition document
(``definition_s1.md``, sha256 frozen before the first measurement). Do not
edit a number to make a run pass; a miss is a stop-and-report.

Negative control: ``VDSIM_091_SITE=<dir>`` runs the same file against a
pre-fix install in ``<dir>`` (v0.9.0 wheel). R1b at L1/L5, R1c and R4 must
fail there; the new-API tests fail for lack of the API.
"""
import hashlib
import json
import math
import os
import sys
import tempfile
import traceback
import zipfile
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

DT, SUB = 0.01, 5e-4
SEDAN = "generic_sedan.yaml"

# Private preset root for the test's own vehicle variants (unique stems).
_TMP = Path(tempfile.mkdtemp(prefix="vdsim091_"))
(_TMP / "vehicles").mkdir()
os.environ["VDSIM_PRIVATE_CONFIGS"] = str(_TMP)


def _sedan_path() -> Path:
    """Path of the shipped generic_sedan.yaml (this build's preset root)."""
    return Path(vdsim_plant.resolve_vehicle_config(SEDAN))


def _variant(stem, edit):
    """Write ``<tmp>/vehicles/<stem>.yaml`` = generic_sedan.yaml after ``edit``.

    :param stem: file stem, unique to this test.
    :param edit: ``list[str] -> list[str]`` on the source lines.
    :returns: ``(path, source_lines, edited_lines)``.
    """
    src = _sedan_path().read_text().splitlines()
    out = edit(list(src))
    p = _TMP / "vehicles" / f"{stem}.yaml"
    p.write_text("\n".join(out) + "\n")
    return p, src, out


def _vehicle_b() -> str:
    """Vehicle B: generic_sedan with max_motor_torque 600, max_brake_torque 4000 only."""
    def ed(lines):
        res = []
        for ln in lines:
            if ln.startswith("max_motor_torque:"):
                ln = "max_motor_torque: 600.0"
            elif ln.startswith("max_brake_torque:"):
                ln = "max_brake_torque: 4000.0"
            res.append(ln)
        return res
    p, src, out = _variant("t091_sedan_gain", ed)
    assert len(src) == len(out) and sum(a != b for a, b in zip(src, out)) == 2
    return str(p)


# ---------------------------------------------------------------- R1b / R1c
M_EFF = {"L1": 1601.04, "L2": 1641.04, "L3": 1641.04, "L5": 1641.04}  # [kg]
R1B_TOL = 0.02
R1B_CASES = (("A", 1500.0), ("A", -1500.0), ("A", 2500.0), ("B", 750.0), ("B", -1500.0))
R1C_TOL = 0.02


def _accel(cfg, level, u1, mode="force"):
    """S0b method: vx0 10 m/s straight, u[1] held 150 steps; (vx[149]-vx[49])/1 s."""
    p = VDSimPlant(config=cfg, level=level, control_dt=DT, substep_dt=SUB, longitudinal=mode)
    p.reset([0.0, 0.0, 0.0, 10.0, 0.0, 0.0])
    v = [p.step([0.0, u1])["vx"] for _ in range(150)]
    return (v[149] - v[49]) / 1.0


def _r1b(level):
    cfgs = {"A": SEDAN, "B": _vehicle_b()}
    coast = {k: _accel(c, level, 0.0) for k, c in cfgs.items()}
    bad = []
    for veh, fx in R1B_CASES:
        a = _accel(cfgs[veh], level, fx) - coast[veh]
        rel = a / (fx / M_EFF[level]) - 1.0
        print(f"  R1b {level} {veh}{fx:+.0f} a={a:+.5f} m/s^2 rel={rel * 100:+.3f}%", flush=True)
        if not abs(rel) <= R1B_TOL:
            bad.append((veh, fx, round(rel, 5)))
    assert not bad, f"R1b {level}: |a/(Fx/m_eff)-1| > 2 %: {bad}"


def test_r1b_force_gain_L1():
    _r1b("L1")


def test_r1b_force_gain_L2():
    _r1b("L2")


def test_r1b_force_gain_L3():
    _r1b("L3")


def test_r1b_force_gain_L5():
    _r1b("L5")


def test_r1c_l5_accel_path():
    a = {lv: _accel(SEDAN, lv, 1.0, mode="accel") for lv in ("L2", "L3", "L5")}
    ref = 0.5 * (a["L2"] + a["L3"])
    rel = a["L5"] / ref - 1.0
    print(f"  R1c a_L2={a['L2']:.5f} a_L3={a['L3']:.5f} a_L5={a['L5']:.5f} "
          f"rel={rel * 100:+.3f}%  INFO mean(L2,L3)/target={ref / 1.0:.4f}", flush=True)
    assert abs(rel) <= R1C_TOL, f"R1c: |a_L5/mean(a_L2,a_L3)-1| = {rel:.5f} > 2 %"


# ---------------------------------------------------------------- R3
R3_RADIUS = 40.0          # [m]
R3_MUS = (0.3, 0.9)
GA_TOL = math.radians(0.1)
NA_R, NA_VY = 0.01, 0.01  # relative, [m/s]
DA_TOL = 1e-12
ADHESION_DEG = 0.01
_REF = {}


def _v(mu):
    return math.sqrt(0.7 * mu * 9.81 * R3_RADIUS)


def _plant(level, mu, **kw):
    return VDSimPlant(config=SEDAN, level=level, control_dt=DT, substep_dt=SUB,
                      base_mu=mu, **kw)


def _reference(level, mu):
    """Independent 60 s closed-loop settle on R 40 m (speed PI + yaw-rate PI).

    Returns the mean of the last 2 s: vx, vy, r, per-wheel alpha, steer, fx.
    """
    key = (level, mu)
    if key in _REF:
        return _REF[key]
    v = _v(mu)
    rt = v / R3_RADIUS
    p = _plant(level, mu)
    for i in range(4):
        assert p._ts.wheel[i].lugre.enabled is False, "plant is expected to run LuGre off"
    o = p.reset([0.0, 0.0, 0.0, v, 0.0, rt])
    wb = p._vp.cg_to_front + p._vp.cg_to_rear
    m = p._vp.mass
    iv = ir = 0.0
    hist = []
    for _ in range(6000):
        ev = v - math.hypot(o["vx"], o["vy"])
        er = rt - o["r"]
        iv += ev * DT
        ir += er * DT
        d = wb / R3_RADIUS + 0.5 * er + 0.5 * ir
        fx = m * (1.0 * ev + 0.3 * iv)
        o = p.step([d, fx])
        hist.append((o["vx"], o["vy"], o["r"], [w["alpha"] for w in o["wheel"]], d, fx))
    last = hist[-200:]
    n = float(len(last))
    ref = {
        "vx": sum(h[0] for h in last) / n,
        "vy": sum(h[1] for h in last) / n,
        "r": sum(h[2] for h in last) / n,
        "alpha": [sum(h[3][i] for h in last) / n for i in range(4)],
        "steer": sum(h[4] for h in last) / n,
        "fx": sum(h[5] for h in last) / n,
    }
    if mu == 0.3:
        small = [a for a in ref["alpha"] if abs(math.degrees(a)) < ADHESION_DEG]
        assert not small, (f"STOP: reference slip angle below {ADHESION_DEG} deg at mu 0.3 "
                           f"({level}); adhesion region, slip comparison meaningless")
    print(f"  R3 ref {level} mu={mu} v={v:.4f} r={ref['r']:.6f} vy={ref['vy']:+.5f} "
          f"alpha_deg={[round(math.degrees(a), 4) for a in ref['alpha']]} "
          f"steer={ref['steer']:.6f} fx={ref['fx']:.2f}", flush=True)
    _REF[key] = ref
    return ref


def _r3(level):
    for mu in R3_MUS:
        ref = _reference(level, mu)
        p = _plant(level, mu)
        o = p.reset(None, steady_turn={"v": _v(mu), "radius": R3_RADIUS})
        ga = max(abs(o["wheel"][i]["alpha"] - ref["alpha"][i]) for i in range(4))
        info = p.steady_turn_info()
        r0, vy0 = o["r"], o["vy"]
        dr = dvy = 0.0
        for _ in range(100):
            s = p.step([info["steer_ss"], info["fx_ss"]])
            dr = max(dr, abs(s["r"] - r0) / abs(r0))
            dvy = max(dvy, abs(s["vy"] - vy0))
        print(f"  R3 {level} mu={mu} ga={math.degrees(ga):.5f} deg na_r={dr * 100:.4f}% "
              f"na_vy={dvy:.6f} m/s steer_ss={info['steer_ss']:.6f} fx_ss={info['fx_ss']:.2f}",
              flush=True)
        assert ga <= GA_TOL, f"R3(ga) {level} mu={mu}: {math.degrees(ga):.5f} deg > 0.1"
        assert dr <= NA_R, f"R3(na) {level} mu={mu}: |r-r0|/r0 {dr:.5f} > 1 %"
        assert dvy <= NA_VY, f"R3(na) {level} mu={mu}: |vy-vy0| {dvy:.5f} > 0.01 m/s"


def test_r3_steady_turn_L1():
    _r3("L1")


def test_r3_steady_turn_L2():
    _r3("L2")


def test_r3_steady_turn_L3():
    _r3("L3")


def _steer_series(level, steer0):
    p = _plant(level, 0.9, actuator={"steer": {"dead_time_s": 0.1}})
    if steer0 is None:
        p.reset([0.0, 0.0, 0.0, 10.0, 0.0, 0.0])
    else:
        p.reset([0.0, 0.0, 0.0, 10.0, 0.0, 0.0], steer0=steer0)
    out = []
    for _ in range(100):
        p.step([0.05, 0.0])
        out.append(p._sess.output().steer_applied)
    return out


def _r3_da(level):
    got = _steer_series(level, 0.05)
    worst = max(abs(x - 0.05) for x in got)
    print(f"  R3(da) {level} max|steer_applied-0.05| over 1 s = {worst:.3e}", flush=True)
    assert worst <= DA_TOL, f"R3(da) {level}: {worst:.3e} > 1e-12"


def test_r3_steer0_L1():
    _r3_da("L1")


def test_r3_steer0_L2():
    _r3_da("L2")


def test_r3_steer0_L3():
    _r3_da("L3")


def test_r3_negative_controls():
    """Discrimination: without steady_turn / steer0 the R3 checks must fail.

    Definition v2 (PO mail 977e2376). Same plant and tyre setting as the
    judgement. Start = state0 (vx = v, vy = 0, r = v/R) through a plain
    reset (no steady_turn), reference steer and fx applied.
      (ga) at mu 0.3, the largest wheel slip-angle miss vs the reference
           after the first control step must exceed 0.1 deg. L1, L2, L3 each.
      (na) at mu 0.3, the same start held 1 s (100 steps) with the reference
           steer and fx: max|r - r0|/r0 > 1 % or max|vy - vy0| > 0.01 m/s.
           r0 = v/R and vy0 = 0 are the state0 values (the reset observation
           of a plain reset is the zeroed output buffer). L1, L2, L3 each.
      mu 0.9 of both is printed as info.
    Info only (supplement 1): the v1 control (reference vx, vy, r and steer)
    (ga) miss after one step at every level, and at L3 its (na) values.
    (da) without steer0 the first applied steer must differ from 0.05 rad.
    Every level is run and printed before the verdict; any required miss
    means no discrimination -> stop and report (no further change).
    """
    miss = []
    for level in ("L1", "L2", "L3"):
        for mu in R3_MUS:
            ref = _reference(level, mu)
            v = _v(mu)
            r0, vy0 = v / R3_RADIUS, 0.0
            p = _plant(level, mu)
            p.reset([0.0, 0.0, 0.0, v, vy0, r0])
            dr = dvy = 0.0
            g1 = None
            for k in range(100):
                s = p.step([ref["steer"], ref["fx"]])
                if k == 0:
                    g1 = max(abs(s["wheel"][i]["alpha"] - ref["alpha"][i]) for i in range(4))
                dr = max(dr, abs(s["r"] - r0) / abs(r0))
                dvy = max(dvy, abs(s["vy"] - vy0))
            ga_ok = g1 > GA_TOL
            na_ok = dr > NA_R or dvy > NA_VY
            tag = "REQ" if mu == 0.3 else "INFO"
            print(f"  NC2 {tag} {level} mu={mu} (ga) miss_step1={math.degrees(g1):.5f} deg "
                  f"{'disc' if ga_ok else 'NO-DISC'} | (na) max|r-r0|/r0={dr * 100:.4f}% "
                  f"max|vy-vy0|={dvy:.6f} m/s {'disc' if na_ok else 'NO-DISC'}", flush=True)
            if mu == 0.3:
                if not ga_ok:
                    miss.append(f"(ga) {level} {math.degrees(g1):.5f} deg")
                if not na_ok:
                    miss.append(f"(na) {level} {dr * 100:.4f}% / {dvy:.6f} m/s")
            # supplement 1 (info): v1 control, reference vx, vy, r and steer
            q = _plant(level, mu)
            q.reset([0.0, 0.0, 0.0, ref["vx"], ref["vy"], ref["r"]])
            e_dr = e_dvy = 0.0
            e_g1 = None
            n_hold = 100 if level == "L3" else 1
            for k in range(n_hold):
                s = q.step([ref["steer"], ref["fx"]])
                if k == 0:
                    e_g1 = max(abs(s["wheel"][i]["alpha"] - ref["alpha"][i]) for i in range(4))
                e_dr = max(e_dr, abs(s["r"] - ref["r"]) / abs(ref["r"]))
                e_dvy = max(e_dvy, abs(s["vy"] - ref["vy"]))
            extra = (f" | (na) max|r-r_ref|/r_ref={e_dr * 100:.4f}% max|vy-vy_ref|={e_dvy:.6f} m/s"
                     if level == "L3" else "")
            print(f"  NC1-INFO {level} mu={mu} (ga) miss_step1={math.degrees(e_g1):.5f} deg{extra}",
                  flush=True)
        first = _steer_series(level, None)[0]
        print(f"  NC(da) {level} first steer_applied without steer0 = {first!r}", flush=True)
        if abs(first - 0.05) <= DA_TOL:
            miss.append(f"(da) {level} {first!r}")
    assert not miss, f"STOP NC2: no discrimination in {miss}"


def test_r3_rejects():
    """ay above mu*g and a settle timeout are ValueError, not a silent start."""
    p = _plant("L2", 0.3)
    v_hi = math.sqrt(1.2 * 0.3 * 9.81 * R3_RADIUS)
    for spec in ({"v": v_hi, "radius": R3_RADIUS},
                 {"v": _v(0.3), "radius": R3_RADIUS, "settle_max_s": 0.5}):
        try:
            p.reset(None, steady_turn=spec)
        except ValueError as e:
            print(f"  R3 reject {spec}: ValueError {e}", flush=True)
        else:
            raise AssertionError(f"R3 reject: no ValueError for {spec}")


# ---------------------------------------------------------------- R4
R4_TOL = 1e-12
R4_CASES = (("base", None, 0.6),
            ("inside", [(-50.0, 50.0, 0.3)], 0.3),
            ("outside", [(100.0, 200.0, 0.3)], 0.6))


def _r4(level):
    bad = []
    for name, fmap, want in R4_CASES:
        p = _plant(level, 0.6, friction_map=fmap)
        o = p.reset([0.0, 0.0, 0.0, 10.0, 0.0, 0.0])
        mu0 = [w["mu"] for w in o["wheel"]]
        wm = list(p.wheel_mu()) if hasattr(p, "wheel_mu") else None
        for _ in range(10):
            o = p.step([0.02, 0.0])
        mu1 = [w["mu"] for w in o["wheel"]]
        pk1 = [w["mu_peak"] for w in o["wheel"]]
        print(f"  R4 {level} {name} want={want} reset={mu0} step10={mu1} peak10={pk1}", flush=True)
        if any(abs(m - want) > R4_TOL for m in mu0):
            bad.append((name, "reset", mu0))
        if wm != mu0:
            bad.append((name, "wheel_mu()", wm if wm is not None else "missing"))
        if any(abs(m - want) > R4_TOL for m in mu1):
            bad.append((name, "step", mu1))
        if not all(math.isfinite(x) and x > 0.0 for x in pk1):
            bad.append((name, "mu_peak", pk1))
    assert not bad, f"R4 {level}: {bad}"


def test_r4_wheel_mu_L1():
    _r4("L1")


def test_r4_wheel_mu_L2():
    _r4("L2")


def test_r4_wheel_mu_L3():
    _r4("L3")


def test_r4_wheel_mu_L5():
    _r4("L5")


# ---------------------------------------------------------------- R6
def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _canon(path):
    import yaml
    data = yaml.safe_load(Path(path).read_text())
    blob = json.dumps(data, sort_keys=True, separators=(",", ":"), ensure_ascii=True)
    return hashlib.sha256(blob.encode("utf-8")).hexdigest()


def test_r6_provenance():
    ph = vdsim_plant.provenance_header
    base = _sedan_path()
    h = ph(str(base), "L2")
    for k in ("vdsim_version", "vdsim_git_sha", "level", "vehicle", "tire"):
        assert k in h, f"R6: field {k} missing"
    assert h["level"] == "L2"
    assert h["vdsim_version"] == vdsim.__version__
    assert h["vdsim_git_sha"] == getattr(vdsim, "__git_sha__", None)
    for k in ("vehicle", "tire"):
        assert {"path", "sha256_raw", "sha256_canonical"} <= set(h[k]), (k, h[k])
        assert h[k]["sha256_raw"] == _sha(h[k]["path"])
        assert h[k]["sha256_canonical"] == _canon(h[k]["path"])
    assert Path(h["vehicle"]["path"]).resolve() == base.resolve()

    pc, _, _ = _variant("t091_comment", lambda ls: ["# provenance test: comment only"] + ls)
    hc = ph(str(pc), "L2")
    assert hc["vehicle"]["sha256_raw"] != h["vehicle"]["sha256_raw"]
    assert hc["vehicle"]["sha256_canonical"] == h["vehicle"]["sha256_canonical"]

    def one_value(ls):
        return ["mass: 1501.0" if ln.startswith("mass:") else ln for ln in ls]
    pv, src, out = _variant("t091_mass", one_value)
    assert sum(a != b for a, b in zip(src, out)) == 1
    hv = ph(str(pv), "L2")
    assert hv["vehicle"]["sha256_canonical"] != h["vehicle"]["sha256_canonical"]

    p = _plant("L2", 0.9)
    prov = p.provenance()
    for k, val in ph(str(p._vp_path), "L2").items():
        assert prov.get(k) == val, (k, prov.get(k), val)

    path = _TMP / "r6.vdtrace"
    p.enable_trace(str(path))
    p.reset([0.0, 0.0, 0.0, 10.0, 0.0, 0.0])
    for _ in range(5):
        p.step([0.0, 0.0])
    p.finalize_trace()
    with zipfile.ZipFile(path) as zf:
        man = json.loads(zf.read("manifest.json"))
    src_rec = man["repro"].get("sources")
    assert src_rec == json.loads(json.dumps(ph(str(p._vp_path), "L2"))), src_rec
    print(f"  R6 vehicle canon={h['vehicle']['sha256_canonical'][:12]} "
          f"tire canon={h['tire']['sha256_canonical'][:12]} manifest repro.sources ok", flush=True)


# ---------------------------------------------------------------- A1
def test_a1_public_names():
    vp = vdsim_plant
    assert vp.fx_to_cmdl1 is vp._fx_to_cmdl1
    assert vp.obs_from_output is vp._obs_from_output
    assert vp.load_tire_setup_for_vehicle is vp._load_tire_setup_for_vehicle
    p = _plant("L2", 0.9)
    assert p.session is p._sess
    try:
        p.session = None
    except AttributeError:
        pass
    else:
        raise AssertionError("VDSimPlant.session must be read-only")


if __name__ == "__main__":
    only = set(sys.argv[1:])
    fails = []
    n = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn) and (not only or name in only):
            n += 1
            try:
                fn()
                print("PASS", name, flush=True)
            except Exception as e:  # report every test, then exit non-zero
                fails.append(name)
                print("FAIL", name, f"{type(e).__name__}: {e}", flush=True)
                traceback.print_exc(limit=2)
    print(f"{n - len(fails)} passed, {len(fails)} failed: {fails}", flush=True)
    sys.exit(1 if fails else 0)
