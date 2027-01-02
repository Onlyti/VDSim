# VDSim validation & credibility

> **v0.6.2+ experimental / pre-release.** The claims below rest on open evidence
> (analytic + ISO standard + cross-model/cross-tool self-consistency). There is
> no published cross-validation against a commercial reference on real-vehicle
> data — see "Honest limitations". Not for production use. Do **not** claim
> MF-Tyre product parity, published real-vehicle cross-val, Adams-validated KC
> numbers, or production sign-off (see `docs/ROADMAP.md` §13).

What "validated dynamics" means here, and how to reproduce every claim. VDSim is
validated on four layers that need no proprietary data; the honest limits are in
the last section.

## At a glance — validated / not yet

| Validated (open, reproducible) | NOT yet validated |
|---|---|
| L1–L3 dynamics vs analytic (linear-bicycle yaw, drag coast, weight transfer) | Full-vehicle cross-validation vs CarMaker/CarSim/Adams on real-vehicle data (data confidential, not redistributable) |
| **Pure-slip tire force** (same public `.tir`, steady-state pure slip only): vs Chrono Pac02 **~0.8%** — *not* full-vehicle/product parity | Full-vehicle commercial cross-val (CarMaker/CarSim/Adams on real-vehicle data); tire thermal/wear; transient beyond first-order relaxation |
| ISO 7401 step-steer / 4138 understeer / 3888-2 DLC — run + measured | — |
| L1↔L2↔L3 cross-model consistency where physics overlaps | Dependent axles (twist-beam / solid beam) — configs are stubs |
| FMI round-trip Δ=0 (machine precision); ISO 8608 PSD RMS per class | L3 unsprung lateral-transfer term (small) |
| Full suite: green in the canonical `validation` preset — the count is recorded only in the [currency block](#test-suite-currency) | — |
| Drivetrain engine inertia (open-diff carrier coupling) | — |
| **ISO step-steer signature gated in CI** (`ctest -R IsoBaseline`, sedan L2 LuGre) | DLC moose gate is a preset property, not a defect (see note) |

Note: ISO 3888-2 DLC@60 not meeting the 1.0 m gate is a default-preset
vehicle/controller property, not a sim defect (see "Notes on specific results").

## Verification vs validation

Two words are routinely conflated; this document keeps them apart.

- **Verification** — *does the code solve its equations correctly?* Checked against
  analytic solutions, independent solvers and ISO manoeuvres. Everything under
  "Validated (open, reproducible)" above is verification in this sense.
- **Validation** — *do those equations match a real vehicle?* Checked against measured
  vehicle data. VDSim has **not** published such a validation; see
  [Honest limitations](#honest-limitations-what-is-not-validated).

Agreement with a commercial tool on the same parameters is verification, not validation.

## How to read a VDSim result

1. **Which kind is it?** Verified (reference, analytic, ISO) or validated (measured
   vehicle data)? Each row of the benchmark matrix says which.
2. **Does it reproduce?** Re-run the stated command. If it does not reproduce, it is
   not a result.
3. **Which regime?** Sub-limit agreement does not transfer to the saturated region
   without separate evidence. Also check the rung's envelope in
   [Assumptions & limitations](ASSUMPTIONS.md).

## Validation tiers — bars fixed before the data is run

These tiers go beyond "the code is correct" to "the model matches reality". The
acceptance bars are written down now, before any run, so that they cannot be tuned to
the outcome. None of the tiers is complete.

| Tier | Reference | Metric and bar | Status |
|---|---|---|---|
| A — full vehicle vs a commercial reference | a commercial full-vehicle model over ISO 4138 / 7401 / 3888 | correlation > 0.7; Theil's U < 0.2; understeer-gradient match; Sprague-Geers magnitude / phase error | not run |
| B — full vehicle vs measured data, limit region | instrumented vehicle runs, same-input playback | trajectory, a_y and body-slip agreement in the limit region | not published; data not redistributable |
| C — tire force and moment | force-moment rig or measured lateral force vs slip | force-curve agreement over slip | not run |

## Test-suite currency

The suite count below is the only number in this document that is machine-checked
(`scripts/check_validation_currency.py`, run as the `validation_currency` ctest).
It records the **canonical configuration only** -- the `validation` CMake preset.
Counts measured in any other configuration are deliberately not recorded here, so
that one number cannot drift against another.

`commit:` is the sha of the tree that was *measured*; this document is a
descendant of it, so the gate accepts the recorded commit when it is that
sha or an ancestor of it. Ancestry alone is not enough: the registration
surface (`CMakePresets.json`, every `CMakeLists.txt`, `cmake/**`) has to
be unchanged between that sha and the measured tree, because those files
decide which tests exist. Test sources are outside that surface -- their
effect is caught by the passed/total comparison instead. `toolchain:` pins
the CMake that performed the
measurement -- a toolchain bump is a re-measurement trigger, so the new
version and the new numbers have to land in the same commit.

<!-- VALIDATION-CURRENCY BEGIN -->
```text
tests:    752/752
config:   cmake --preset validation && cmake --build --preset validation && ctest --preset validation
presets:  CMakePresets.json@c98fe5e64c842faaeb06598af46476f3507c18a6
toolchain: cmake 3.31.10
commit:   fb07d561662fee36d53db744590ecf443b5ea761
date:     2027-01-02
excluded: gui_v3_e2e (GUI v3 test group formally deferred -- VDSIM_BUILD_GUI_V3_TESTS=OFF)
excluded: gui_v3_api_smoke (GUI v3 test group formally deferred -- VDSIM_BUILD_GUI_V3_TESTS=OFF)
excluded: closedloop_wallclock_timing (label timing, excluded by the validation test preset: wall-clock S6/S7 verdicts depend on host load -- local low-load evidence in the work order 31 PR description)
```
<!-- VALIDATION-CURRENCY END -->

Pull-request CI runs its Debug jobs without the tests labelled `slow_debug`
(over 5 min in gcc Debug, listed in `cmake/slow_debug_labels.cmake`);
a full Debug run from an Ubuntu 22.04 container (glibc 2.35, gcc-11) is attached
to each pull-request head instead. Pushes to main and the release verification
run every test on GitHub. The record above is the canonical Release
configuration and does not depend on that label.

## Validation layers

1. **Analytic** — closed-form results the model must reproduce (linear bicycle
   yaw rate, drag-only coast decay, static/Newtonian weight transfer).
2. **ISO standard maneuvers** — ISO 7401 step-steer, ISO 4138 understeer
   gradient, ISO 3888-2 double-lane-change, run by `apps/validation`.
3. **Cross-model consistency** — the ladder (L1↔L2↔L3) must agree where the
   physics overlaps (steady-state transfer, planar motion).
4. **Cross-tool** — the exported FMU must reproduce the native run, and the
   road roughness must match the ISO 8608 spatial PSD.

## Benchmark matrix

| # | Property | Reference | Result | Tol | Reproduce |
|---|---|---|---|---|---|
| 1 | L1 steady yaw rate | linear bicycle model | within 10% (L,R turn) | 10% | `ctest -R BicycleSteadyState` |
| 2 | Zero-steer tracking | r=vy=Y=0 | <1e-6 / <1e-3 | — | `ctest -R ZeroSteerStraightLine` |
| 3 | Drag-only coast | v(t)=v0/(1+v0 k t) | within 5% | 5% | `ctest -R DragCoastMatchesAnalytical` |
| 4 | Brake decel | tire-limited | a_avg ≥ 2 m/s² , monotonic | — | `ctest -R BrakeStep` |
| 5 | Lateral weight transfer | m·a_y·h/T direction+sign | outer wheels gain | — | `ctest -R WeightTransfer` |
| 6 | L3 ↔ L2 planar | identical grip at steady state | divergence ~3e-6 | 1e-3 | `ctest -R PlanarMotionMatchesL2` |
| 7 | L3 attitude on slope | follows surface plane | 6° bank→5.98° roll | — | see ch06 §6.4 |
| 8 | ISO 7401 step-steer | transient shape | ψ̇_ss 30.3°/s, U 1.16 (+16% OS), a_y_ss 8.34 m/s² (0.85 g) | gated ±band | `ctest -R IsoBaseline` / `run_validation.py` |
| 9 | ISO 4138 understeer | sign + magnitude of K | K = +24.8 mrad/g (understeer), linear ≤4.0 m/s² | — | `run_validation.py` |
| 10 | ISO 3888-2 DLC | excursion/speed-loss metric | 1.18 m / 0.9 km/h (sedan: does not meet 1.0 m) | — | same runner |
| 11 | FMI round-trip | native VDSim | max \|Δvx\| = 0 (machine precision) | 1e-9 | `python3 fmi_export/test_roundtrip.py` |
| 12 | ISO 8608 roughness | PSD Gd(n)=Gd(n0)(n/n0)⁻² | RMS doubles/class: A 3.5, B 7.0, C 14.1, D 28 mm | 15% | `ctest -R Iso8608` |
| 13 | **MF2002 vs Chrono Pac02** (BSD-3, independent) | same public `.tir` | pure-long Fx ~0.8% + pure-lat Fy ~0.7% (Fz 2–6 kN, mean); combined cross-terms differ (rig-frame, reported) | 6% | `ctest -R ChronoPac02Parity` · `tools/tire_validation.py` |
| 14 | Control ladder (Lc1–Lc8 + split) | each level reaches target band | cruise/ax/yaw-rate/curvature + EPS torque verified | gated | `examples/control_ladder_demo.py` (ctest `control_ladder`) |
| 16 | **Effective rolling radius (Re) consistency** | reff-enabled tire, free-roll init via `free_roll_wheel_spin` | first-step \|κ\|<5e-4, no phantom Fx (L1/L2/L3) | gated | `ctest -R "EffectiveRollingRadius\|NoPhantom"` |
| 17 | **Camber contact migration -> overturning** | crown_radius-enabled tire, camber input | Mx = Fz·crown_radius·sin γ per wheel; feeds L3 roll DOF; crown=0 -> Mx=0 | gated | `ctest -R CamberMigration` |

Evidence bundle for #16/#17 + the inverted interface (Re(Fz) curve, phantom-force
removal table, camber Mx vs analytic, canary results): `docs/evidence/tire/EVIDENCE.md`
+ figures, regenerated by `python3 tools/tire_inversion_evidence.py`.

Slip kinematics, Re and camber contact-point migration now live in one shared module
(`tire_contact.hpp::tire_contact_kinematics`) that all four dynamics models call, instead of
being inlined per model. A cambered tire contacts on the leaning side
(`contact_dy = crown_radius·sin γ`), shifting the vertical-load line and producing an
overturning moment `Mx = Fz·contact_dy` that feeds the roll DOF (L3 14-DOF). Both Re and
camber migration are opt-in (reff_*=0 / crown_radius=0 -> legacy behaviour), so all baselines
are unchanged.

Slip now uses the load-dependent effective rolling radius Re(Fz) (Pacejka BREFF/DREFF/FREFF)
across L1/L2/L3/L5 — slip = (ω·Re − vx)/vx, so a free-rolling loaded tire reports κ=0.
Initial wheel spin is set per-wheel via `free_roll_wheel_spin`
(vx/Re at static load) so no phantom longitudinal force appears at t=0. Re is opt-in: tires
without BREFF/DREFF/FREFF (reff_*=0) fall back to the unloaded radius R0 unchanged.

Full automated suite: `ctest --preset validation` — count and status in the currency block above.
One-command evidence bundle (ctests + tire parity table + ISO figures + summary.md):
`python3 tools/validation_report.py`.

**LuGre baseline (re-baselined 2026-06-10, sedan L2, `default_pacejka` tire):**

```bash
python3 apps/validation/run_validation.py \
  --vehicle configs/parts/chassis/sedan.yaml \
  --tire configs/parts/tire/default_pacejka.yaml \
  --level L2 --out apps/validation/results/lugre_sedan_l2
```

| Maneuver | Key metrics |
|----------|-------------|
| ISO 7401 (6°, 80 km/h) | ψ̇_ss 30.3°/s, U 1.16 (+16% OS), a_y_ss 8.34 m/s² (0.85 g) |
| ISO 4138 | K +24.8 mrad/g (understeer), linear a_y to 4 m/s² |
| ISO 3888-2 DLC@60 | excursion 1.18 m (fail 1.0 m gate), speed loss −0.9 km/h |

This is the shipped default preset (LuGre brush on `default_pacejka`). The four
force-sensitive 7401 metrics are locked in CI by `ctest -R IsoBaseline`
(`tests/integration/test_iso_baseline.cpp`) so any future change that moves tire/
dynamics forces fails the build; rebaseline that test together with this table.
Legacy kinematic-tire numbers reproduce with `tire.kinematic_fallback`.

**Drivetrain inertia:** `engine_rotational_inertia` slows wheel spin-up on low-μ
wheels (fixes power-on-turn overspeed). Its effect on the steady ISO numbers is
folded into the re-baselined table above.

## Notes on specific results

- **#10 moose test "does not pass"** is a vehicle/controller property, not a sim
  defect: the reference passive sedan with the default pure-pursuit driver runs a
  1.18 m excursion at 60 km/h (criterion 1.0 m). The metric is computed per ISO
  3888-2; passing requires a stiffer setup or a tracking controller — the point
  is the maneuver is exercised and measured correctly.
- **#9 understeer sign** matters more than the absolute value: a front-heavy
  sedan must be understeer (K>0), which it is. The magnitude depends on the tire
  cornering stiffness in the config.

### Hardpoint steer geometry and five-link driven pose (work order 52b, 0.9.0)

Bars fixed before the data (S1 commit 5b04b78, S1b cee24e3; numbers not changed after):

| Gate | Quantity | Bar | S3 result (S2 commit 5f88ff1) |
| --- | --- | --- | --- |
| G1 | L3/L4/L5 hardpoint front corner at rest, rack sweep: \|delta - psi_Kabsch\| (change from the zero-command run) | <= max(5e-4 rad, 0.01 \|cmd\|) | worst 0.15 of the bar (L5), 0.53 (hard-joint L3/L4) |
| G2 | r1 = applied / command - 1, each side | \|cmd\| <= 0.1: 0.005; <= 0.2: 0.015; <= 0.3: 0.035; > 0.3: info | pass; info at 0.4 rad up to +0.045 |
| G3 | applied toe / geometric toe in heave and roll | [0.95, 1.05] | 0.995 to 1.002 |
| G4 | L2 and paths without a hardpoint corner vs 1343c3d | bit-identical | identical |
| H4 | kinematics table with \|d psi / d rack\| < 1.0 rad/m or not finite | legacy rack_per_rad, one warning, no NaN | pass |
| F1 / F1b / F2 / N1 / F3 / C1 | five-link exact pose (52b) | unchanged | pass |
| F5 | L5DaePitch P1_Sports25, K3_RelaxedSports25 | q_rms <= 1e-3 rad/s, growth < 0.5 | pass |
| F5 | L5DaePitch P1_Sports35, K3_RelaxedSports35 | same bar | pass: q_rms 6.51e-5 / 6.58e-5 rad/s (S5 on f1307874, after the fixture correction) |
| P10 | antidive / sports skidpad roll budget | D/S within +-2 % | pass (-0.0008 %, +0.04 %) |

- delta = -s * toe (s = +1 left, -1 right), ISO yaw. psi_Kabsch = knuckle yaw from the
  hardpoint rotation. The absolute zero-command gap \|delta0 - psi0\| is printed as
  information only (about 6e-6 rad on L5).
- Behaviour against 0.8.x: on main the sports DAE at 25 m/s was stable only because the
  rear five-link least-squares bump steer (+1.94 deg at +30 mm, exact geometry -0.65 deg)
  cancelled the reversed toe sign on the compression side; on rebound both had the same
  sign. Neither repair alone is stable at 25 m/s, so they ship together. The read-back of
  that cancellation is a non-blind repeat of an earlier probe (low evidence weight).
- F3 (bit-identical vs the base) has a stated exception: L3/L4/L5 hardpoint corners.
- `FiveLinkNativeKinematics.MatchesLookupAtGridPoints` compares against a table regenerated
  from the corrected rear geometry (`docs/tasks/T30_ld4_5link/run02/`, generator script
  kept there; tolerance 5e-3 and travel grid unchanged). The run01 table is kept as history.
- The D0 flat-contact L4 fixture (`tests/fixtures/d0_flat_contact_l4_baseline.csv`) has the CI
  image as its reference environment (Ubuntu 22.04, glibc 2.35, gcc-11); its tolerances (force
  1e-9 N, state 1e-12) are unchanged. The steering-arm trigonometry of this repair amplifies the
  libm last-bit difference between glibc 2.31 and 2.35 to about 5.5e-9 N, so on an Ubuntu 20.04
  host this one test is expected to fail.
- S3 definition note: the S3 definition wrote the registered count as 749; the actual
  registration is 751 and 749 ran (the two Sports35 tests were excluded until the fixture
  criteria were fixed). The gate numbers were not affected and were not edited.

### Sports fixture correction criteria (S4, fixed before Sports35 was run)

- C1 rear five-link roll steer in [-0.10, 0] deg/deg (+ = oversteer).
  **Source grade 2** (forum posts, student projects and thesis model values). No primary
  source (SAE / textbook page) was reachable before S4; a later primary source is
  recorded as information only and does not change this release.
- C2 front double wishbone roll steer <= +0.48 deg/deg (the value before correction); the front
  is corrected (front tie rod inner point z, +/-20 mm) only if C3 fails (user decision
  PROP-3527 option 1). The front staying outside the usual understeer range is listed under
  CHANGELOG Known limitations.
- C3 steady-state circle, ISO 4138 constant radius, R = 40 m, v = 6.3 / 8.9 / 11.0 /
  12.6 m/s, 10 s settle + 5 s, last 2 s mean of the two front road-wheel angles,
  least-squares slope of delta against a_y: K > 0 (understeer).
- C4 static toe and camber unchanged.
- Criteria file sha256: `e157d59e821686c56475d0bb52bdd10562185e0cecb904725c2c2f97ceaead2e`.
- Correction applied: rear five-link toe link chassis z +6.5 mm (commit b58d443); front unchanged.
- After correction: C1 rear -0.0445 deg/deg (was +0.3323), C2 front +0.4767 deg/deg (unchanged),
  C3 K = +0.70 deg/(m/s2) on the four fixed speeds, C4 static toe/camber change 0 rad.
  Roll steer = central difference at +/-10 mm travel, axle roll = travel / 0.78 m (rear),
  0.79 m (front); core pose and the independent Python solver agree to 1e-6 deg/deg.
- C3 discriminating power (limit): with the default tyre (`lugre.enabled: true`) the slip
  angle stays near 0 below about 3.7 m/s2, and the front slides in one step above it
  (cause not confirmed, see CHANGELOG Known limitations). The
  fixed four-speed K is positive mostly because of the 12.6 m/s point; the fixture before
  correction also passes (K +0.59). Slope over the points below the first slide: -0.105
  before, +0.0004 after the correction. The fixed definition was kept as written.

## Honest limitations (what is NOT validated)

- **No published cross-validation against a commercial reference (CarMaker /
  CarSim / Adams) on real-vehicle data.** Cross-validation against commercial
  reference tools is not published, and measured tire/vehicle data are
  confidential and cannot be redistributed. The open claims above rest on
  analytic/standard/self-consistency evidence only.
- **Tire model** is fitted Pacejka MF (and a linear fallback); no thermal,
  transient-relaxation beyond the first-order lag, or combined wear effects.
- **Standstill / low speed**: a kinematic-dynamic blend below 3 m/s governs the
  lateral states with the slip-free kinematic bicycle (no spin/oscillation at
  parking speed), and a viscous brake-hold damper holds the car on a grade. The
  hold is not a true static hold — it leaves a small creep proportional to grade
  (~1-2 cm/s on 8%); a zero-creep handbrake/locked-wheel static model is a v0.2
  item. See `docs/design/LOW_SPEED_HANDLING.md`.
- **L1/L2 are planar** — no body-attitude state from road slope (only force +
  quasi-static estimate); see theory ch05.
- **Dependent axles** (twist-beam, solid beam) are not yet modeled (configs are
  stubs); only the four independent topologies are validated.
- **Drivetrain (default off for legacy):** `engine_rotational_inertia` (default
  `0.25` kg·m² at crank) is reflected to the wheels and open diffs are
  carrier-coupled. Set `0` to recover pre–v0.3 wheel-only spin-up. The matrix and
  baseline table above were re-baselined 2026-06-10 with this change active.
  See `docs/design/V0.2_DRIVETRAIN.md`.
- **Tire default:** LuGre brush (`lugre.enabled: true` on `tire.default_pacejka`).
  **ISO runner default** uses `tire.kinematic_fallback` to preserve the published
  matrix; pass `--tire configs/parts/tire/default_pacejka.yaml` to validate under LuGre.
  Kinematic blend path: `LOW_SPEED_HANDLING.md`.
- **L3 grip Fz** couples ride/road dynamically but omits the unsprung lateral-
  transfer term (small); see ch06 §6.4.
- **Stunt / vertical loop (v0.4):** the vertical loop is now a plain driven surface
  (`LoopGround` physical penalty contact, inward normal); the car holds the track by the
  real tire normal force and the centripetal condition is *emergent* (it loses the track
  if too slow). There is no loop-specific rail/reach, slip fallback, or Fz cap — the loop
  is driven by the generalized model and is loop-capable only on the spatial-strut path.
  The default penalty path (`l5_spatial_suspension = false`) remains the rigid-glued
  stunt plant for grades/jumps. See `docs/design/V0.4_SLOPE_JUMP_DYNAMICS.md`.
- **L5 spatial-strut path (opt-in, `l5_spatial_suspension = true`) — validated.** The
  6-DOF body carries per-corner sprung/unsprung strut dynamics with the inverted tire
  and (optionally) the L4 corner DAE for toe/camber. Phase-C evidence
  (`docs/evidence/l5/PHASE_C.md`, suite `L5StrutValidation.*`): flat cross-model vs L2
  (yaw rate 1.9%, lateral g 3.6%), ballistic jump (fit g within 0.5%, speed drift 0.5%),
  emergent loop critical speed, and per-corner camber matching the standalone L4 DAE to
  < 1.3e-4 rad. Quarter-car heave 1.33 vs 1.41 Hz analytic (`L5Strut.*`). See
  `docs/design/L5_6DOF_MULTIBODY.md`.
- **Hardpoint steer geometry (0.9.0):** the rack ratio of a hardpoint front corner is
  linear, probed at zero travel (applied vs command up to about 2.5 % at 0.3 rad on the
  sports fixture); no rack stroke limit is modelled (about 85 mm of rack at 0.3 rad); the
  rear roll steer range behind the sports fixture is from secondary sources.

## Reproducing the whole report

```sh
cmake --build build -j && (cd build && ctest --output-on-failure)   # count in the currency block
python3 apps/validation/run_validation.py    # ISO 7401/4138/3888 -> REPORT.md
python3 fmi_export/test_roundtrip.py          # FMU vs native
```

Local canonical runs that have to match CI bit-for-bit (the D0 L4 fixture) are done inside an
`ubuntu:22.04` container with gcc-11, CMake 3.31.10 and the CI Python pins, using the preset
commands of the currency block.
