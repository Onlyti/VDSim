# Changelog

All notable changes to VDSim are documented here. Format follows
[Keep a Changelog](https://keepachangelog.com/); versions follow
[SemVer](https://semver.org/).

## [Unreleased]

## [0.9.1] - YYYY-MM-DD

Changes merged to main after the v0.9.0 tag.

### Added
- Public plant helper names and read-only session access (A1): `fx_to_cmdl1`,
  `obs_from_output`, and `load_tire_setup_for_vehicle` in `vdsim_plant` (the
  leading-underscore names remain as aliases), read-only `VDSimPlant.session`,
  and `VDSimPlant.wheel_mu()` (A4).
- Initial steering preload and steady-turn start (A2):
  `ActuatorModel::reset(double steer0)`, `ResetOptions`, and
  `SimSession::reset(const State&, const ResetOptions&)` preload the steering
  channel so a constant `steer0` command comes out unchanged from step 0.
  `VDSimPlant.reset(steady_turn=...)` and `VDSimPlant.steady_turn_info()` settle
  a reference closed-loop turn in a scratch session and start from its snapshot.
- External body force/moment hook (A3): `ExternalBodyLoad` and
  `IVehicleDynamics::set_external_body_load()` (C++),
  `SimSession::set_external_load()` / `clear_external_load()` (C++ and Python),
  and `VDSimPlant.set_external_load(force=, moment=, point=, ramp_s=)` /
  `clear_external_load(ramp_s=)` (Python). Forces and moments act in the body
  frame (ISO 8855) with optional CG-relative application point (`r × F`) and
  linear ramp-in (`ramp_s`). Out-of-plane components (`Fz`, `Mx`, `My`, or
  non-zero `point.z`) raise `ValueError` on planar models (L1/L2) without
  mutating state, and unsupported models (e.g. L0) reject non-zero loads.
- Named state readout and write-back (A5): `snap::state_field_names()` in
  `snapshot.hpp` (C++), `vdsim.state_field_names()`,
  `SimSession.state_dict()` / `set_state_fields()` (Python bindings), and
  `VDSimPlant.get_state()` / `set_state(**fields)`. Euler angles
  (`roll`, `pitch`, `psi`) are written through the orientation quaternion while
  preserving the other two angles; read-only fields raise `KeyError` without
  mutating state.
- Config provenance header (A6): `provenance_header(vehicle, level)` and
  `VDSimPlant.provenance()` report raw and comment-free SHA-256 digests of the
  vehicle and tyre config files; the `vdsim_lab` trace manifest records them
  under `repro.sources`.

### Changed
- L5 `ax`/`ay` now report inertial acceleration in body axes (`R^T a_world`,
  gravity excluded), consistent with L2/L3; previously specific force including
  `g·sin(pitch/roll)`. L5 acceleration-command loops now track true
  acceleration. The L5 IMU acceleration `sensors.ax`/`sensors.ay` follows the
  same inertial definition; `az` still includes gravity.
- L3/L4 (14-DOF) `state.velocity.z()` now reports body vertical velocity
  (`z_s_dot_`, ISO 8855, `+` up) instead of `0`; dynamics integration and
  aero/inner-model inputs remain invariant (`velocity.z() = 0` copy passed
  internally). The L3/L4 D0 flat-contact baseline fixtures were updated for the
  `state_vz_mps` column only (`step > 0`; 0-byte diff across all 60 other
  columns).

### Fixed
- L1 (bicycle) and L5 (free-3D) `CmdL1` direct force/torque drive: `CmdL1` steps
  now apply per-wheel motor/brake torques and steer directly (the 7-DOF rule,
  bypassing pedal lowering and drivetrain/brake rescaling) so force and
  acceleration commands from the plant match L2/L3. `CmdL2`–`CmdL5` keep the
  lowering path unchanged.
- Wheel friction coefficient readout (`wheel_mu()`, `state_mu_*`) now reports
  the contact μ at reset and across L1/L3/L4/L5 instead of `0`; the L3/L4 D0
  flat-contact fixtures were updated for the four `state_mu_*` columns
  (`step > 0`, 48 values `0→1`) and L3 was aligned to the Ubuntu 22.04 CI
  container baseline (0-bit diff across all 406 non-`state_mu_*` cells in the
  same container pre/post A4).
- Python bindings no longer import `numpy` eagerly during module initialization
  via the `SimSession.set_external_load()` default argument
  (`std::optional<Vec3>` with `py::none()`), keeping `import vdsim` working in
  isolated environments without `numpy`.

### Compatibility
- Additive-only C++ public header changes across 4 headers / 5 additions
  (`core/include/vdsim/actuator.hpp`, `interfaces.hpp`, `sim_session.hpp`
  [`ResetOptions`/`reset(s0, opt)` and `set_external_load`/`clear_external_load`],
  `snapshot.hpp`; +89/−0 lines vs `v0.9.0`).
- Source-compatible with existing user modules (default
  `IVehicleDynamics::set_external_body_load()` returns `false`; zero impact on
  Python modules). Adding a virtual method to `IVehicleDynamics` extends its
  vtable, so out-of-tree C++ code inheriting directly from `IVehicleDynamics`
  must be recompiled against 0.9.1 headers.

### Known limitations
- L3 (14-DOF) heightmap sessions: body height is referenced at the CG point, so
  the body reacts to terrain between the wheels (tracked for 0.10.0).
- L5 default penalty ground contact has high vertical damping (`c_vert`) and
  `reset()` at `Z = 0` starts inside initial ground penetration (~6g initial
  tyre vertical load until settled); use `reset_settled()` or settle to static
  equilibrium before handling measurements (tracked for 0.10.0).
- L5 IMU `sensors.az` still reports specific force (includes gravity), whereas
  `sensors.ax`/`sensors.ay` report inertial body-axis acceleration (tracked for
  0.10.0).

## [0.9.0] - 2027-01-01

Changes merged to main after the v0.8.3 tag.

### Added
- Per-element ride slopes in `aero.elements`: `h_ref` [m], `dClA_dh` [m²/m] and
  `dClA_dpitch` [m²/rad], all three or none. `ClA_eff = ClA + dClA_dh·(h − h_ref)
  + dClA_dpitch·θ` with `h − h_ref = dz − (x − x_o)·θ`, `x_o = −cg_to_front`, `dz`
  the heave of the body origin [m, + up] and `θ` its pitch [rad, ISO 8855, + nose
  down], both relative to the static reference. A vehicle without the keys, or
  with both slopes 0, runs bit for bit as before. Python: `AeroElement(...,
  h_ref=, dClA_dh=, dClA_dpitch=)`, `AeroState(vx, dz, pitch, roll)`,
  `AeroElementLoad.h` (element height above ground).
- Static reference: L3/L4 use their ride states (deviations from the reset
  equilibrium). L5 runs a settle run inside `reset()` / `reset_settled()` when a
  slope is non-zero or an aero module is attached: zero speed and command until
  the 0.8.2 settle condition holds for 0.5 s (limit 8 s), then the body-origin z,
  pitch and roll are recorded and the model is restored exactly (time, actuator,
  sensors and diagnostics untouched). `SimSession::aero_reference()` /
  `sess.aero_reference()` returns it; the `vdsim_lab` trace manifest gets an `aero`
  block (`ref_z`, `ref_pitch`, `ref_roll`, `settled`, `t_settle`) only when a
  settle run happened. An unsettled run warns once naming the unmet channels.
- Aero module: `IAeroModel` (C++) / `vdsim.AeroModule` (Python) with
  `compute(ctx, inp) -> [AeroForce]`, `begin_step`, `reset`; installed with
  `set_aero_module()` on L2–L5 (`False` on L1). It replaces the whole built-in
  aero (four keys, default drag, elements, slopes, `aero_drag_height`);
  `air_density` reaches it as `inp.rho`. Attaching warns once per process naming
  the replaced built-in values. Forces go through the same axle / wheel / wrench
  split as the elements, so a module re-implementing them reproduces the built-in
  path. `AeroInput` carries the air-relative velocity, slip angle, `dz_heave`,
  `pitch`, `roll`, `dh_front`, `dh_rear` and `rho`; `AeroForce.point` uses the
  `aero.elements` frame. Fy acts on L5 only (ignored with one warning on L2–L4).
- Per-axle tyres from Python (work order 52, R4). `vdsim.make_sim_session`,
  `make_vec_session`, `make_sim_session_heightmap` and `make_sim_session_psd` take a
  `vdsim.TireSetup` (front / rear axle or four corners) as `tire`; a `TireParams`
  still works and builds the same session as before (it converts to
  `TireSetup(tp)`). `vdsim_lab`: `Experiment.tire(front, rear=None)`,
  `Sim(..., tire_rear=None)` and the config key `tire_rear`. The C++ YAML paths
  (`vdsim_realtime`, world scenarios, catalog) already read per-axle tyres and are
  unchanged.
- Rotor keys (work order 52). `rotor_inertia` [kg m²] and `rotor_ratio` [-] are
  YAML and Python names of `engine_rotational_inertia` and `final_drive_ratio`
  (same parameter; `to_yaml` keeps the name that was written).
  `rotor_axis: none | +x | -x | +y | -y` (body axes) adds the L5 rotor gyroscopic
  moment −ω × H_r, H_r = I_r · G · ω_c · ê (ω_c = driven-axle carrier speed, AWD
  front and rear half each), from the same I_r and G as the reflected spin inertia
  I_r · G². It is independent of `wheel_gyro`. Unset or `none` leaves every result
  unchanged. L1–L4 read `rotor_axis` and ignore it (one warning per process); the
  reflected spin inertia applies on every level as before.
- User module fault boundary (work order 51b). An exception or a non-finite output
  field in a user module (brake, steering, drivetrain, suspension, anti-roll bar,
  aero; C++ or Python) no longer ends the process or propagates NaN: the next
  `SimSession` tick raises `std::invalid_argument` / `ValueError` naming the module
  kind, its name, the tick and the cause, refuses further ticks with the same message
  and keeps the last good `output()` until `reset()` / `restore()` (docs/theory/23
  §3a). A `VecSession` passes the error of the faulty environment to the caller.

### Changed
- L3/L4 hand their ride states to the inner planar aero each step, so every RK
  stage and the reported tyre `Fz` see the same ride slopes as the L3 tyre-load
  path. No effect without a non-zero slope.
- L3 and L4 `tire(wheel)` (C++ `IVehicleDynamics::tire`, Python `.tire()`) now
  return the live tyre model of their inner planar core (per-axle `TireSetup`
  included). Earlier releases returned `nullptr` / `None` on these levels.
  Simulation results are unchanged.
- C++ ABI (work order 51b): new public header `vdsim/module_guard.hpp`
  (`register_module_name`, `forget_module_name`) and new private members in
  `SimSession`. Code built against 0.8.x headers has to be rebuilt. Runs without a
  user module are unchanged bit for bit.
- User modules stay attached across `reset()`, `reset_settled()`, `restore()` and
  the randomized reset (work order 51c): brake / steering / drivetrain on L2–L5 and
  suspension / anti-roll bar on L3/L4 installed with `set_*_module()` are kept and
  their `reset()` is called. Before, L2–L5 rebuilt the built-in brake / steering /
  drivetrain on every reset, so an RL episode reset dropped a user module without a
  warning, and L3/L4 never called the suspension / anti-roll bar `reset()`. Built-in
  modules are rebuilt as before, so a model without user modules runs bit for bit as
  before. On L5 the aero settle run inside a reset uses the built-in actuators and
  the user modules come back after it.
- A user module `reset()` that throws no longer ends the process: the next `tick()`
  raises `std::invalid_argument` / `ValueError` naming the module and
  `exception in reset()`, until the next `reset()` / `restore()`.

- L5 five-link corner (work order 52b): the driven pose now keeps all five link
  lengths, so its toe, camber and wheel-centre path change against 0.8.x (the old
  fit differed by up to about 2.6 deg toe at +30 mm bump). Only paths with the
  five-link corner model attached change (L4 hardpoint DAE and L5); every other
  path is bit-identical. The five-link hardpoints are exported again (11 points,
  `links.<name>.chassis/knuckle` and `wheel.center`).
- Hardpoint front corners steer from their own steering arm (work order 52b, toe plan B).
  On L3/L4 with a hard-joint front axle DAE, on L4 with an attached front kinematics
  table and on the L5 hardpoint corner, the rack travel per road-wheel radian is derived
  once per attach from the knuckle yaw against rack travel at zero wheel travel
  (central difference, k = 1 / (d psi / d rack)); the right corner uses the mirrored rack.
  A rack ahead of or behind the axle is handled by the same rule, so the earlier "do not
  flip the rack sign behind the axle" rule is retired. On the example sports and
  antidive fixtures |k| is about 0.28 m/rad, negative for a rack behind the axle
  (k = -0.2836 m/rad; the old fixed value was +0.08).
- `rack_per_rad` is ignored on those hardpoint front corners and logs one warning per
  process when it is set to anything other than the default 0.08. It is still used on L2,
  on every path without a hardpoint front corner, and as the fallback when no ratio can be
  derived (next item). Structure, default and range check are unchanged.
- User kinematics tables (L3/L4 `ISuspensionKinematics` front): the rack ratio and its
  direction also come from the table (its d psi / d rack at zero travel), and the right
  corner now gets the mirrored rack. A table whose |d psi / d rack| is below 1.0 rad/m or
  not finite keeps the 0.8.x `rack_per_rad` behaviour and logs one warning per attach.
- `wheel_toe` on a hardpoint front corner is the road-wheel ISO yaw (+ = nose left) of
  the knuckle and now carries the whole road-wheel angle: the command steer added on top
  of it is 0 there and `ackerman_percent` is ignored (the Ackermann split comes from the
  geometry). Rear and non-hardpoint wheels keep their 0.8.x meaning. No new channel, no
  struct change.
- `steer_input: rack_travel` (work order 48b) on a hardpoint corner: a +y rack travel now
  gives the yaw the steering arm gives. On the sports fixture FL at +22.5 mm reads about
  -4.55 deg (0.8.x reported +4.55 deg). The key, its default (`roadwheel`) and its
  rejections are unchanged.
- The L4 fixed-trajectory baseline `tests/fixtures/d0_flat_contact_l4_baseline.csv` was
  re-captured (L4 rows only; the L3 rows are byte-identical).
- Unchanged bit for bit: L1, L2 and every path without a hardpoint corner.
- Behaviour change for the user blueprints `race_gt` and `fsk_formula`: rear five-link toe
  link chassis point z +6.5 mm (0.32 -> 0.3265 m), rear roll steer about +0.33 -> about
  -0.04 deg/deg (+ = oversteer). Both blueprints use the rear five-link sports geometry
  `configs/parts/susp_kinematics/kin/5link_rear_sports.yaml`, which is also the test
  fixture; the change puts its rear roll steer in the range recorded in docs/VALIDATION.md.
  Static toe and camber are unchanged and the front double wishbone file is not changed.
  Paths that read this geometry (L3/L4/L5 hardpoint or kinematics rear corners) give
  results different from 0.8.x; L1/L2 are unchanged.

### Fixed
- Five-link driven pose (work order 52b): solved as a square 6x6 system (five link
  lengths plus the lower_aft knuckle point's angle about the +Y chassis axis)
  instead of a 7-residual least-squares fit; link-length change stays at round-off.
  A solve that misses the 1e-9 m residual limit is retried once from the static
  seed, then the previous pose is kept with a warning once per process. Resolves
  the 0.8.2 five-link limitation.
- Five-link driven angle read-back used the opposite sign to the forward map, so a
  corner initialised at a non-zero travel started at the opposite travel (L4
  hardpoint DAE and direct corner-model use). Both maps now use the +Y rotation.
  Resolves the 0.8.2 limitation.
- Hardpoint L3/L4/L5 front road-wheel angle was about 1.28 times the command: the toe the
  rack produced in the corner was added on top of the command steer. On the kinematics
  table path the right wheel also missed the rack mirror (about 0.72 times). The applied
  angle now equals the knuckle yaw (gap below 5e-4 rad or 1 % of the command at rest).
- Bump and roll toe were applied with the opposite sign to the geometry on every
  hardpoint corner (front double wishbone and rear five-link): the applied toe now has the
  sign of the knuckle rotation (ratio about +1.00, was about -1.00).
- The sign reversal above was partly hidden on 0.8.x by the rear five-link least-squares
  pose, whose bump steer at +30 mm had the opposite sign to the exact geometry; the exact
  square solve (entry above) and the sign repair land together, so no release carries
  only one of them.
- Windows wheels now bundle the MSVC C++ runtime (wheel repair with delvewheel
  1.10.0), so `import vdsim` no longer fails with `DLL load failed` on a PC without the
  Visual C++ runtime installed.
- Development builds now report the full version (e.g. 0.9.0.devN) in `vdsim.__version__`,
  matching the wheel metadata.

### Rejected (`std::invalid_argument` / `ValueError`)
- An element with one or two of the three slope keys; a non-finite slope key.
- L1 or L2 with a non-zero slope (the keys with both slopes 0 are accepted).
- `rotor_inertia` < 0, `rotor_ratio` ≤ 0, an unknown `rotor_axis`.
- `rotor_inertia` together with `engine_rotational_inertia` (or `rotor_ratio`
  with `final_drive_ratio`) written with different values.
- `rotor_inertia` / `rotor_ratio` together with a `powertrain:` block (the engine
  inertia and gear ratios come from that block); `rotor_axis` alone is accepted
  there and uses the engine speed.
- `vdsim_lab`: `tire_rear` without `tire` in a config; a non-tyre object as `tire`
  in the session factories (`TypeError`).

### Known limitations
- L3/L4: downforce is added to the tyre loads only and does not change the
  ride height; the ride slopes react to the inertial heave and pitch only.
- L5 static reference: a spawn on a slope mixes the ground slope into θ (about
  12 mm of element height per degree at x = 0.7 m).
- L5: attach the aero module before `reset()`; a module attached after it has no
  static reference until the next reset.
- A Python user module object shared by several `VecSession` environments running
  in threads is not made thread safe; use one module object per environment.
- The optional aero trace channels (`aero_<name>_fz`, …) are evaluated at the
  sample's body-x speed without ride states; with a non-zero slope they are not
  the applied load.
- The L5 settle run costs about 0.1 s of wall clock per reset (example car).
- The range check is on the `rotor_*` names only: `final_drive_ratio` and
  `engine_rotational_inertia` keep no range check, so existing YAML behaves as
  before. A check on the existing names is a separate candidate.
- The rotor gyroscope does not depend on ground contact (an airborne driven wheel
  drops the reflected spin inertia, not the rotor moment).
- `make_init_state(vp, tp)` takes one tyre: with per-axle tyres pass the front tyre;
  the rear wheels then start at the front tyre's free-rolling radius.
- The derived rack ratio is linear (probed at zero travel). On the sports fixture the
  applied angle departs from the command by up to about 2.5 % at 0.3 rad and about 4.5 %
  at 0.4 rad; the knuckle yaw and the tyre angle stay equal.
- No rack stroke limit is modelled. With |k| about 0.28 m/rad a 0.3 rad road-wheel command
  asks for about 85 mm of rack and `max_steer_angle_wheel` 0.5 rad for about 142 mm.
- The rear roll steer acceptance range used for the sports fixture correction is from
  secondary sources (see docs/VALIDATION.md, source grade 2).
- The sports front double wishbone keeps its roll steer of about +0.48 deg/deg (toward
  oversteer, outside the usual understeer range); the fixture correction moved only the rear.
- The understeer gradient check used for the sports fixture correction (ISO 4138 constant
  radius 40 m, four fixed speeds) has little discriminating power with the default tyre:
  the slope over the points below the first front slide is +0.0004 deg/(m/s2) after the
  correction (-0.105 before), so the positive four-speed slope comes almost only from the
  highest speed and the uncorrected fixture also passes (K +0.59).
- L5 default tyre (`generic_pacejka`, `lugre.enabled: true`): on the 40 m steady-state
  circle the slip angle output stays near 0 (about 1e-5 deg) below about 3.7 m/s2 lateral
  acceleration, then the front slides in one step (about 2.2 deg). The cause is not
  confirmed (LuGre bristle stick, or LuGre parameters not as intended).

## [0.8.3] - 2026-11-15

### Changed
- The L5 refusal messages of `linearize` and `make_vec_session` no longer name a
  release: "L5 linearization is not supported yet (...)" and "L5 is not supported
  in VecSession yet". Both still raise `ValueError`.

### Fixed
- Polygon friction (`friction_map_2d`, `create_polygon_friction_ground`): the
  inside test clipped the edge denominator to a positive floor, so on polygons
  with slanted edges a point could be classed inside when outside and the other
  way round (mu wrong by the full patch step). Present since 0.7.0. Axis-aligned
  rectangles and `friction_map` x bands were not affected.
- Test `closedloop_wallclock` (S8, threads joined after a mode C run): the check
  compares the sets of Python thread ids, kernel thread ids and child PIDs created
  by the run instead of their counts, so a thread that existed before the run and
  ended meanwhile no longer fails it intermittently. Test definition only; no
  behaviour change.
- Reverse driving on the RL pedal action and the driver model. Reversing (vx < -0.05
  m/s), the RL pedal action now selects gear -1 so the throttle drives backward, and
  the driver model follows the acceleration target through the direction-aware pedal
  map with the gear in its output. Forward driving is unchanged.
- Tyre slip angle while reversing is atan2(Vy, |Vx|); before, reversing with a small
  lateral velocity gave a slip angle near +-pi and a saturated side force. Unchanged
  whenever Vx > 0.
- Acceleration command (CmdL5 ax_target) while reversing: a positive demand now
  brakes and a negative one drives in reverse gear. Forward mapping unchanged.
- L5 strut path delivers the strut mount-to-wheel couple to the chassis (roll and
  pitch angular momentum was partly missing). L5 strut results change; penalty path,
  L1-L4 and DAE-free cases outside the strut branch are unchanged.

### Added
- `VDSimPlant(blend_distance=1.0)`: friction blend width [m] shared by
  `friction_map` x bands and `friction_map_2d` polygons. Default unchanged; 0 gives
  a step edge; negative or non-finite raises `ValueError`.
- Vehicle key `tire_low_speed: off | relaxed` (default off). relaxed switches the
  belt slip relaxation on for every wheel (sigma_y 0.6 m, sigma_x 0.15 m unless the
  tyre sets its own, low-speed floor 0.15 m/s). Below 0.3 m/s relaxed equals off:
  the force law reads the key-off slip below 0.15 m/s and blends linearly up to 0.3
  m/s; the standstill correction is the LuGre bristle's (theory 21.3.1).

### Known limitations
- `cg_height_ref: sprung` keeps the 0.8.1 mount arm, so the mount couple stays
  missing in that mode (0.8.1 reproduction contract).
- L2, L3 and L4 dynamic steering (`steering_dynamic: true`): the rack tyre-feedback
  term has the wrong sign and lever arm, and the rack inertia and damping act in
  handwheel-angle coordinates, so with zero driver torque the rack runs to its lock
  (about 0.2 s at 15 m/s). The default kinematic steering is unaffected. Fix planned
  for 0.10.0.

## [0.8.2] - 2026-11-14

### Changed — BREAKING: `cg_height` is the whole-vehicle CG on the L5 strut / DAE path
- On the L5 spatial-strut path (`l5_spatial_suspension`, with or without a corner
  model) `cg_height` now means the whole-vehicle CG height above ground (sprung +
  unsprung), as on L1-L4 and the L5 penalty path. The sprung body sits at the derived
  h_s = (m·h − Σm_u·R)/(m − Σm_u), m_u = max(1, `unsprung_mass`); the wheel mounts,
  the spawn height and the aero arm origin follow h_s. Every strut-path run changes.
- `cg_height_ref: sprung` reproduces the 0.8.1 strut-path behaviour as a whole: sprung
  body at `cg_height` and the effective-rolling-radius wheel reaction arm (below).
- h_s ≤ `wheel_radius_nominal` + 0.01 m raises `std::invalid_argument` /
  `ValueError` on the strut path (mass and height do not fit together).
- Aero on the strut path: drag still acts at `cg_height` above ground (four-key
  path) or at `aero_drag_height`; element points keep their own z. Only the arm
  origin moved to the body CG.

### Added
- `VehicleParams.wheel_gyro` (`legacy` | `full` | `off`, YAML / Python / `to_yaml`).
  Unset is `legacy`, the 0.8.1 L5 wheel-spin gyroscopic term (bit-identical).
  `full` also tilts the spin axis by the corner-model camber; without a corner model
  the camber is zero and `full` equals `legacy`. `off` removes the term. Unknown
  values raise `std::invalid_argument` / `ValueError`; L1-L4 ignore the key with one
  warning per process. The term is written out in theory chapter 20.3.
- `VehicleParams.cg_height_ref` (`vehicle` | `sprung`). Empty is `vehicle`. YAML,
  Python and `to_yaml` (written only when set). L1-L4 and the L5 penalty path read it
  and ignore it, with one warning per process when it is set.
- Optional trace geometry key `body_cg_height_m` (L5 strut / DAE pose origin height);
  the 3D renderer places the wheels at −(h_s − R) below the pose when it is present.
- `VehicleParams.steer_input` (`roadwheel` | `rack_travel`). Empty is `roadwheel`.
- L5 hardpoint path can read `SteeringOutput.rack_travel` as physical +y [m].
  Rack mode skips `rack_per_rad` and Ackerman; wheel progress comes from DAE toe only.
- `VehicleParams.rack_per_rad` [m/rad] (default 0.08): tie-rod rack travel per
  roadwheel radian in `roadwheel` mode. It replaces the two constants of L4 and L5
  (same value, so a vehicle without the key is unchanged). YAML, Python and
  `to_yaml` round trip; a value <= 0 or not finite raises `ValueError`.
- L5 per-wheel camber, toe and hardpoint output on the strut path with a corner
  model attached: `SimOutput.wheel_camber` / `wheel_toe` [rad] (equal to
  `free_3d_wheel_camber/toe`, product toe of theory 14 section 14.16),
  `wheel_kin_valid`, and `hardpoints` (per wheel, `count` points [m] in the vehicle
  design frame). Names and offsets per axle come from `free_3d_hardpoint_layout()`;
  also `free_3d_wheel_kin_valid()`, `free_3d_wheel_hardpoints()`,
  `free_3d_rack_dy()`. Every other level and path reports 0, valid false, no points.
  Frame and channel rules: theory 14 section 14.17.
- Python: the fields above, `vdsim.attach_l5_hardpoints(dyn, front_yaml=,
  rear_yaml=, enable_dynamics=True)` and `vdsim_lab.attach_kinematics` delegating to
  it on L5. `attach_front/rear_kinematics(_from_yaml)` keep returning `False` on L5.
- `.vdtrace` (schema stays 0.5, channels are opt-in and additive): an L5 run with a
  corner model records `wheel_camber`, `wheel_toe` (4,) [rad] and one (3,) [m]
  channel per exported point, `hp_<wheel>_<key>` (regex
  `^hp_(fl|fr|rl|rr)_[a-z0-9_]+$`), plus a manifest `hardpoints` block (frame,
  `axle_offset_x`, `wheel_center_dy`, CG position, points per corner). A wheel
  without a corner model is NaN. An older 0.5 reader opens such a trace and ignores
  the new channels.

### Known limitations
- The knuckle reaction route stays off: an `unsprung` drive or brake reaction on the
  corner-model path still resolves like `sprung` (once-per-process warning), so link
  anti-dive / anti-squat does not act through the knuckle. With the route switched on
  the anti-geometry gates R3 do not pass (rear travel beyond their 5 mm static-centre
  range); route and R3 move to 0.9.0.
- Coasting at low speed on a corner model with bump toe, the LuGre lateral friction
  limit (μ·Fz also near zero slip angle) lets a small toe scrub carry close to the full
  friction force, so the car settles to a different pitch and coasts down faster than
  with the wheel-centre slope (10 m/s, anti-dive sample: about 3 mrad more pitch,
  coast deceleration about 0.002 to 0.037 m/s²). The tyre-model side is tracked
  separately.
- The L4 hardpoint path has no camber, toe or coordinate output (valid false, no
  points).
- The L5 five-link corner solves its driven coordinates as an over-determined
  least-squares fit (the lower_aft knuckle point held on its axis circle), so its
  links do not keep their lengths exactly: against the exact link-length solution
  the toe differs by up to about 2.6 deg at +30 mm bump (1 s ramp under a 3000 N
  vertical wheel load), wheel centre about 2.2 mm. Its hardpoints are therefore not
  exported (count 0, manifest `points: {}` with `excluded`); camber and toe are
  still reported. `ctest -L known_failure` keeps the link-length sweep runnable.
- A five-link corner model initialised at a non-zero travel starts in the pose of the
  opposite travel (the driven angle is read back with the opposite sign). This affects the
  L4 hardpoint DAE path and direct use of the corner model; L5 dynamic sessions initialise
  at travel 0 and are not affected. Repair planned for 0.9.0.
- Hardpoint output is the part-YAML geometry. Where the YAML wheel centre y differs
  from track/2, the coordinates sit `wheel_center_dy` (manifest) away from the
  dynamics wheel mount; check that field for the pair in use.
- L5 strut path does not pass the mount-to-wheel-mass couple to the chassis, so part of
  the angular momentum is lost. The wheel gyro magnitude is exact (V3b). Repair in 0.8.3.
  The strut skidpad roll-moment gate `L5WheelGyro.V3_SkidpadRollMomentStrut` carries
  label `known_failure` (reproduce with `ctest -L known_failure`).

### Fixed
- L4 and L5 hardpoint corners with a corner model: the right-hand corner is solved in the
  mirrored (left-hand) frame, but the steering rack travel entered it unmirrored, so a
  steer input moved the right wheel against the left one. The rack travel is now mirrored
  before the right-hand solve. Steered L4 / L5 runs with a corner model change; static
  toe and camber are unchanged.
- L5 strut path with a corner model (hard-joint DAE): the cruise pitch oscillation
  (about 1.8-2.2 Hz, growing or undamped from 25 m/s on the double-wishbone samples) is
  gone. Two causes, two changes:
  - the lateral slope that turns the bushing load into a vertical (jacking) force is now
    taken at the contact patch, d(y_wc − R·sin γ)/dq with R = `wheel_radius_nominal`
    (the radius the contact query uses), instead of at the wheel centre, whose slope put
    the roll centre below the ground;
  - the corner model receives the prescribed travel acceleration, so its constraint
    stabilisation no longer lags the travel by about 25 deg at the oscillation frequency.
  Every L5 strut run with a corner model changes. L1-L4, the L5 penalty path and the
  strut path without a corner model are bit-identical.
- L5 strut / DAE path: the tire longitudinal force reacts on the wheel spin about the
  wheel-centre height (`wheel_radius_nominal` minus the tire penetration) instead of the
  effective rolling radius. Slip and the tire model keep the effective rolling radius;
  the penalty path is unchanged. The same drive or brake torque now gives a larger tire
  force on the strut path (about 5 % on `generic_sedan` in the R2 manoeuvre).
- Strut-path axle load transfer (`L5Reaction.R2_*`, a 0.8.1 known limitation with label
  `known_failure`) is back in the release verdict and passes the unchanged +/-2 % gate.

### `rack_travel` meaning by level

| Level | Channel meaning | Left turn |
|---|---|---|
| L2-L4 | Wheel angle times `steering_ratio` (dimensionless) | + |
| L5 `roadwheel` (default) | Channel is not the L5 steer command | n/a |
| L5 `rack_travel` | Physical +y displacement [m] | Geometry decides. Rear-of-axle rack: left turn is -y |

Product toe is `atan2(spin_x, spin_y)` with right-side `s=-1`.
On the T5 fixture (tie-rod x behind the wheel centre) product-toe + is ISO 8855 steer -.
VDSim does not flip rear-axle rack sign in code; that correction belongs to the builder.

## [0.8.1] - 2026-11-01

### Changed — BREAKING: L5 drive/brake torque reactions and the LuGre spin reaction
- L5 now returns each wheel's drive and brake torque reaction to a reaction body
  chosen per axle: `drive_reaction_front` / `drive_reaction_rear` (default
  `sprung`) and `brake_reaction_front` / `brake_reaction_rear` (default
  `unsprung`). L5 longitudinal load transfer now uses the CG height instead of
  (h_cg − R). Every L5 run with drive or brake torque changes.
- `unsprung` currently resolves like `sprung` on every path, the corner-linkage
  (multibody DAE) strut path included: the reaction goes to the chassis. An
  explicit `unsprung` key warns once per process; the unset brake default does
  not. The reaction through the knuckle (anti-dive / anti-squat from the link
  geometry) is planned for 0.8.2 together with the corner-model pitch fix.
- L5 with a LuGre tyre (the default `generic_pacejka` tyre included) changes:
  the LuGre contact branches never fed the tyre longitudinal force into the
  wheel spin equation, so the spin had no tyre reaction torque. Both the
  penalty and the strut branch now use the clamped force, as the L2 model does.

### Changed — BREAKING: an unknown level id is an error
- Every place that turns a level string into a model now goes through one
  factory, `create_dynamics_for_level()` (`core/include/vdsim/interfaces.hpp`,
  also `vdsim.create_dynamics_for_level`). The accepted ids are exactly `K`,
  `L0`, `L1`, `L2`, `L3`, `L4`, `L5` (case-sensitive). Any other string raises
  (`std::invalid_argument` in C++, `ValueError` in Python) with the accepted
  ids in the message; earlier releases built L2 without a word.
- `vdsim_realtime`: `K` and `L0` now build the kinematic bicycle (they built
  L2), and an unknown level stops the server at start-up.
- `VDSimPlant(level="L5")` and `vdsim_lab.Sim(level="L5")` open the free-3D
  model (`create_stunt_dof()`); `VDSimPlant` used to refuse `L5`.

### Added
- `free_3d_strut_force()` (read-only strut spring + bump-stop force per corner,
  N, compression positive, damping excluded; NaN off the strut path) and
  `free_3d_torque_reaction_targets()` (effective reaction body per key:
  `sprung`, `unsprung` or `equivalent`; empty outside L5), with Python bindings.
- `SolverParams.l5_spatial_suspension` is exposed to Python (read/write,
  default `False`), matching the C++ field that the L5 Python tests set.
- `vdsim.Level.L5_Stunt`, `vdsim.create_stunt_dof`, `SolverParams.stunt_physics`.
- L5 from Python runs with the `vdsim_realtime` L5 solver settings unless the
  caller picks finer ones: `stunt_physics` on, `max_substep_dt` at most
  `vdsim_plant.L5_MAX_SUBSTEP_DT`, and `max_substeps` raised so one outer step
  is never clamped (`vdsim_plant.level_solver_params`). The settings used are
  written to the result meta (`vdsim_plant.solver_record`).
- `CONTACT_SCOPE_BY_LEVEL["L5"] = "C2"`, measured by the contact-scope probe
  with every contact at its static-equilibrium penetration, so an L5 run can
  record a trace.

### Not supported in 0.8.1 (explicit errors)
- `linearize` with L5 raises `ValueError` ("L5 linearization is not supported
  in 0.8.1").
- `make_vec_session` / `VDSimVecEnv` with L5 raise `ValueError` ("L5 is not
  supported in VecSession in 0.8.1").
- L5 with suspension hardpoints is not wired from Python.

### Compatibility
- L1-L4 results, the RL observation/reward digests and the closed-loop
  evaluation dumps are bit-identical to 0.8.0.

### Known limitations
- The lumped drivetrain puts the reflected inertia I_m·G² into the wheel spin,
  so once the reaction is returned the rotor angular momentum shows up in the
  pitch moment about G times larger than the real I_m·G·α. Not fixed in 0.8.1.
- On the strut path `cg_height` is the sprung-mass CG height, so the CG of the
  whole car sits lower than `cg_height` (the four wheel particles ride at R).
- On the corner-linkage (multibody DAE) path the body pitches at steady speed
  without any input (present since 0.8.0); `brake_reaction_*: unsprung` there is
  not yet routed through the knuckle (see above). Both are 0.8.2 work.
- On the strut path (no corner model) the L5 axle load transfer comes out about
  1-3 % larger than the expected (m·a·h + ΣI·α)/L. It is not part of the 0.8.1 verdict:
  `L5Reaction.R2_*` carry label `known_failure` (reproduce with
  `ctest -L known_failure`) and are re-judged with the same gate in 0.8.2
  together with the `cg_height` meaning fix.
- `AeroElements.A3_SteadyAxleLoadL5` (label `known_failure` in 0.8.0) passes and
  is back in the canonical suite.
- The L5 penalty contact caps the tyre vertical stiffness at 80000 N/m
  (`core/src/free_3d_dynamics.cpp`, penalty branch): when the tyre file gives a
  stiffer tyre, the L5 static sink is larger than the file value implies. The
  strut contact path has no cap.
- Some Python scripts still pick their model from a level string themselves and
  send an unknown id to L2 without a word (unchanged in 0.8.1):
  `apps/doe/sweep_runner.py`, `apps/validation/iso_3888.py`,
  `apps/validation/iso_4138.py`, `apps/validation/iso_7401.py`,
  `apps/validation/run_validation.py`,
  `carla_integration/python/vdsim_carla_bridge.py`,
  `docs/figures_src/plot_theory_figures.py`.

## [0.8.0] - 2026-10-29

### Changed — BREAKING: the four lift keys now act on L5
- `aero_lift_front` / `aero_lift_rear` were ignored by the L5 (free 3D) model.
  They now press the body down at the front axle (x = 0) and the rear axle
  (x = -wheelbase) at ground height; drag stays at the CG unless
  `aero_drag_height` is set. Only L5 results change, and only for cars whose
  lift keys are non-zero: the catalog aero parts `aero.sedan`, `aero.sports`,
  `aero.fsk_formula` and `aero.race_car` (and the blueprints that use them).

### Added
- `aero.elements` in a vehicle file: named elements with `ClA`, `CdA`, `x`,
  `z` (and optional `y`), ISO 8855 axes, origin on the ground below the front
  axle. Each element acts at its own point: L1-L4 split it to the axles with
  the drag pitch moment, L3/L4 also split `y` by the track of each axle, L5
  applies it as a body wrench. Downforce scales with vx^2, drag with
  sign(vx) vx^2. `aero.elements` together with any of the four aero keys or
  `aero_drag_height` is a `ValueError`.
- `air_density` [kg/m^3] (default 1.225) for every aero path, and
  `aero_drag_height` [m] for the four-key path (unset = previous behaviour).
- `vdsim.compute_aero_loads(vp, vdsim.AeroState(vx))`, `vdsim.AeroElement`.
- Opt-in trace channels `aero_<name>_fz`, `aero_<name>_fx`, `aero_fz_total`,
  `aero_balance_front`, `aero_ld` (`enable_trace(extra_channels=("aero",))`);
  schema stays 0.5.
- `configs/vehicles/fs_aero_example.yaml` (illustrative, not a real car).
- Theory chapter `docs/theory/26_aero_elements.md`: inputs, axle split, what each
  level applies, limits.

### Compatibility
- Without `aero.elements`, `aero_drag_height` and `air_density`, L1-L4 results
  are bit-identical to 0.7.0 for every car, and L5 results are bit-identical
  for cars whose lift keys are 0; the RL observation/reward digests and the
  closed-loop evaluation dumps are unchanged.

### Known limitations
- L5 axle loads carry two core defects: tyre longitudinal forces act at the wheel centre with no drive/brake torque reaction on the body, and with a LuGre tyre the wheel spin equation has no tyre reaction torque. Together they bias longitudinal load transfer and the front axle share under aero drag. Check aero balance numbers on L1-L3 (see docs/theory/26_aero_elements.md). Both defects are fixed in 0.8.1.
  The original A3 L5 gate is kept as the ctest `AeroElements.A3_SteadyAxleLoadL5` with label `known_failure`; reproduce it with `ctest -L known_failure` (the validation preset and CI exclude this label).
  When the L5 core is fixed, the label is dropped and the test joins the canonical suite.
- The L3 output `Fz` is the internal quasi-static 7-DOF wheel load.
- L3/L4 downforce is added to the tyre loads only; it does not press the
  suspension (no body heave or pitch from aero).
- On L1/L2 an element `y` is ignored (one warning per process).

## [0.7.0] - 2026-10-28

First release published to PyPI (`pip install vdsim`).

### Changed — BREAKING: generic default vehicle, vehicle-specific presets removed
- **`VDSimPlant()` and `vdsim_plant.resolve_vehicle_config()` default to
  `generic_sedan`** (with `generic_pacejka`, the solver-default MF96 tyre). The
  previous default vehicle preset, its MF2002 tyre YAML + `.tir` and its MF96 tyre
  YAML are removed from the repository, the wheel and the sdist. Code that relied
  on the old default or named that preset must name a vehicle explicitly; a car
  whose parameters are not public is injected as below.
- A vehicle YAML without `tire_yaml` now gets `parts/tire/generic_pacejka.yaml`.
- No `.tir` ships in the wheel. MF2002 (`backend: mf2002`) needs the user's own
  `.tir`; the MF2002 tests run on the public synthetic
  `external/chrono_parity/sample_pac02.tir`.

### Added
- **`$VDSIM_PRIVATE_CONFIGS` for the plant**: `VDSimPlant(config=...)` searches
  `<root>/vehicles/` before the bundled presets, and a vehicle's `tire_yaml` is
  resolved in the vehicle's own root first — the rule `vdsim_rl` already used, now
  one function (`vdsim_plant.find_preset` / `preset_roots`) for both.
- Wheels for CPython 3.8 and 3.9 (3.8–3.12, Linux x86_64 and Windows AMD64).
- `tools/verify_wheel_packaging.py` checks wheels and sdists: it fails on a member
  naming a withheld source, on any `.tir`, on run-output directories, and on a wheel
  without the generic presets. The sdist excludes run-output folders.

### Added — `.vdtrace` run container + headless trace renderer
- **`.vdtrace` container** (`python/vdsim_trace.py`): one zip per simulation run —
  `manifest.json` + `channels/<name>.f64` (C-order little-endian float64, stored
  uncompressed so loading is a `np.frombuffer` reshape) + `overlays/<name>.json`.
  Ten channels (`t`, `pose`, `v_body`, `yaw_rate`, `u_steer`, `u_fx`, `wheel_F`,
  `wheel_mu`, `wheel_kappa`, `wheel_alpha`); the channel table is self-describing,
  so consumers select fields from the manifest instead of hardcoding a list.
- **Opt-in recording** (`VDSimPlant.enable_trace(path, decimation=N)` /
  `finalize_trace()`), default OFF. `decimation=None` targets a 100 Hz record rate,
  so a 1 kHz control loop stores 1 sample in 10 and a 20 Hz loop stores all of them.
- **Overlay pass-through** (`vdsim_trace.attach_overlay`): reference paths, lateral
  error, events and regions are attached after the run and stored verbatim. VDSim
  validates the `kind`/`name` envelope and never interprets the content, so
  scenario concepts stay out of the plant.
- **Reproduction metadata**: `repro` carries `vdsim_version`, `git_sha`, `param_hash`,
  `seed`, `dt_s` and `run_id`. `param_hash` covers plant parameters only (vehicle,
  tyre, road mu, dt) — runs of the same vehicle over different scenarios share a hash.
- **Headless renderer** (`python/vdsim_render.py`, `vdsim-render` CLI): BEV tracking
  camera with driven path, body rectangle, steered front wheels, velocity arrow,
  fixed HUD, per-wheel friction-utilization colour and a command time-series panel
  with a time cursor. GIF + preview PNG through the existing `[plot]` extra; MP4 only
  when `imageio-ffmpeg` is present. No GUI, no node/npm/browser.
- **Friction utilization is derived, not recorded**:
  `sqrt((Fx/(k_lon*mu*Fz))^2 + (Fy/(k_lat*mu*Fz))^2)` with `k_*` from manifest
  `tire.mu_aniso`, measured per tyre by `vdsim_plant.measure_mu_aniso()`. A trace
  without a `tire` block is rejected rather than defaulted to `[1, 1]`, which would
  under-report saturation on an elliptic tyre.
- `examples/demo_grip_loss.py` now records a trace and renders it — the contract's
  first consumer, and its self-check.
- Tests `trace_roundtrip` / `trace_render` on a committed golden fixture
  (`tests/fixtures/trace/golden_v0_1.vdtrace`); both run without the compiled core.
  Recording OFF costs -0.4 % of `step()` vs. the pre-hook baseline (gate: <= 1 %),
  ON at the default decimation +0.9 %; a 30 s trace renders in 51 s at 20 fps
  (`tools/bench_trace_overhead.py`).

### Added — load-dependent Re, camber contact migration & inverted tire interface
- **Effective rolling radius `Re(Fz)`** (Pacejka BREFF/DREFF/FREFF) across L1/L2/L3/L5:
  slip `= (omega*Re - vx)/vx`, so a free-rolling loaded tire reports `kappa = 0` (matches
  MF-Tyre/CarMaker). Initial wheel spin via `free_roll_wheel_spin` (vx/Re at static load)
  removes the t=0 phantom longitudinal force. Opt-in (`reff_*=0` -> `R0`, legacy unchanged).
- **Camber contact-point migration**: a cambered tire contacts on the leaning side
  (`contact_dy = crown_radius*sin g`), producing an overturning moment `Mx = Fz*contact_dy`
  fed into the L3/L5 roll DOF. Opt-in (`crown_radius=0` -> centreline contact, `Mx=0`).
- **Shared `tire_contact` module**: one definition of slip / Re / camber migration for every
  dynamics model (`vdsim/tire_contact.hpp::tire_contact_kinematics`).
- Tests `EffectiveRollingRadius*` / `NoPhantomForce*` (VALIDATION #16) and `CamberMigration*`
  (#17). New theory chapter 25 (tire contact & interface).

### Changed — tire interface inverted to kinematics-in / wrench-out (Phase 2)
- `ITireModel` gains `evaluate()` / `advance_bristle()` / `advance_relaxation()`, defined ONCE
  in the base (`tire_model.cpp`) and dispatching the force law through the virtual
  `compute()`; the base owns `TireParams` (via the `on_initialize()` hook), so Re / camber /
  belt / relaxation / LuGre work for every backend (MF96 / linear / MF2002). A new tire is now
  one `compute()` override. (Fixes a latent bug where a non-pacejka tire injected into
  seven_dof/14-DOF produced zero force.)
- `seven_dof` (and 14-DOF, which wraps it) own only the per-wheel `Transient` + `ContactInput`
  and keep integrator stabilization (lambda / Fx_hold / combined-slip clamp / kinematic blend /
  `Fx*Re`) vehicle-side. The transient advances at two cadences — bristle per RK4 stage,
  carcass relaxation per substep — to stay byte-stable. Backends/baselines byte-stable:
  IsoBaseline / Lugre / Belt / ChronoPac02Parity unchanged. Tests `TireInversion*`.
- **L1 bicycle also inverted** via per-tire individual contact: each axle is modelled as a
  per-tire contact at the per-wheel load (`ContactInput.Fz = 0.5*Fz_axle`), the wrench doubled
  for the axle force, so force law + Re see a consistent load (load-sensitive mu now at the
  true per-tire load). Byte-stable (load_sensitivity=0 default); gated under LuGre. free_3d
  (L5) stays on the shared path pending its re-founding as a full 6-DOF multibody model
  (design: `docs/design/L5_6DOF_MULTIBODY.md`).

### Added — multi-vehicle comparison tool (headless evaluation)
- `tools/vdsim_compare.py`: run the ISO maneuver set (step-steer / skidpad / DLC) across
  several vehicle presets and tabulate the objective metrics side by side — the comparison
  use case for multi-vehicle (vehicles run independently, metrics placed next to each other;
  no V2V interaction). Presets are catalog stems or `vehicle.<id>`; each uses its own
  blueprint tire by default, `--tire <stem>` forces a common tire. Writes `compare.csv` +
  a per-maneuver bar-chart `compare.png` (matplotlib, lab palette).
- `examples/maneuvers.py` maneuver functions now take an optional `veh=(vp,tp)` so any
  resolved vehicle can be driven (default unchanged). Test `multi_vehicle_compare`
  (`tests/scripts/test_compare.py`): two presets give distinct, finite step-steer responses.

### Added — L1 powertrain (drivetrain v2 on the bicycle)
- The drivetrain v2 engine map + N-speed gearbox + shift policy now runs on the L1 bicycle
  (previously L2/L3 only). Opt-in via the `powertrain:` block; the engine is advanced once
  per RK4 substep and its gear-dependent reflected inertia is added to the front/rear axle
  spin inertia. `engine_rpm()` / `current_gear()` / `set_shift_policy()` are live on L1.
  Default-off keeps the legacy flat torque, so the ISO baseline is unchanged.
- Tests `DrivetrainV2.L1*` (accel/upshift/sawtooth, idle-clutch launch, programmatic shift
  policy, flat-path-has-no-engine-state). Theory ch.22 scope updated.

### Changed — shared multibody math (Ld4 v0.6 M1)
- Extracted the rotation + corner-inertia math duplicated between the hard-joint corner DAE
  and the Featherstone revolute tree into `vdsim/multibody_math.{hpp,cpp}` (`rodrigues`,
  `axis_angle_to_R`, `corner_inertia_about_axis`, `lump_corner_about_axis`). Single source
  for the inertia model; behavior bit-identical (332 ctest).

### Added — multi-vehicle world runtime regression lock (#157)
- The realtime world already spawns N independent `SimSession`s, routes commands by
  `vehicle_id`, steps them in parallel, and broadcasts per-vehicle VDS1 state; verified
  end-to-end (`vdsim_realtime --scene=<materialized 2-vehicle>` → "world 2 vehicles @ 200 Hz").
- New regression test `MultiVehicle.*` (`tests/integration/test_multi_vehicle.cpp`, links the
  cosim `scene_loader`/`world_scenario`): `load_scene` parses an N-vehicle resolved world
  (ids/poses preserved); two side-by-side sessions stay isolated — a throttle/steer command to
  one vehicle does not perturb the other (the invariant the command demux relies on).

### Changed — part re-taxonomy step 2: body / aero / ride / chassis (BREAKING catalog)
- The monolithic `chassis` part (`vehicle_params_v1`) is split into **body** (mass /
  inertia / cg / layout), **aero** (drag / lift / frontal area), and **ride** (springs /
  dampers / ARB / roll-centre). The `chassis` part type now denotes the **suspension
  linkage** (the former `susp_kinematics` role: links + hardpoints + knuckle).
- Blueprint slots: `chassis` → `body` + `aero` + `ride`; `front_susp_kin` / `rear_susp_kin`
  → `front_chassis` / `rear_chassis`. Central definition in `python/catalog/slots.py`;
  resolver still merges everything into one `vehicle.yaml` so the C++/physics layer and the
  emitted config are unchanged (catalog-authoring refactor only). Schemas `body_v1` /
  `aero_v1` / `ride_v1`.
- All built-in parts + blueprints + manifest migrated; old `chassis.*` bundle and `susp.*`
  ids removed (clean break — old configs are incompatible). 328 ctest green.
- **Pending (GUI session, browser-verify):** `part_store.py` part-authoring templates +
  `gui/static/app.js` vehicle-edit "Chassis" tab still use the old taxonomy.

### Added — wheel-centre-relative knuckle schema (chassis kin)
- A chassis kin file may carry an optional top-level `knuckle:` block defining knuckle
  attachment points and the steering knuckle-arm point as offsets from the wheel centre;
  the topology parser resolves each to an absolute hardpoint `knuckle.<name>` / `knuckle.arm`.
  Additive — legacy kin files omit it, so the topology and the L4 hard-DAE dynamics are
  unchanged. Test `MultibodyTopology.KnuckleBlockWheelCenterRelative`; doc LD4_MULTIBODY §4.

### Added — user module plugins (build / check / register)
- Ship a C++ subsystem module as a runtime-loadable `.so` without forking the build. Plugin
  ABI `vdsim/module_plugin.hpp` (`VDSIM_REGISTER_*_MODULE` macros) + dlopen loader
  `load_module_plugin()` / `install_module()`. Templates in `templates/modules/`.
- Workshop tool `tools/module_workshop.py`: build a user `.cpp` (compiler errors surfaced as
  the cause), contract-check it with `vdsim_module_check` (ABI / kind / finite-shaped probe
  output → pass/fail + cause), and register the passed `.so` as a `module_plugin_v1` catalog
  part under the `gui_custom` package. Theory ch.24.
- Runtime consumption: a blueprint's `module_plugins:` list resolves into the vehicle config,
  and `install_module_plugins_from_yaml()` loads + installs each plugin after
  `initialize()` (wired into `vdsim_realtime`). So a registered module is usable in a scene
  like any part — uniform for all five kinds (incl. suspension/ARB).
- Tests: `ModulePlugin.*` (load + install + run + from-YAML), `module_workshop` (build/check/
  register + fail-with-cause). Sample `examples/modules/custom_brake.cpp`. **328 ctest.**
- GUI **Module Workshop** (setup "Modules" tab): pick a kind, download the template, point at a
  folder + module name, **Build & Check** (적격/문제 + cause), and **Register**. Endpoints
  `/api/module/{template,build_check,register}` wrap `tools/module_workshop.py`.

### Added — split powertrain / drivetrain parts (re-taxonomy step 1)
- Engine and transmission are now separable catalog parts: a `powertrain` part type
  (`powertrain_v1`, the engine block) and a `drivetrain` part (`drivetrain_v3`, gearbox +
  shift + diff). The resolver shallow-merges the `powertrain:` block by top key
  (engine/gearbox/shift) so the two parts compose into one powertrain. Additive — the
  combined `drivetrain_v2` part still works. Parts `powertrain.sedan_engine` +
  `drivetrain.sedan_gearbox`, blueprint `vehicle.sedan_split_powertrain`; covered by
  `test_catalog_resolver`.

### Added — catalog drivetrain_v2 part
- Schema `drivetrain_v2`: a drivetrain catalog part can carry a `powertrain:` block, which
  the resolver merges into the vehicle config (lands at the root for `parse_powertrain`).
  Part `drivetrain.sedan_v2` + blueprint `vehicle.sedan_powertrain`; previously the
  powertrain demo had to be loaded standalone via `from_yaml`. Covered by
  `test_catalog_resolver` (resolved L2 model runs a real engine).

### Fixed — open-diff reflected engine inertia
- The open differential now uses the correct coupled 2x2 axle mass matrix
  (`open_axle_spin_accel`): the carrier inertia `I_e` is geared to the wheel mean, so
  symmetric acceleration feels `I_e/2` per wheel while wheel-to-wheel differences stay
  free. The old `couple_open_axle_spin` blend was a no-op under symmetric accel (engine
  inertia invisible to straight-line launch) and pulled its inertia from the legacy
  final-drive reflection while the per-wheel divisor used the gearbox value — so with a
  powertrain enabled the reflected inertia could be dropped entirely. Both seven_dof (L2)
  and free_3d (L5). Legacy/no-powertrain path is bit-identical (tight ISO/accel/weight
  gates unchanged). Tests `DrivetrainV2.OpenDiffReflectsGearInertiaIntoSpin`,
  `OpenDiffInertia.EngineInertiaSlowsSymmetricLaunch`. Theory ch.22. **323 ctest.**

### Added — User-defined subsystem modules
- Replace any built-in subsystem with a custom one (C++ subclass or Python subclass):
  `BrakeModule` / `SteeringModule` / `DrivetrainModule` (L2/L3/L4/L5), `SuspensionModule` /
  `AntiRollBarModule` (L3/L4). Install via `model.set_*_module(obj)`; returns False where the
  level does not host that module. The interfaces (`vdsim/subsystems.hpp`) are exposed to
  Python via pybind trampolines; `SubsystemContext`/`DriverCmd`/`SteeringOutput`/
  `CornerInput`/`AxleDefl` are bound.
- Cadence: `begin_step(ctx, dt)` once per step (step-coherent state); `apply()`/
  `wheel_torque()`/`force()` once per RK4 stage (pure). Brake/drivetrain `wheel_torque` is a
  **signed** torque opposing wheel spin (FL,FR,RL,RR).
- A delegating wrapper reproduces the baseline bit-for-bit (`UserModules.WrapperIsTransparent
  {L2,L3}`); effect + cadence + level-scoping gated by `UserModules.*`. Sample
  `examples/user_brake_module.py` (Python ABS-style brake). Theory **ch.23**. **321 ctest.**

### Added — Drivetrain v2 (engine + gearbox, opt-in)
- `powertrain:` vehicle-config block enables a real powertrain on L2/L3 (absent -> legacy
  flat torque, ISO baseline unchanged). `powertrain.hpp`.
- **2D engine torque map** `T_peak(rpm, throttle)` (bilinear, domain-clamped; the
  closed-throttle row is engine braking). **N-speed gearbox**: engine RPM coupled to the
  driven-wheel speed, axle torque = `T_eng * gear * final_drive * efficiency`,
  **gear-dependent** reflected inertia `I*(gear*fd)^2`, idle floor + slipping launch clutch.
- **Shift policy**: built-in `manual` / `auto_rpm` (hysteresis) plus a **user-defined
  function** `f(ShiftContext) -> gear` via `set_shift_policy` (C++ `std::function`; pybind
  accepts a Python callable). Shift-time torque interrupt + lock-out.
- Accessors `engine_rpm()` / `current_gear()` (+ pybind). Theory **ch.22**; sample
  `configs/powertrain_sedan_demo.yaml`.
- Tests `EngineMap.*`, `PowertrainYaml.*`, `EngineGearbox.*`, `DrivetrainV2.*`.

### Added — tire / validation (post-0.5.1)
- Bicycle (L1) belt transient (MF + LuGre) — belt now on L1–L5. `BeltTransient.L1*`.
- `tire_forces_wheel()` accessor (tire-frame per-wheel force) + pybind; `TireFrame.*`.
- Chrono Pac02 parity gate (`external/chrono_parity/`, isolated): pure-long Fx ~2% +
  pure-lat Fy ~1% gated; `ctest -R ChronoPac02Parity`.
- ISO re-baseline (flat) + CI gate `IsoBaseline`.

## [0.5.1] — 2026-06-10 · tire layers: MF2002 `.tir` backend (T1) + belt transient (T2)

Adds a measured-coefficient steady-force backend and a carcass/belt transient layer
on top of the MF96 + LuGre stack. Both opt-in; the default MF96/LuGre preset is
unchanged (no ISO/L2/L3 force drift). GUI `.tir` import is deferred to v0.5.2.

### Added — T1 MF2002 backend
- `TireParams.backend` (`"mf96"` default | `"magic_formula"` | `"linear"`) + `tir_path`;
  `create_tire_from_params()` dispatch wired into every dynamics `initialize()`.
- MF2002 evaluator (`magic_formula_tire.cpp`) full combined slip ($G_{x\alpha}, G_{y\kappa}$
  + SVyk, combined $M_z$); `model_provides_combined_slip()` gates the host friction-ellipse
  clip so MF2002 / LuGre forces are not re-clipped.
- `from_yaml` selects the backend, so cosim + batch run a `.tir` directly. `.tir` files
  stay uncommitted (gitignore + confidential).
- Tests `Mf2002Catalog.*` (synthetic `.tir` written to temp at runtime).

### Added — T2 belt transient
- `vdsim/belt_tire.hpp` `belt_relax()`: first-order slip relaxation, $\tau = \sigma/|V_x|$,
  exact exponential update, frozen at standstill.
- Opt-in `TireParams.belt {enabled, sigma_lat, sigma_long}`; wired into seven_dof (L2 /
  L3-inner) and free_3d (L5), both the MF path (relax κ/α) and the LuGre path (relax slip
  velocity). **Default off.**
- Theory **ch.21** (belt transient). Tests `BeltTire.*`, `BeltTransient.*`,
  `BeltValidation.*` (steady unchanged, early response suppressed at t=τ, more lag at
  lower speed). **291/291 ctest green.**

### Validation
- **ISO re-baseline (flat)**: refreshed the sedan L2 LuGre ISO 7401/4138/3888 numbers
  in `VALIDATION.md` (stale neutral/0.63 g table → understeer 24.8 mrad/g, 0.85 g) after
  the LuGre-default + drivetrain-inertia force changes.
- **CI gate** `tests/integration/test_iso_baseline.cpp` (`ctest -R IsoBaseline`): locks
  the four force-sensitive step-steer metrics (ψ̇_ss, peak, overshoot, a_y_ss) on the
  shipped default preset so future force drift fails the build. **292/292 ctest.**

### Decision
- Keep VDSim's own lean tire stack; Chrono Pac02 (BSD-3) is a cross-validation
  *reference*, not a dependency. No permissive OSS belt model exists → T2 is in-house
  from Pacejka 3rd ed. Ch.7/9.

### Deferred
- bicycle (L1) belt wiring (lowest value); Chrono Pac02 parity gate (needs Chrono build);
  GUI `.tir` import (v0.5.2 GUI bundle).

## [0.5.0] — 2026-06-09 · terrain + L5 general driving (headless / batch / cosim)

Generalizes the v0.4 Ld5 stunt body to driving on arbitrary ground. GUI terrain
load + L5 Play and a stunt-scene authoring panel are deferred to v0.5.2.

### Added
- **L5 on terrain**: hub-consistent per-wheel contact unified across Flat / SplitMu /
  Inclined / Rough / **Heightmap** (`wheel_world_positions` + `hub_penetration`).
- **CurvedGround**: banked circular turn in x-y (radius about a centre, banked inward;
  centripetal normal) — `create_curved_ground`, cosim `stunt.ground == banked`.
- Terrain scenes: `terrain_hill_demo.yaml` (heightmap), `banked_grade_demo.yaml`
  (inclined plane), `banked_oval.yaml` (curved banked turn).
- `tools/bake_synthetic_hill.py` + `assets/terrain/hill_demo.bin` (61×41 Gaussian hill).
- `materialize_scene_file` forwards `terrain` (resolved absolute) + `rough_amp/rough_wl/iso_class`.
- Theory **ch.20** (Ld5 stunt EOM + loop entry speed).
- Tests `tests/integration/test_terrain_l5.cpp`: no-sink, hill climb, settle on
  flank, brief airborne over a cliff, uphill coast, bank-induced roll, banked turn
  holds line. **273/273 ctest green.**

### Deferred (v0.5.2)
- M4 GUI terrain load + L5 Play; M5c GUI stunt authoring panel (render-only today).

## [0.4.0] — 2026-06-09 · stunt (Ld5) + multibody (Ld4); folds v0.3 catalog + drivetrain

(v0.3 was never tagged; its catalog + drivetrain + LuGre work ships in this release
alongside the v0.4 stunt/multibody additions below.)

### Added — v0.4 (3D stunt + multibody)
- **Ld5 free 3D body** (`Free3DDynamics`, `level=L5`): 6-DOF quaternion attitude,
  Newton–Euler body-frame EOM, per-wheel MF96/LuGre in the wheel **contact frame**
  (valid inverted), penalty normal-force contact + airborne phase.
- **Stunt scenarios**: ramp jump (`jump_ramp_demo.yaml`) and vertical loop
  (`vertical_loop_demo.yaml`); `RampGround` / `LoopGround` providers; loop entry
  speed `v_min = √(5gR)`.
- **Ld4 hard-joint multibody M1–M7** (`multibody.hpp`): TA / MP / DW / 5-link
  topologies, Baumgarte travel, K&C sweep charts, Adams CSV cross-check (5 gains, 5% rtol).
- **Theory ch.20** (Ld5 stunt EOM + loop entry speed); multibody ch.13/14.
- Tests: `Stunt/*` (jump airborne interval + landing, loop completes / mid-arc
  contact / slip balance / wheel-spin bound), `tests/integration/test_l5_driving.cpp`.

### Changed — v0.4 (cleanup)
- GUI `app.html` (4873 L) externalized: `<style>`→`static/app.css`,
  `<script>`→`static/{util,minimap,fields,manual}.js` (shell ~250 L); `/static/` route.
- Removed legacy `vehicles`-format scene loaders, legacy L3 stunt rail mode, and dead
  GUI route aliases; hoisted shared low-speed blend constants to `vdsim/low_speed.hpp`.

### Added — v0.3 (catalog + drivetrain)
- User guide `docs/CATALOG_AND_PHYSICS.md` (catalog, scenes, GUI API, drivetrain,
  LuGre); mkdocs nav + README links.
- Drivetrain engine rotational inertia (`engine_rotational_inertia`) reflected to
  wheels; open-diff carrier coupling (`drivetrain_inertia.hpp`).
- LuGre dynamic tire (`TireParams.lugre`, MF96 steady-state envelope); opt-in.
- ctest `EngineInertiaSlowsLowMuWheelSpinup`, `LuGreTire/*`, `TireYaml.LuGreRoundtrip`.

### Added (v0.3)
- Parts catalog (`configs/catalog/`, scenes, maneuvers); `vdsim_realtime --scene=` only.
- GUI catalog API (`/api/catalog`, `/api/scene`, simconfig v3).
- `tools/import_part_pack.py` stub + `python/catalog/pack_import.py` (collision check, optional install).
- ctest: `catalog_resolver`, `scene_materialize`, `catalog_api`, `import_part_pack`.

### Changed
- Legacy `configs/vehicles|tires|scenarios/` removed; examples/docs use catalog presets via `vdsim_lab`.

### Tests
- 201/201 ctest green.

## [0.2.3] — polish

### Fixed
- Full kinematics warning list in sidebar; setup API rejects invalid L3 suspension stems (400).
- L3 level switch resets suspension defaults; fleet launch uses relative susp paths in world YAML.
- `plant.log` tail scan after first full read; cosim stop clears stale warnings.

### Added
- Sample `configs/scenarios/l3_sedan_kinematics.yaml`; ctest `l3_scenario_susp_paths`.

### Tests
- 191/191 ctest green.

## [0.2.2] — modal + cwd + pre-launch warnings

### Fixed
- Edit modal kinematics dropdown uses L3-native list only (preview API unchanged for schematic).
- `vdsim_realtime` launched with `cwd=REPO` for relative suspension paths.
- L3 fleet with missing or topology-only suspension stems surfaces pre-launch warnings.

## [0.2.1] — parts contract hotfix

### Fixed
- `fsk_formula` fleet defaults use L3-native kinematics YAML (`dw_front_sports` / `5link_rear_sports`).
- Saved scenarios persist `configs/suspensions/*.yaml` paths; cosim resolves stem-only refs.
- Fleet suspension selectors gated to L3; infra sensors labelled authoring-only.

### Added
- L3 attachable suspension filter on `/api/suspension/list`; kinematics attach warnings in GUI status.
- ctest `cosim_multi_vehicle` smoke; `SuspensionFactory.RejectsTopologyOnlyYaml`.

### Tests
- 190/190 ctest green.

## [0.2.0] — composable vehicle + scene GUI

### GUI & authoring
- Full-screen `app.html`: fleet tree, 3-tab scenario setup, telemetry, edit modal
  (chassis/suspension/brake/steer/drivetrain/tire/actuator/sensors).
- Suspension 3D preview + hardpoint links; wheel roll animation.
- Data-comms panel (HTTP I/O, UDP telemetry, co-sim controls).
- simconfig v2 (fleet, path, cosim, infra sensors); scenario YAML save/load.
- Part registry API (`GET /api/parts/registry`); fleet `front_susp` / `rear_susp`.

### Runtime
- Multi-vehicle shared world in `vdsim_realtime` (VDS1 vehicle_id).
- L3 native kinematics attach from suspension YAML (`--front-susp` / `--rear-susp`).
- Subsystem deadtime on brake/steer/drive channels.

### Removed
- Legacy `gui/index.html` viewer (all routes serve `app.html`).

### Tests
- 188/188 ctest green (adds `SuspensionFactory.DispatchesByYamlType`).

## [0.1.0] — first public release

Experimental / pre-release. Validated on analytic + ISO standard +
cross-model/cross-tool self-consistency evidence (see `docs/VALIDATION.md`); not
yet cross-validated against a commercial reference on real-vehicle data.

### Vehicle dynamics (C++ core, ISO 8855 RH, wheel order FL=0,FR=1,RL=2,RR=3)
- Ladder models: Lk kinematic, Ld1 bicycle, Ld2 7-DOF, Ld3 14-DOF.
- Pacejka MF96 tire (load sensitivity, relaxation length, camber thrust/Mz,
  combined-slip friction ellipse) + linear fallback.
- Ld4 hardpoint kinematics: double-wishbone / MacPherson / trailing-arm /
  5-link, lookup + native solvers; Adams CSV importer.
- Contact providers: flat, split-mu, inclined, two-tone rough, ISO 8608 PSD,
  heightmap terrain.
- Drivetrain (FWD/RWD/AWD, open/locked/LSD diff, final drive), brake bias/EBD,
  aero, anti-roll bars, road slope/bank load transfer + jacking.
- Low-speed handling (L1/L2/L3): kinematic-dynamic blend below 3 m/s (lateral
  states cross-fade to the slip-free kinematic bicycle, removing the tire-slip
  singularity so the car no longer wobbles, drifts or oscillates when steering or
  stopping at parking speed) plus a viscous brake-hold creep damper that holds the
  car on a grade (cm/s creep) without ringing. Validated dynamics above 3 m/s are
  unchanged. See `docs/design/LOW_SPEED_HANDLING.md`.

### Tooling & interfaces
- Python API (`vdsim` pybind module) + fluent experiment layer (`vdsim_lab`):
  Vehicle / Tire / Road / Maneuver / Sensors builders, metrics, CSV/TUM logging.
- Batch / campaign runner (sweep + Monte Carlo) → summary CSV.
- Sensor models (GNSS/INS/IMU/wheel-speed/steer, noise+bias+delay, mount-pose).
- Operating-point linearization (A,B export); in-loop observer slot.
- Real-time runtime (`vdsim_realtime`, VDS1 binary protocol) — VDSim's single
  real-time application for SIL/HIL/co-sim; the web viewer subscribes to it and
  relays control (one plant, one source of truth). Python protocol mirror.
- FMI 2.0 Co-Simulation export (L2/L3 FMUs) + import of any CS FMU.
- Three.js web viewer + experiment authoring builder + suspension editor.
- CARLA bridge (VDSim physics ↔ CARLA render/sensors).
- ISO 7401 / 4138 / 3888-2 validation maneuvers; DoE runner.

### Platforms
- Cross-platform: builds and runs on Linux (g++/clang) and Windows (MSVC;
  Winsock2 sockets) — 187/187 ctest verified on both.

### Validation
- 187/187 ctest green; FMI round-trip Δ=0; ISO 8608 PSD RMS within tolerance per
  road class. See `docs/VALIDATION.md` for the benchmark matrix and honest
  limitations.

[0.2.0]: https://github.com/Onlyti/VDSim/releases/tag/v0.2.0
[0.1.0]: https://github.com/Onlyti/VDSim/releases/tag/v0.1.0
