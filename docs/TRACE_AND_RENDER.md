# Trace and render

Recording a run to one `.vdtrace` file and rendering it later. This section was moved from the top-level README in 0.9.0.


A run can be recorded to a single `.vdtrace` file and rendered later, with no GUI,
no node/npm and no browser. Recording is opt-in and off unless enabled:

```python
plant.enable_trace("run.vdtrace", seed=0, run_id="demo")   # off unless called
...                                                        # step() as usual
path = plant.finalize_trace()
```

- `enable_trace(path, decimation=None, seed=None, run_id=None, producer=None, tags=None, role="plant")` —
  one sample is offered per `step()`, taken *before* the step is integrated, so the
  pose is the state at `t` and `u_steer` / `u_fx` are the command held over
  `[t, t+control_dt)`. Returns the resolved decimation.
- `decimation=None` picks the smallest N whose record rate stays at or above 100 Hz
  (1 kHz control → N=10; a 20 Hz loop stays at N=1 and loses nothing).
- `finalize_trace()` flushes channels, freezes the manifest and closes the file;
  it returns the written path (`None` when recording was never enabled).
- The container is a zip: `manifest.json` + `channels/*.f64` + `overlays/*.json`.
  That one file is enough to render — no re-simulation, no results file.
- The manifest declares `schema_version` (the writer emits `"0.5"`; the fields
  each version added are listed below) and a required `role`, either
  `"plant"` (the simulator under verification) or `"predictor"` (the same code
  driven as an optimiser's internal model). `enable_trace` defaults to `plant`
  because `VDSimPlant` *is* the plant; a producer that builds a
  `vdsim_trace.TraceWriter` directly must pass `role=` — there is no default,
  so a predictor run cannot be recorded as plant evidence by omission.
  Reading a legacy `0.1` trace still works: a missing `role` resolves to
  `plant` with one warning. A `0.2` or later trace without one is an error.
  The renderer prints the role in the HUD and never branches on it.

## Render presets

A preset decides *which view* of one trace is drawn. It is renderer
configuration, not trace content, so presets never change what a `.vdtrace`
holds. `overview` is the built-in — BEV, driven path, optional reference path,
speed, steer and longitudinal command:

```bash
vdsim-render run.vdtrace                      # overview is the default
vdsim-render run.vdtrace --list-presets
vdsim-render run.vdtrace --preset my.yaml     # user preset (.yaml/.yml/.json)
vdsim-render run.vdtrace --panels speed,u_fx  # CLI wins over the preset
```

- Resolution order: **CLI option > user preset file > built-in default**. A user
  preset only has to state what it changes; the rest is inherited from the
  built-in named by `extends` (default `overview`).
- A preset declares panel channels, labels, y-ranges and BEV layer visibility.
  `speed` is derived from `v_body`; every other panel names a trace channel.
- A channel the trace does not carry drops its panel silently — the same preset
  works on a run recorded with a channel subset. Mark a panel `required: true`
  to turn that omission back into an error.
- Panel positions and the BEV axis coordinate system are fixed. Data autoscale
  is allowed; text, legend or panels leaving the frame is a failure and
  `render()` reports it in `layout_violations`.
- `control` and `tire_limit` are contracted but not implemented, and
  `road_contact` is reserved until the core resolves full contact normals.
  Those names are refused rather than stubbed.

```yaml
# my.yaml — everything not named here is inherited from overview
name: steer_only
panels:
  - channel: u_steer
    label: delta
    ylim: [-0.5, 0.5]
bev:
  waypoint: false
  view_half_m: 45.0
```

Scenario knowledge is attached after the run as **overlays**. VDSim validates the
`kind` / `name` envelope and stores the object without interpreting it, so a newer
producer can write overlays that today's renderer ignores:

```python
import vdsim_trace
vdsim_trace.attach_overlay(path, {"kind": "path2d", "name": "intended_path",
                                  "xy": [[0.0, 0.0], [4.0, 0.0]]})
vdsim_trace.attach_overlay(path, {"kind": "region", "name": "mu_patch", "mu": 0.35,
                                  "polygon": [[40, -30], [60, -30], [60, 30], [40, 30]]})
```

The renderer takes one trace and writes a GIF plus a preview PNG (matplotlib +
pillow, from the `[plot]` extra):

```bash
vdsim-render run.vdtrace --out run.gif --fps 20     # installed wheel
PYTHONPATH=python python3 -m vdsim_render run.vdtrace --out run.gif   # cloned tree
```

Options: `--png` preview path · `--stride` frame stride · `--fps` · `--dpi` ·
`--title` · `--mp4` (only when `imageio-ffmpeg` is installed). Controller
horizons add `--sidecar` / `--view-half` / `--preview-frame` (below).

The bird's-eye frame shows the reference path (dashed, from a `path2d` overlay;
omitted when absent), the driven path, a body rectangle sized from manifest
`geometry`, front wheels turned by the recorded steering command, a velocity
arrow, per-wheel friction-utilization colour, a HUD in fixed screen coordinates,
and the `u_steer` / `u_fx` time series with a current-time cursor. Axis limits
come from `geometry`, never from autoscale, so the scale never drifts between
frames.

The single-run view also carries two fixed-screen instruments: a steering-wheel
dial whose rotation is the recorded road-wheel angle multiplied by manifest
`geometry.steer_ratio`, and a speedometer in km/h. The speedometer scale is fixed
for the whole trace (rounded up in 20 km/h steps), so neither needle changes
meaning between frames. These instruments are part of the headless matplotlib
output; they do not add node/npm/browser dependencies.

End to end — record, attach overlays, render:

```bash
PYTHONPATH=build/python:python python3 examples/demo_grip_loss.py \
    --out demo.gif --keep-trace
```

## Overlaying several runs

Pass two or more traces and the renderer draws them in one view — one camera, one
clock, a colour per run and the driven path in that same colour:

```bash
vdsim-render base.vdtrace tuned.vdtrace wet.vdtrace --out compare.gif \
    --labels "base,tuned,wet" --alpha 0.5
```

- Runs are aligned by **time**, not by sample index: every run is interpolated at
  the frame time, so traces recorded at different `dt`, or of different length,
  still overlay correctly. Yaw is unwrapped first, so a heading near ±π does not
  swing the long way round.
- A run whose trace ends early holds its final pose, fades to 35 % alpha, is
  marked `(ended)` in the HUD, and stops extending its path.
- `--alpha` (body fill, default 0.55) and `--path-alpha` (default 0.9) set how
  much of an overlapped vehicle shows through. `--colors` overrides the palette,
  `--labels` the legend (default: manifest `run_id`, else the file stem).
- Camera: `--follow fit` (default) is a static square window holding every route;
  `--follow 1` tracks that run with the usual geometry-derived window.
- `--speed` sets playback rate relative to wall-clock (`--stride` is single-run
  only). Each run's whole route is drawn faintly underneath; `--no-ghost` removes it.
- Body colour is spent on run identity, so grip moves to the wheels: a tyre
  outline turns red once its utilization crosses 0.8. The right-hand panels
  overlay every run's `u_steer` / `u_fx` and max utilization on one shared time axis.
- The preview PNG is taken at the frame of **maximum divergence** between runs,
  not at an arbitrary time.

End to end — the same manoeuvre at three friction levels, recorded to three
traces and overlaid from the files alone:

```bash
PYTHONPATH=build/python:python python3 examples/demo_compare_runs.py --out compare.gif
```

## Controller horizons — waypoint / target / prediction

Three curves get routinely conflated under the word "reference". They are
different objects, and the renderer keeps them apart by name — in the code, in
the sidecar keys and in the legend:

- **waypoint** — the global route the run has to follow. Time-invariant, one per
  scenario, carried by a `path2d` overlay and drawn once as a dashed grey line.
  The overlay `name` may be `waypoint`, `reference_path` or `ref_path`; the
  first is preferred, the other two stay accepted for older traces.
- **target (MPC input)** — the reference horizon handed to the controller at
  *this* step (N+1 points). Time-varying: the point spacing follows the planned
  speed, so it compresses under braking. Blue with markers, so the spacing is
  readable.
- **prediction (MPC output)** — the horizon the controller solved for at this
  step (N+1 points). Time-varying; on a failed solve it is whatever the solver
  returned. Orange, switching to thick red while the solver status is non-zero.

`target` and `prediction` are `(K, N+1, 2)` arrays and the trace container's
channel table is a whitelist of scalar / fixed-width rows, so they travel in a
**sidecar** `.npz` beside the trace rather than inside the container:

```
run.vdtrace          # the trace, renderable on its own
run.qp.npz           # optional horizons sidecar, picked up automatically
```

| key | shape | meaning |
| --- | --- | --- |
| `t` | (K,) | step time [s] — matched to trace samples by nearest time, not by index |
| `tgt_XY` | (K, N+1, 2) | target horizon, world frame [m] |
| `pred_XY` | (K, N+1, 2) | prediction horizon, world frame [m] |
| `status` | (K,) | solver status, `0` = success |
| `solve_ms` | (K,) | solve time [ms] — optional, shown in the HUD |
| `tgt_v` | (K, N+1) | planned speed along the target [m/s] — optional |
| `ego_XY` | (K, 2) | rear-axle position per step — optional, used to fit the view |

Only the first four keys are required, and the sidecar as a whole is optional:
without one the renderer behaves exactly as it did before, and the two horizon
artists are never created.

- Write the horizons in the **world** frame. A controller solving in an ego or
  Frenet frame has to undo that transform first. The check is that
  `pred_XY[k, 0]` lands within ~0.1 m of the vehicle's rear-axle position at
  step `k` — if it does not, the frame is wrong.
- Record a failed solve as it happened: keep that step's `pred_XY`, NaN
  included, instead of holding the previous one. The renderer skips non-finite
  points; overwriting them hides the failure the video is meant to show.

```bash
vdsim-render run.vdtrace --out run.gif --view-half 100 --preview-frame first-fail
```

- `--sidecar` names the `.npz` explicitly. The default is the trace path with
  its suffix swapped for `.qp.npz` (`run.vdtrace` -> `run.qp.npz`) when that
  file exists, and no sidecar otherwise; passing the flag turns a missing file
  into an error instead of a silent skip.
- `--view-half` sets the bird's-eye half-window [m]. The default window is
  derived from the wheelbase (~6 wheelbases) and is far shorter than an MPC
  horizon, so a 100 m horizon leaves the frame unless the window is widened.
- `--preview-frame util-peak` (default, unchanged) puts the preview PNG at the
  friction-utilization peak; `first-fail` puts it at the first non-zero solver
  status, printing a note and falling back to the peak when the run never
  failed.
- A run containing any failed solve also gets `<out>_firstfail.png` written next
  to the GIF, whatever `--preview-frame` says, and the BEV carries a
  `QP FAIL (status=N)` banner for as long as the status is non-zero.
- Failure times are marked on the command panel as vertical spans, merged over
  consecutive failing steps. They come from an `event` overlay named `qp_fail`
  when the producer attached one, and from the sidecar `status` array otherwise.

All three flags are single-run only — overlay mode ignores them.

## Replay in 3D — `vdsim_render3d`

The bird's-eye view above is flat by construction. A run recorded at schema
`0.3` also carries attitude, ride height, body accelerations and the road
contacts, and `python/vdsim_render3d.py` replays that in three dimensions from
the trace file alone — no simulator, no scenario, no re-run:

```bash
PYTHONPATH=python python3 -m vdsim_render3d run.vdtrace \
    --out results/replay --cameras quarter,side,chase \
    --stride 5 --fps 20 --rt1 force,accel,saturation,normal
```

End to end, record and replay in one script:

```bash
python3 examples/demo_replay3d.py --out results/replay3d
```

The 2D renderer is untouched: `vdsim_render` and `vdsim_render3d` are separate
modules that share only the container reader, so an existing BEV render of the
same trace and preset stays byte-identical.

**Render tiers.** `RT0` is always on — body box, four steered wheels, the ground
grid and the driven trajectory. `RT1` is opt-in per layer through `--rt1`:

| layer | draws | needs |
| --- | --- | --- |
| `force` | per-wheel contact-force arrows | `wheel_F` |
| `accel` | the CG acceleration vector | `a_body` |
| `saturation` | wheel colour by friction utilization | `wheel_F`, `wheel_mu` |
| `normal` | per-wheel road normals at the contact points | `wheel_road_normal` |
| `refpath` | the `path2d` overlay, dashed | a `path2d` overlay |

`--rt1 all` turns them all on. Suspension links, tyre deformation and contact
pressure (RT2) are **not** drawn: the trace has no input for them, so drawing
them would mean inventing one.

Vector lengths are fixed constants — `--force-scale` (N per drawn metre),
`--accel-scale` (m/s² per drawn metre) and `--normal-scale` (drawn length of the
unit normal), all printed on every frame. Nothing autoscales per frame: if the
same arrow length meant different things at different times the video would be
misleading in a way that is very hard to notice.

**Cameras are a combination, not a list.** A camera is
`mount` × `aim` × `offset` × `projection` × `follow_attitude`; the six names are
aliases over that:

| alias | mount | aim | projection | note |
| --- | --- | --- | --- | --- |
| `bev3d` | vehicle | vehicle | ortho | top-down, the 3D counterpart of the 2D BEV |
| `side` | vehicle | vehicle | ortho | for reading roll, pitch and ride height |
| `quarter` | vehicle | vehicle | persp | three-quarter, the default |
| `chase` | vehicle | vehicle | persp | behind the car |
| `map_fixed` | world | fixed_point | persp | whole trajectory in one frame |
| `map_track` | world | vehicle | persp | fixed viewpoint, follows the car |

`follow_attitude` defaults to `yaw`. Roll and pitch are deliberately **not**
followed: a camera that rolled with the body would keep the horizon level and
make the attitude unreadable, which is the one thing a 3D replay is for.

**One file per camera, one pass over the trace.** `--cameras quarter,side`
writes `<run_id>__<preset>__<camera>.mp4` plus a preview PNG for each; there is
no grid composite, because splitting the resolution makes the HUD unreadable.
Loading, decimation and the utilization derivation happen once regardless of how
many cameras are drawn, so the total is `base + N × draw`. Measured on a 30 s L3
run (600 frames, ailab-12): load+prep `0.19 s` either way, draw `13.3 s` for one
camera and `41.3 s` for three.

`ffmpeg` is used when it is on `PATH` and is never bundled. Without it the
render still succeeds, writing a PNG sequence and printing the one-line command
that assembles it.

**Older traces degrade instead of lying.** A `0.2` trace has no `pose_zrp`, so
the player draws `z = 0`, `roll = pitch = 0`, prints the reason once and labels
every frame. And when `contact_scope` is `C0`/`C1` the core never read the road
normal's x/y, so the normal layer carries a `normal: display-only` badge — a
tilted road drawn over flat physics is exactly the frame that would otherwise
pass review.

## Trace schema `0.3` — what a 3D replay needs recorded

Recording is still opt-in and still costs nothing when off (measured `+0.08 %`
of `step()` on the OFF path against the previous revision; the gate is 1 %).
What `0.3` adds:

- `model_level` (`L1`..`L5`) and `contact_scope` (`C0`/`C1`/`C2`) in the
  manifest, both **required**. The level is what lets a reader tell "this model
  has no roll" from "the roll was never recorded"; the scope declares how far
  the road normal actually reaches into the physics.
- `geometry` gains `mass_kg`, `cg_height_m`, `wheel_radius_m`, `wheel_width_m`
  and `body_lwh_m`. A 3D renderer sizes the body box, the wheel cylinders and
  the CG vector from these — without them it would be guessing, and a guessed
  body box is a picture that is quietly wrong.
- five channels: `pose_zrp` (z, roll, pitch), `a_body` (ax, ay, az),
  `wheel_road_dz`, `wheel_road_normal`, `wheel_travel`.

`a_body` comes straight from the dynamics. It is not the derivative of
`v_body`: at `dt = 1 ms` that difference is mostly noise, and its magnitude
would change with the decimation setting.

**A level that does not have a quantity does not record the channel.** An L2
(7-DOF) run has no ride model, so it writes no `pose_zrp` at all rather than a
column of zeros — a reader must be able to tell absence from zero, and the
writer refuses a channel the declared level cannot produce.

The plant picks its level at construction, and the control contract
`u = [delta_rad, Fx_total_N]` is the same at every level:

```python
from vdsim_plant import VDSimPlant

plant = VDSimPlant(config="generic_sedan.yaml", level="L3")   # 14-DOF ride model
plant.reset([0, 0, 0, 22.0, 0, 0])
plant.enable_trace("run.vdtrace", seed=0, run_id="demo")
...
plant.finalize_trace()
```

`level` is one of `L1`..`L5`; `L5` is the free-3D model on its penalty
contact (no hardpoints) and runs with the `vdsim_realtime` L5 solver settings.
Any other level string is a `ValueError` here and in every core entry point
(`K` and `L0` are also accepted by the session builders). L5 linearization
and L5 in `VecSession` are refused explicitly (still so in 0.8.3).

`0.1` and `0.2` traces stay readable. A `0.3` file that omits any of the
required fields is an error, not a warning.

## Trace schema `0.4` — whether hardpoints were attached

`0.4` adds one required manifest field, `kinematics_attached` (bool). It is the
value the suspension-hardpoint attach actually returned for that run, not a
guess from which YAML files exist. The physics of L3 and L4 differ only when
hardpoints are attached, so this field is what tells a reader whether an L3/L4
trace carries suspension kinematics.

- A `0.4` trace without `kinematics_attached` is an error.
- A `0.3` or older trace reads with the value unknown (`None`) and one warning.
  It is never read as `false`.
- `level="L4"` with no hardpoints is refused when the session is built
  (`ValueError`), so no L4 trace can carry L3 physics. `VDSimPlant` has no
  hardpoint input and refuses `level="L4"` for the same reason. An
  `Experiment` config gets hardpoints with
  `kinematics: {front: mp_front_sedan, rear: ta_rear_sedan}`.

## Trace schema `0.5` — which channels the model actually computed

`0.5` records two channels at every level, `rp_rate` (rad/s, `[n,2]` = roll
rate, pitch rate) and `wheel_travel` (m, `[n,4]`), and adds one required manifest
field, `channel_validity`, saying per channel whether the model computed it.

- Values are `modeled` or `not_modeled@<level>`; the level must equal the
  manifest `model_level`.
- The source is `IVehicleDynamics::models_channel()`, a pure virtual every
  dynamics model declares in the core. It is not derived from the level number:
  L5 stroke exists only with `l5_spatial_suspension`.
- L1 and L2 (and K/L0) model neither channel: both are recorded as exactly
  `0.0` and marked `not_modeled@L1` / `not_modeled@L2`. A `0.0` there means
  "not modeled", not "flat ride"; readers and renderers label it "not modeled".
- L3 and above read the rates from the integrated roll and pitch states
  (`state.angular_velocity`), never by numerically differentiating anything.
- A `0.5` trace without `channel_validity` is an error, and the writer refuses
  non-zero data under a `not_modeled` channel.
- A `0.4` or older trace reads with validity `unknown` and one warning. It is
  never read as `modeled`. The `0.1`–`0.4` fixtures are unchanged;
  `golden_v0_5.vdtrace` is the `0.5` fixture.
