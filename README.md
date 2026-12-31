# VDSim

**English** · [한국어](https://github.com/Onlyti/VDSim/blob/main/README.ko.md)

### A vehicle-dynamics plant you can `pip install` — Pacejka tyres, five model levels from a bicycle to hardpoint suspension, and the control interface your controller already speaks.

[![PyPI](https://img.shields.io/pypi/v/vdsim.svg)](https://pypi.org/project/vdsim/)
[![build](https://github.com/Onlyti/VDSim/actions/workflows/build.yml/badge.svg)](https://github.com/Onlyti/VDSim/actions/workflows/build.yml)
[![license](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](https://github.com/Onlyti/VDSim/blob/main/LICENSE)
![status](https://img.shields.io/badge/status-pre--release-orange.svg)

![An L5 VDSim car with a double-wishbone front and a 5-link rear drives over a left-side hump, through a lane change and into a stop; the camera sits behind the front-left wheel and every arm, tie rod and spring moves with the joint positions the solver outputs each tick; red, green and blue arrows are the tyre forces Fx, Fy, Fz in the tyre frame](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/hero_l5_suspension.webp)

<sub>Rendered from a real L5 run: the arms, tie rod and coil-over are drawn at the hardpoint positions VDSim returns every step, and the red, green and blue arrows are the longitudinal, lateral and vertical tyre forces (Fx, Fy, Fz in the tyre frame) it computes at each contact point — nothing is keyframed. Script: [`make_hero_l5.py`](https://github.com/Onlyti/VDSim/blob/main/docs/assets/readme/make_hero_l5.py).</sub>

## VDSim in three pictures

**1 · Five model levels, one string.** The same input drives a bicycle model, a 7-DOF car or a
14-DOF ride model. Their planar response agrees; each level up adds what the one below lacks
(roll, pitch, ride, then hardpoint kinematics at L4 and a free 3D body at L5) — at almost no cost in speed.

![Same lane change at L1, L2 and L3: yaw and slip agree, roll appears from L2, all faster than 60x real time](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/fidelity_ladder.png)

**2 · Plug in at your controller's level.** Commands range from per-wheel torque (torque vectoring, ESC)
through pedals and acceleration/speed targets up to speed + curvature. VDSim lowers each one to the
actuators, so an ACC, a Pure Pursuit tracker and an MPC can all drive the same car unchanged.

![Control ladder Lc1 to Lc8, with speed traces for four command levels and a 40 m curvature command](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/control_ladder.png)

**3 · Sweep, don't guess.** Eight cars, one per road friction, run the same lane change with the
same driver. From mu 0.7 up they stay between the cones; below that they slide out. All eight 14-DOF
runs take under a second on one core, and the same inputs give the same bytes, so a sweep is a
reproducible experiment. The full friction × speed grid (72 runs, ~7 s) is
[here](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/sweep_mu_speed.png).

![Eight cars on mu 0.3 to 1.0 run the same double lane change at 18 m/s with the same pure-pursuit driver; high-friction cars stay in the cones, low-friction cars slide out](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/readme/sweep_bev.gif)

<sub>All figures are produced by real VDSim 0.8.3 runs (generic sedan; open-loop inputs in 1 and 2,
pure-pursuit driver with no throttle or brake in 3); scripts:
[make_readme_figs.py](https://github.com/Onlyti/VDSim/blob/main/docs/assets/readme/make_readme_figs.py),
[make_sweep_bev.py](https://github.com/Onlyti/VDSim/blob/main/docs/assets/readme/make_sweep_bev.py).</sub>

---

## See it in 3D

Install the wheel and open the built-in browser 3D viewer (vendored Three.js, no extra packages):

```bash
pip install vdsim
python -m vdsim_livemonitor serve --open        # opens live 3D view at http://127.0.0.1:8790
```

Then run a 14-DOF vehicle from Python — `monitor=True` streams straight to that tab (drop it for ~60x headless speed on SSH/CI):

```python
from vdsim_plant import VDSimPlant

plant = VDSimPlant(level="L3", monitor=True, monitor_pace=1.0)
state = plant.reset([0, 0, 0, 15.0, 0, 0])      # X, Y, yaw, vx, vy, yaw rate

for _ in range(400):                            # 20 s at the default 50 ms step
    steer, fx = my_controller(state)            # <-- your MPC / RL policy / PID
    state = plant.step([steer, fx])             # u = [road-wheel angle rad, total Fx N]

plant.close()
print(state["vx"], state["roll"], state["wheel"][0]["Fz"])
```

Prefer a one-line headless check or full interactive driving?

- **Headless quick plot:** `pip install "vdsim[plot]" && vdsim-quickstart` (writes `run.csv` and `run.png`; replay any `.vdtrace` in 3D with `vdsim-render3d`).
- **Interactive Web GUI (source checkout):** `python gui/server.py` — live 3D force vectors, keyboard/wheel driving, and hardpoint editor.

More: [Experiment API](https://github.com/Onlyti/VDSim/blob/main/docs/EXPERIMENT_API.md) (sensors, roads, metrics) ·
[RL guide](https://github.com/Onlyti/VDSim/blob/main/docs/RL_GUIDE.md) · [all run modes](https://github.com/Onlyti/VDSim/blob/main/docs/RUNNING.md)

---

## Why VDSim

| | |
|---|---|
| **First result in seconds** | `pip install vdsim` → live 3D view or Python loop immediately. Pre-built wheels for Linux and Windows, Python 3.8–3.12. No licence server, no compiler. |
| **One API, five fidelity levels** | Move from a bicycle model to 14-DOF ride or hardpoint suspension by changing one string: `level="L1"` ... `"L5"`. Commands from per-wheel torque up to speed + curvature (`CmdL1` ... `CmdL7`) go into the same session, so your controller code does not change. |
| **Grip loss from a standard tyre model** | Pacejka Magic Formula (MF96 / MF2002 `.tir` files), LuGre friction and belt-relaxation transients. The tyre-force layer matches an independent implementation (Chrono Pac02, same `.tir` file) within ~0.8 %. When your controller asks for too much, the car slides. |
| **Fast and deterministic** | ~60x real time at 14-DOF on one CPU core (headless). The same seed gives the same bytes, so 1 000-run parameter sweeps and RL training are reproducible. |

### Where it sits

| | Kinematic bicycle model | **VDSim** | Commercial vehicle-dynamics suite |
|---|---|---|---|
| Install | copy 30 lines | `pip install vdsim` | licence + installer |
| Cost | free | free, Apache-2.0 | paid |
| Tyre saturation / drift | No | Yes (Pacejka / LuGre) | Yes |
| Load transfer, roll, pitch | No | Yes (L2–L5) | Yes |
| Suspension hardpoints | No | Yes (L4–L5) | Yes |
| Runs inside your Python loop / RL env | Yes | Yes | Limited |
| Validated against a real vehicle | — | **Not yet** ([status](#validation-status)) | Yes |

---

## Pick a fidelity level

| Level | Model | DOF | Use it for |
|---|---|---|---|
| **L1** | Single-track bicycle | 5 | path tracking, MPC prototyping |
| **L2** | Seven-DOF, per-wheel Pacejka | 7 | drift, μ-split, traction / ABS / ESC logic |
| **L3** | Fourteen-DOF ride | 14 | load transfer, roll and pitch, rough roads |
| **L4** | L3 + suspension hardpoints | 14 + kinematics | camber / toe / roll-steer design studies |
| **L5** | Free 3D body | 6-DOF body + wheels | jumps, airborne, large body motion |

All five take the same input and return the same state, so you can train on L2
and test on L3 without touching your code.

---

## What you can do with it

| | |
|---|---|
| ![Web GUI](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/evidence/review/gui-captures/07-run-sim-t8.png) | ![Hardpoint editor](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/evidence/review/gui-captures/03-build-l4-hardpoint.png) |
| **Drive it live.** Web GUI with 3D view, per-wheel forces and slip, keyboard or steering-wheel input (`python gui/server.py` from source). | **Design the suspension.** Move hardpoints, see camber and toe curves update, run the car on them. |
| ![16 parallel RL environments](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/rl/vec_grid_end.png) | ![Grip-loss replay](https://raw.githubusercontent.com/Onlyti/VDSim/main/docs/assets/demo_grip_loss_preview.png) |
| **Train RL.** Vectorised env (`VDSimVecEnv`), 16 cars per process, automatic resets on spin-out or off-track. [RL guide](https://github.com/Onlyti/VDSim/blob/main/docs/RL_GUIDE.md) | **Replay any run.** Every run can be saved to one `.vdtrace` file and rendered later to GIF / MP4 / 3D — no re-simulation. [Trace & render](https://github.com/Onlyti/VDSim/blob/main/docs/TRACE_AND_RENDER.md) |

Also included: YAML parameter sweeps with crash isolation and resume
([campaigns](https://github.com/Onlyti/VDSim/blob/main/docs/design/BATCH_RUNNER.md)), a real-time UDP runtime for SIL / HIL,
FMI 2.0 export, and a CARLA bridge (VDSim drives the chassis, CARLA renders).

```mermaid
flowchart LR
  C["Your controller<br/>MPC · RL · PID"] -- "u = steer, Fx" --> V["VDSim plant<br/>L1 to L5"]
  V -- "state, wheel forces, sensors" --> C
  V -- "monitor=True" --> M["Live 3D browser<br/>Three.js"]
  V -- ".vdtrace" --> R["Offline render<br/>GIF · MP4 · 3D"]
  V -- "UDP / FMI 2.0" --> H["SIL · HIL · Simulink"]
  V -- "pose" --> K["CARLA<br/>camera · LiDAR"]
```

---

## Validation status

VDSim is **pre-release research software**. What is and is not checked —
every claim has a test you can run: **[docs/VALIDATION.md](https://github.com/Onlyti/VDSim/blob/main/docs/VALIDATION.md)**.

- **Checked:** analytic solutions, ISO manoeuvres (step steer, ramp steer,
  double lane change), consistency between levels, tyre forces against Chrono Pac02.
- **Not yet:** full-vehicle comparison with a commercial suite, comparison with
  real-vehicle measurements.

---

## Install from source

C++17 compiler, CMake >= 3.16 (>= 3.21 for the validation preset), Python >= 3.10.

```bash
cmake -B build -DVDSIM_BUILD_PYTHON=ON
cmake --build build --config Release
cd build && ctest -C Release
```

Details, Windows notes and the pinned validation preset: [docs/RUNNING.md](https://github.com/Onlyti/VDSim/blob/main/docs/RUNNING.md).

## Documentation

Full docs and theory: **https://onlyti.github.io/VDSim/**

| Topic | Where |
|---|---|
| Run modes (API, batch, real-time UDP, FMI) | [RUNNING.md](https://github.com/Onlyti/VDSim/blob/main/docs/RUNNING.md) |
| Vehicles, parts catalog, tyre and aero options | [CATALOG_AND_PHYSICS.md](https://github.com/Onlyti/VDSim/blob/main/docs/CATALOG_AND_PHYSICS.md) |
| Trace format, renderer, 3D replay | [TRACE_AND_RENDER.md](https://github.com/Onlyti/VDSim/blob/main/docs/TRACE_AND_RENDER.md) |
| Parameter sweeps | [BATCH_RUNNER.md](https://github.com/Onlyti/VDSim/blob/main/docs/design/BATCH_RUNNER.md) |
| What is validated | [VALIDATION.md](https://github.com/Onlyti/VDSim/blob/main/docs/VALIDATION.md) |
| Roadmap | [ROADMAP.md](https://github.com/Onlyti/VDSim/blob/main/docs/ROADMAP.md) |

Conventions: SI units · body frame ISO 8855 (X forward, Y left, Z up) · world ENU ·
wheels FL 0, FR 1, RL 2, RR 3.

## Development

VDSim is developed with AI-assisted coding tools (including Claude, Antigravity,
and Codex) under human direction. Physics models, APIs, and changes are gated by
automated C++/Python tests, analytic checks, and cross-solver comparisons
([docs/VALIDATION.md](https://github.com/Onlyti/VDSim/blob/main/docs/VALIDATION.md)).

## License

Apache-2.0. FMI 2.0 headers are BSD-2-Clause (Modelica Association). Third-party
dependencies (Eigen, yaml-cpp, spdlog, GoogleTest) keep their own licences.
