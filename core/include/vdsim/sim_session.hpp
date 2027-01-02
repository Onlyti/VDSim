// SimSession — mode-agnostic simulation kernel.
//
// Owns the dynamics + ground + actuator + sensor-delay layers and one tick of
// the loop: latched input -> actuator -> step -> sensor. It carries no clock and
// no I/O, so every run mode is a thin wiring on top of the same kernel:
//   - experiment / external-step: caller calls set_input()+tick() in its own loop
//   - real-time free-run:        a RealTimeRunner paces tick() to the wall clock
//   - scenario replay:           a loop feeds set_input() from a file
//
// set_input() latches the command (ZOH) so an asynchronous command stream
// (e.g. UDP) is decoupled from the fixed-dt tick, exactly like an ECU/actuator
// holding the last command. set_input()/state() are mutex-guarded so a producer
// thread and the sim thread can run concurrently.
#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <tuple>
#include <vector>

#include "vdsim/actuator.hpp"
#include <string>

#include "vdsim/contact.hpp"
#include "vdsim/control.hpp"
#include "vdsim/control_converter.hpp"
#include "vdsim/interfaces.hpp"
#include "vdsim/params.hpp"
#include "vdsim/sensors.hpp"
#include "vdsim/snapshot.hpp"
#include "vdsim/state.hpp"
#include "vdsim/veh_network.hpp"

namespace vdsim {

enum class SessionKind {
    Standard,       // L4 cascade + default low-speed kinematic blend on L2
    DirectControl,  // latched CmdL1 direct to dynamics; plant low-speed shaping
};

struct SimConfig {
    ActuatorParams    actuator      {};      // physical actuator (lag, rate, sat)
    SensorParams      sensors       {};      // sensor noise model
    VehNetworkParams  veh_network   {};      // ECU/CAN deadtime + drop (default: identity)
    double            sensor_delay_s {0.0}; // feedback transport delay (0 = none)
    double            nominal_dt    {0.005}; // for delay-buffer sizing
    SessionKind       session_kind  {SessionKind::Standard};
    // DirectControl only: wheel-torque totals [Nm] that map to throttle = 1 /
    // brake = 1 when the actuator filters the CmdL1 torque channels.  <= 0 =
    // derive from VehicleParams (max_motor_torque*final_drive_ratio, max_brake_torque).
    double            drive_torque_ref {0.0};
    double            brake_torque_ref {0.0};
};

// Thread-safe snapshot of one tick's result (true + measured state plus the
// dynamics diagnostics needed for logging / the co-sim STATE packet).
struct SimOutput {
    State  state    {};                  // true plant state
    State  measured {};                  // sensor-delayed (controller feedback)
    double sim_time {0.0};
    double ax {0.0}, ay {0.0};           // body accel (ax_body_est / ay_body_est)
    double az {0.0};                     // body vertical accel (az_body_est); 0 on planar models
    double roll {0.0}, pitch {0.0};      // roll_angle_qs / pitch_angle_qs
    double heave_z {0.0};                // sprung-CG heave [m] about the settled ride height
    ContactArray contacts {};            // the wheel contacts this tick was stepped with
    std::array<double, NUM_WHEELS> Fz {{0,0,0,0}};
    std::array<Vec3, NUM_WHEELS>   tire_forces {};       // body-frame per wheel [N]
    std::array<Vec3, NUM_WHEELS>   tire_forces_wheel {}; // contact / wheel frame [N]
    std::array<double, NUM_WHEELS> slip_ratio {{0,0,0,0}};
    std::array<double, NUM_WHEELS> slip_angle {{0,0,0,0}};
    std::array<double, NUM_WHEELS> wheel_mu {{0,0,0,0}};
    std::array<double, NUM_WHEELS> wheel_mu_peak {{0,0,0,0}};
    std::array<double, NUM_WHEELS> wheel_alpha_peak {{0,0,0,0}};
    std::array<double, NUM_WHEELS> wheel_kappa_peak {{0,0,0,0}};
    double rack_torque {0.0};
    double steer_applied {0.0};     // realized steer after actuator [rad]
    double throttle_applied {0.0};  // realized throttle after actuator [0,1]
    double brake_applied {0.0};     // realized brake after actuator [0,1]
    SensorMeas sensors {};        // noisy/biased measured signals (identity if disabled)
    // L5 hardpoint path (48c): per-wheel camber/toe [rad] (= free_3d_wheel_camber/toe,
    // product toe sign of theory 14 section 14.16) and hardpoint coordinates [m] in the
    // vehicle design frame (see WheelHardpoints). A wheel without a corner model on the
    // L5 strut path -- and every wheel of L1-L4 -- has 0, valid false and count 0.
    std::array<double, NUM_WHEELS> wheel_camber {{0, 0, 0, 0}};
    std::array<double, NUM_WHEELS> wheel_toe {{0, 0, 0, 0}};
    std::array<bool, NUM_WHEELS> wheel_kin_valid {{false, false, false, false}};
    std::array<WheelHardpoints, NUM_WHEELS> hardpoints {};
};

/**
 * @brief L5 static aero reference of the last reset (work order 51).
 *
 * Filled by the in-reset settle run, which runs only when some aero element has
 * a non-zero ride slope or an aero module is attached (ran = false otherwise).
 */
struct AeroReference {
    bool        ran {false};        ///< a settle run happened at the last reset
    double      ref_z {0.0};        ///< body-origin world z [m]
    double      ref_pitch {0.0};    ///< body pitch [rad] (ISO + nose down)
    double      ref_roll {0.0};     ///< body roll [rad]
    bool        settled {false};    ///< the 48b settle condition held for 0.5 s
    double      t_settle {0.0};     ///< settle-run time when it held [s] (limit if not)
    std::string unmet;              ///< channels not settled at the limit ("" if settled)
};

namespace detail { struct AeroSettleTestAccess; }

// R5: runtime domain randomization.  Stored on the session and applied at the
// next reset(): the dynamics is re-initialized in place and the friction the
// ground reports is scaled, so nothing is re-allocated (no new contact
// provider, no new plant object) and an RL rollout can randomize per episode.
struct DomainRandomization {
    double mass_scale           {1.0};   // mass + sprung mass + inertia together
    double mu_scale             {1.0};   // ground friction multiplier
    double tire_stiffness_scale {1.0};   // B_long, B_lat, cornering_stiffness
    double tire_mu_scale        {1.0};   // TireParams::mu_nominal
    double sensor_delay_s       {-1.0};  // [s], <0 = keep the configured value
    // Actuator channels.  Rebuilt at reset() from the as-built ActuatorParams,
    // so the scales never compound across episodes.
    double steer_delay_scale    {1.0};   // x steer ChannelActuator::dead_time_s
    double steer_tau_scale      {1.0};   // x steer ChannelActuator::tau_s
    double rate_limit_scale     {1.0};   // x rate_limit on all three channels
    double brake_deadzone_add   {0.0};   // [-] added to brake dead_zone (pad wear)
};

/**
 * @brief Options of SimSession::reset(const State&, const ResetOptions&) (0.9.1).
 *
 * The defaults reproduce reset(const State&) exactly.
 */
struct ResetOptions {
    bool   has_steer0 {false};  ///< preload the steering actuator output
    double steer0     {0.0};    ///< road-wheel steer the actuator starts at [rad]
};

class SimSession {
public:
    SimSession(std::unique_ptr<IVehicleDynamics> dyn,
               std::unique_ptr<IContactProvider> ground,
               const VehicleParams& vp, const TireSetup& ts,
               const SolverParams& sp, const SimConfig& cfg = {});
    SimSession(std::unique_ptr<IVehicleDynamics> dyn,
               std::unique_ptr<IContactProvider> ground,
               const VehicleParams& vp, const TireParams& tp,
               const SolverParams& sp, const SimConfig& cfg = {})
        : SimSession(std::move(dyn), std::move(ground), vp, TireSetup(tp), sp, cfg) {}

    void reset(const State& s0);
    /**
     * @brief reset(s0) plus options (0.9.1): has_steer0 starts the steering
     * actuator at steer0 instead of 0.
     * @throws std::invalid_argument when steer0 is not finite
     */
    void reset(const State& s0, const ResetOptions& opt);

    // R8: capture / restore everything this session carries between ticks --
    // state, diagnostics, latched command, actuator memory, feedback delay
    // line, sensor noise model and the tire relaxation transients.  See
    // snapshot.hpp for what is deliberately out of scope.
    SessionSnapshot snapshot() const;
    void            restore(const SessionSnapshot& s);

    // R7: put a spawn pose on this session's ground before resetting to it.
    // settle_on_ground() mutates the pose in place; reset_settled() does both.
    void  settle_on_ground(State& s);
    State reset_settled(const State& s0);

    // Latch a domain-randomization spec; it takes effect on the next reset().
    // mu_scale applies from the very next tick.
    void set_randomization(const DomainRandomization& d);
    DomainRandomization randomization() const;

    // Swap the actuator parameters on a live session.  Unlike construction this
    // keeps every actuator memory, so dead time / lag / rate limit / dead-zone
    // can change *during* an episode (degradation, fault injection).  The next
    // reset() returns to the as-built parameters with DomainRandomization
    // applied -- this setter is an in-episode override, not a new baseline.
    void set_actuator(const ActuatorParams& p);
    ActuatorParams actuator() const;

    // Retune the L5-L8 cascade (speed/accel PI, pure-pursuit lookahead, yaw-rate
    // PI) on a live session.  Integrators and pursuit progress are kept; a
    // reset() keeps the new gains.  Throws std::invalid_argument on a negative
    // or non-finite gain.  No effect on a DirectControl session, which latches
    // CmdL1 and never runs the cascade.
    void set_cascade_gains(const CascadeGains& g);
    CascadeGains cascade_gains() const;

    // R6: this session's stochastic stream (sensor noise).  Re-armed at every
    // reset(), so episode k with the same seed is bitwise identical no matter
    // what ran before it.  Unset = the SensorParams seed from construction.
    void set_seed(unsigned seed);

    // Latch the command (thread-safe). Subsequent ticks use it until replaced.
    void set_input(const CmdL4& u);
    // Latch any ladder-level command (CmdL1..CmdL8). Levels above L4 are cascaded
    // to CmdL4 each tick by the CascadeController using the measured-state feedback.
    void set_input(const ControlInput& u);

    // Advance one fixed-dt step: latched cmd -> actuator -> step -> sensor.
    void tick(double dt);

    State  state() const;             // true plant state (pull)
    State  measured_state() const;    // sensor-delayed state (controller feedback)
    SimOutput output() const;         // full thread-safe snapshot (state + diagnostics)
    double sim_time() const;
    double seconds_since_last_input() const;  // for failsafe (wall clock)

    const VehicleParams& vehicle_params() const { return vp_; }

    // Access the (initialized) plant — e.g. to install user module plugins post-construct.
    IVehicleDynamics& dynamics() { return *dyn_; }

    // L5 static aero reference of the last reset (work order 51).
    AeroReference aero_reference() const;

    /**
     * @brief Set an external body-frame force/moment at a CG-relative point (0.9.1 A3).
     *
     * Effective CG moment is moment + point.cross(force). Linearly ramps from the
     * current applied load over ramp_s [s] (0 = immediate). Throws
     * std::invalid_argument on non-finite input, ramp_s < 0, unsupported dynamics
     * model (H3), or planar models (L1/L2) given non-zero Fz, Mx, My, or point.z()
     * (H3); on throw the session state is unchanged.
     * @param force   body-frame force [N]
     * @param moment  body-frame moment [N m]
     * @param point   application point in body frame relative to CG [m]
     * @param ramp_s  linear ramp duration [s] (>= 0)
     */
    void set_external_load(const Vec3& force,
                           const Vec3& moment = Vec3::Zero(),
                           const Vec3& point = Vec3::Zero(),
                           double ramp_s = 0.0);

    /**
     * @brief Clear the external body load to zero over ramp_s [s] (0.9.1 A3).
     * @param ramp_s  linear ramp duration [s] (>= 0; 0 = immediate)
     */
    void clear_external_load(double ramp_s = 0.0);

private:
    friend struct detail::AeroSettleTestAccess;
    void apply_randomization_locked();
    void run_aero_settle_locked(const State& s0);

    std::unique_ptr<IVehicleDynamics> dyn_;
    std::unique_ptr<IContactProvider> ground_;
    std::unique_ptr<IVehNetwork>      network_;   // ECU/CAN network (deadtime + drop)
    ActuatorModel     actuator_;
    ActuatorParams    base_actuator_ {};  // as-built; randomization rebuilds from this
    SensorDelay       sensor_;
    SensorModel       sensors_;
    CascadeController cascade_;   // Lc5-L8 → CmdL4 (with measured-state feedback)
    VehicleParams vp_;

    // R5 baseline (randomization always starts from the as-built parameters).
    VehicleParams       base_vp_ {};
    TireSetup           base_ts_ {};
    SolverParams        base_sp_ {};
    double              base_sensor_delay_s_ {0.0};
    double              nominal_dt_ {0.005};
    SensorParams        base_sensors_ {};
    unsigned            seed_ {0};
    bool                has_seed_ {false};
    DomainRandomization rand_ {};
    bool                rand_dirty_ {false};
    double              mu_scale_ {1.0};

    mutable std::mutex mtx_;
    ControlInput latched_ {CmdL4{}};
    State  true_state_ {};
    State  meas_state_ {};
    double ax_ {0.0}, ay_ {0.0}, roll_ {0.0}, pitch_ {0.0}, rack_ {0.0};
    double az_ {0.0}, heave_z_ {0.0};
    ContactArray contacts_ {};
    double steer_applied_ {0.0}, throttle_applied_ {0.0}, brake_applied_ {0.0};
    std::array<double, NUM_WHEELS> Fz_ {{0,0,0,0}};
    std::array<Vec3, NUM_WHEELS>   tire_forces_ {};
    std::array<Vec3, NUM_WHEELS>   tire_forces_wheel_ {};
    std::array<double, NUM_WHEELS> slip_ratio_ {{0,0,0,0}};
    std::array<double, NUM_WHEELS> slip_angle_ {{0,0,0,0}};
    std::array<double, NUM_WHEELS> wheel_mu_ {{0,0,0,0}};
    std::array<double, NUM_WHEELS> wheel_mu_peak_ {{0,0,0,0}};
    std::array<double, NUM_WHEELS> wheel_alpha_peak_ {{0,0,0,0}};
    std::array<double, NUM_WHEELS> wheel_kappa_peak_ {{0,0,0,0}};
    SensorMeas sensors_meas_ {};
    // DirectControl longitudinal channel: torque normalisation and the last
    // non-zero per-wheel share, so delayed / lagged torque keeps its distribution.
    double drive_ref_ {0.0}, brake_ref_ {0.0};
    std::array<double, NUM_WHEELS> w_drive_ {{0.25, 0.25, 0.25, 0.25}};
    std::array<double, NUM_WHEELS> w_brake_ {{0.25, 0.25, 0.25, 0.25}};
    std::array<double, NUM_WHEELS> w0_ {{0.25, 0.25, 0.25, 0.25}};
    double sim_time_ {0.0};
    SessionKind session_kind_ {SessionKind::Standard};
    std::chrono::steady_clock::time_point last_input_tp_ {std::chrono::steady_clock::now()};
    // Work order 51: in-reset aero settle run (L5).
    AeroReference aero_ref_ {};
    bool   aero_settle_force_ {false};   // test hook: run it with no slope / module
    // Work order 51b: user-module fault boundary. tick_index_ counts tick() calls since
    // the last reset / restore; a fault freezes the published output and refuses ticks.
    long long   tick_index_ {0};
    bool        module_fault_ {false};
    std::string module_fault_msg_;
    void*       module_latch_ {nullptr};   // detail::ModuleFaultLatch* (nullptr: no modules)
    bool        fault_kin_valid_ {false};
    decltype(SimOutput::wheel_kin_valid) fault_kin_ok_ {};
    decltype(SimOutput::wheel_camber)    fault_camber_ {};
    decltype(SimOutput::wheel_toe)       fault_toe_ {};
    decltype(SimOutput::hardpoints)      fault_hardpoints_ {};
    /** @brief Clear the module fault (reset / restore). */
    void clear_module_fault_() noexcept;
    /** @brief Capture the L5 wheel kinematics output() reads live (only with user modules). */
    void capture_fault_kinematics_();
    /** @brief After a dynamics step: throw std::invalid_argument when a module faulted. */
    void raise_if_module_fault_();
    double aero_settle_limit_s_ {8.0};   // 48b limit [s]; test hook may shorten it
    bool   in_aero_settle_ {false};      // re-entry guard
    // 0.9.1 A3: external body load ramp state (protected by mtx_).
    ExternalBodyLoad ext_start_ {};
    ExternalBodyLoad ext_target_ {};
    ExternalBodyLoad ext_current_ {};
    double           ext_ramp_s_ {0.0};
    double           ext_elapsed_ {0.0};
    bool             ext_ramping_ {false};
    bool             ext_active_ {false};
};

struct FrictionMapConfig {
    double z {0.0};
    double base_mu {1.0};
    std::vector<std::tuple<double, double, double>> x_bands;
    std::vector<PolygonMuPatch> polygons;
    double blend_distance {1.0};
};

std::unique_ptr<IContactProvider> make_friction_ground(const FrictionMapConfig& cfg);

struct DirectControlSessionOptions {
    FrictionMapConfig friction;
    double nominal_dt {0.001};
    // Ladder level of the plant behind the direct-control seam.
    // "K"/"L0" kinematic, "L1" bicycle, "L2" 7-DOF (default, historical
    // behaviour), "L3" 14-DOF ride, "L4" 14-DOF + KC tables.
    // The control contract does not change with the level.
    std::string level {"L2"};
    // Actuator chain between the latched command and the plant.  Default =
    // identity (bit-identical to a session without it).  Steering is filtered
    // always; the CmdL1 torque channels are filtered as normalised throttle /
    // brake once a throttle or brake channel is non-trivial.
    ActuatorParams actuator {};
    // Wheel-torque totals [Nm] equal to throttle = 1 / brake = 1; <= 0 = derive
    // from the vehicle (max_motor_torque*final_drive_ratio, max_brake_torque).
    double drive_torque_ref {0.0};
    double brake_torque_ref {0.0};
};

std::unique_ptr<SimSession> make_direct_control_session(
    const VehicleParams& vp,
    const TireSetup& ts,
    const SolverParams& sp,
    const DirectControlSessionOptions& opts = {});

}  // namespace vdsim
