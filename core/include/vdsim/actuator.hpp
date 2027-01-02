// Actuator dynamics + sensor delay layer.
//
// Sits between the control ladder (lowered to CmdL4) and the plant: filters the
// commanded throttle/brake/steer into the *realized* command with dead-time,
// first-order lag, rate limit, saturation, steering friction (LuGre), and brake
// dead-zone + temperature fade.  SensorDelay models feedback-path latency.
//
// Plant-non-invasive: callers wrap dyn.step() —
//     CmdL4 realized = act.apply(desired, speed, dt);
//     dyn->step(realized, contacts, dt);
//     State meas = sensor.apply(dyn->state(), dt);   // fed to the controller
//
// All effects default OFF (zero delay/lag/rate/friction) -> identity, so this is
// backward-compatible.  See docs/references/actuator_nonlinearity.md.
#pragma once

#include "vdsim/snapshot.hpp"
#include <memory>
#include <vector>

#include "vdsim/control.hpp"
#include "vdsim/state.hpp"

namespace vdsim {

// User-defined channel stage.  Runs after the built-in chain of its channel
// (dead zone, dead time, backlash, lag, rate limit, saturation) on that chain's
// output; leave the built-in fields at their defaults to replace the chain.
// The prototype held in ChannelActuator is never stepped: every ActuatorModel
// clone()s its own running instance, so per-env sessions never share state.
class IChannelModel {
public:
    virtual ~IChannelModel() = default;
    virtual double step(double u, double dt) = 0;
    virtual void   reset() = 0;
    virtual std::unique_ptr<IChannelModel> clone() const = 0;
    // Snapshot support (optional): flat state vector, any length.
    virtual std::vector<double> get_state() const { return {}; }
    virtual void set_state(const std::vector<double>&) {}
};

// Per-channel first-order-plus-dead-time + rate limit + saturation.
struct ChannelActuator {
    double dead_time_s {0.0};      // pure transport delay L [s] (0 = none)
    double tau_s       {0.0};      // first-order lag time constant [s] (0 = none)
    double rate_limit  {0.0};      // max |d(output)/dt| per s (<=0 = disabled)
    double dead_zone   {0.0};      // input dead-band [-]; cmd below it -> 0, then
                                   // rescaled (throttle pedal tip-in / brake pad
                                   // clearance). Applies to one-sided 0..1 channels.
    double out_min     {-1e12};    // saturation
    double out_max     { 1e12};
    double backlash    {0.0};      // play / rate-independent hysteresis width [-]
                                   // (full band: output follows the input only
                                   // after it has moved width/2 past the output);
                                   // sits between dead time and the lag. 0 = off.
    std::shared_ptr<const IChannelModel> user;   // optional user stage (see above)
};

// LuGre dynamic friction (Stribeck + presliding hysteresis + stick-slip).
struct LuGreParams {
    bool   enabled {false};
    double sigma0 {1.0e4};         // bristle stiffness [N m/rad]
    double sigma1 {1.0e2};         // bristle damping
    double sigma2 {0.4};           // viscous coefficient
    double Tc     {1.0};           // Coulomb torque [N m]
    double Ts     {1.6};           // static (breakaway) torque [N m]
    double ws     {0.05};          // Stribeck velocity [rad/s]
};

// Steering actuator: dead-time + (servo+LuGre OR first-order lag) + rate + sat.
struct SteerActuator {
    ChannelActuator ch;            // dead_time, tau (lag mode), rate_limit, sat
    LuGreParams     friction;      // if enabled -> torque-servo model with LuGre
    double inertia  {0.02};        // steering inertia at road-wheel angle [kg m^2]
    double servo_kp {60.0};        // position servo gain (torque per rad)
    double servo_kd {6.0};         // servo damping (torque per rad/s)
};

// Brake actuator: channel (incl. dead-zone for pad clearance) + mu(T) fade.
struct BrakeActuator {
    ChannelActuator ch;            // ch.dead_zone models pad clearance fill
    // Temperature-dependent friction (brake fade). Disabled -> mu scale = 1.
    bool   thermal_enabled {false};
    double heat_coeff {0.0};       // dT += heat_coeff * brake_cmd * |speed| * dt
    double cool_coeff {0.0};       // dT += -cool_coeff * (T - T_ambient) * dt
    double T_ambient  {40.0};      // [degC]
    std::vector<double> mu_T_temp;   // breakpoints [degC] (ascending)
    std::vector<double> mu_T_scale;  // mu/mu_ref at each breakpoint (empty -> 1.0)
};

struct ActuatorParams {
    SteerActuator   steer;
    ChannelActuator throttle;
    BrakeActuator   brake;
};

// Applies actuator dynamics to a CmdL4 command stream.
class ActuatorModel {
public:
    void  initialize(const ActuatorParams& p, double nominal_dt);
    void  reset();
    /**
     * @brief reset() with the steering channel already at @p steer0 (0.9.1).
     *
     * The steering delay line, backlash, lag, rate-limit and servo memory are
     * preloaded so a constant command steer0 comes out unchanged from the first
     * apply(). A user stage is only reset(). reset() is this with no preload.
     * @param steer0 road-wheel steer the channel starts at [rad]
     */
    void  reset(double steer0);
    // desired: commanded CmdL4; speed_mps: vehicle speed (for brake mu(T));
    // returns the realized CmdL4 to feed the plant.
    CmdL4 apply(const CmdL4& desired, double speed_mps, double dt);

    // R8: transport rings, lag / rate-limit memory, servo and LuGre bristle,
    // brake temperature -- everything apply() carries between calls.
    void save_aux(std::vector<double>& v) const;
    void restore_aux(const std::vector<double>& v, std::size_t& p);

    // Swap parameters on a live model WITHOUT clearing its memory (transport
    // rings, lag / rate state, servo + LuGre bristle, brake temperature).
    // initialize() resets all of that, so it cannot express an actuator whose
    // characteristics change *during* a rollout -- degradation, fault
    // injection, a latency step.  Transport rings grow in place, history kept,
    // when the dead time increases.
    void set_params(const ActuatorParams& p);
    const ActuatorParams& params() const { return p_; }

    double brake_temperature() const { return brake_T_; }
    double steer_angle()       const { return steer_pos_; }

private:
    ActuatorParams p_{};
    double nominal_dt_ {0.005};

    // Fractional transport-delay ring buffer: fixed-size pre-allocated vector,
    // O(1) push + read, contiguous memory, no dynamic allocation at runtime.
    struct FracDelay {
        std::vector<double> buf;
        int w {0};   // write index (next slot to write)
        void resize(int cap) { buf.assign(cap, 0.0); w = 0; }
        void clear()         { std::fill(buf.begin(), buf.end(), 0.0); w = 0; }
        void push(double v)  { buf[w] = v; w = (w + 1) % static_cast<int>(buf.size()); }
        // n samples ago (n >= 0); returns 0 before buffer is populated.
        double ago(int n) const {
            const int sz = static_cast<int>(buf.size());
            if (sz == 0 || n >= sz) return 0.0;
            return buf[((w - 1 - n) % sz + sz) % sz];
        }
    };
    FracDelay steer_buf_, throttle_buf_, brake_buf_;
    // Backlash (play operator) state per channel.
    double steer_bl_ {0.0}, throttle_bl_ {0.0}, brake_bl_ {0.0};
    // Running instance of each channel's user stage (cloned from the prototype
    // in ChannelActuator::user; rebuilt only when the prototype pointer changes).
    struct UserSlot {
        std::shared_ptr<const IChannelModel> proto;
        std::unique_ptr<IChannelModel>       inst;
    };
    UserSlot steer_user_, throttle_user_, brake_user_;
    static void sync_user(UserSlot& s, const std::shared_ptr<const IChannelModel>& want);
    void sync_users();
    // First-order lag states.
    double steer_lag_ {0.0}, throttle_lag_ {0.0}, brake_lag_ {0.0};
    // Previous outputs (for rate limit) and steering servo states.
    double steer_out_ {0.0}, throttle_out_ {0.0}, brake_out_ {0.0};
    double steer_pos_ {0.0}, steer_vel_ {0.0}, lugre_z_ {0.0};
    double brake_T_ {40.0};
    bool   initialized_ {false};

    double push_delay(FracDelay& buf, double v, double L, double dt) const;
    // Grow a transport ring to hold delay L without discarding its history.
    void   grow_ring(FracDelay& buf, double L, double dt);
};

// Feedback-path transport delay: returns the state as seen by the controller
// `delay_s` seconds ago.  Buffers whole State snapshots.
class SensorDelay {
public:
    void  initialize(double delay_s, double nominal_dt);
    void  reset(const State& s);
    State apply(const State& measured, double dt);

    // R8: the buffered State history is the delay's whole memory.
    void save_aux(std::vector<double>& v) const;
    void restore_aux(const std::vector<double>& v, std::size_t& p);

private:
    std::vector<State> buf_;
    double delay_s_ {0.0};
    double nominal_dt_ {0.005};
    bool   initialized_ {false};
};

}  // namespace vdsim
