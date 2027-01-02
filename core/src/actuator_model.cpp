// Actuator dynamics + sensor delay implementation. See actuator.hpp.
#include "vdsim/snapshot.hpp"
#include "vdsim/actuator.hpp"

#include <algorithm>
#include <cmath>

namespace vdsim {
namespace {

inline double saturate(double x, double lo, double hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

// Slew-rate limit: move `out` toward `target` by at most rate*dt.
inline double rate_limit(double out, double target, double rate, double dt) {
    if (rate <= 0.0) return target;            // disabled
    const double dmax = rate * dt;
    const double d = target - out;
    if (d >  dmax) return out + dmax;
    if (d < -dmax) return out - dmax;
    return target;
}

// First-order lag: tau*dy/dt + y = u  (exact discrete update over dt).
inline double first_order(double y, double u, double tau, double dt) {
    if (tau <= 1e-9) return u;                  // no lag
    const double a = std::exp(-dt / tau);
    return a * y + (1.0 - a) * u;
}

// Play (backlash) operator: the output holds until the input has moved width/2
// past it, then follows at that offset.  width <= 0 -> passthrough, state untouched.
inline double play(double& y, double u, double width) {
    if (width <= 0.0) return u;
    const double h = 0.5 * width;
    if (u - y > h)      y = u - h;
    else if (y - u > h) y = u + h;
    return y;
}

// Piecewise-linear lookup (ascending x). Empty table -> default.
double lerp_table(const std::vector<double>& xs, const std::vector<double>& ys,
                  double x, double def) {
    const size_t n = std::min(xs.size(), ys.size());
    if (n == 0) return def;
    if (x <= xs[0]) return ys[0];
    if (x >= xs[n - 1]) return ys[n - 1];
    for (size_t i = 1; i < n; ++i) {
        if (x <= xs[i]) {
            const double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
            return ys[i - 1] + t * (ys[i] - ys[i - 1]);
        }
    }
    return ys[n - 1];
}

}  // namespace

// ---- transport delay with fractional interpolation -----------------------
// Ring-buffer implementation: O(1) push + read, contiguous memory, pre-allocated.
// Returns value L seconds ago (linearly interpolated between samples).
double ActuatorModel::push_delay(FracDelay& buf, double v,
                                 double L, double dt) const {
    if (L <= 0.0) return v;
    const double fidx = L / dt;
    const int N = static_cast<int>(std::floor(fidx));
    const double f = fidx - N;                   // fractional part [0,1)
    // Grow buffer on first use or if delay increased (rare; no runtime cost otherwise).
    const int need = N + 3;
    if (static_cast<int>(buf.buf.size()) < need) buf.resize(need);
    buf.push(v);
    // Linear interpolation: out = (1-f)*x[n] + f*x[n+1] where x[n] = N samples ago.
    // buf.ago(0) = newest, buf.ago(N) = N samples ago.
    // u[j] = 0 before buffer is populated (warmup correctness).
    return (1.0 - f) * buf.ago(N) + f * buf.ago(N + 1);
}

void ActuatorModel::initialize(const ActuatorParams& p, double nominal_dt) {
    p_ = p;
    nominal_dt_ = (nominal_dt > 1e-6) ? nominal_dt : 0.005;
    sync_users();
    reset();                                   // sets brake_T_ = T_ambient
    initialized_ = true;
}

void ActuatorModel::sync_user(UserSlot& s,
                              const std::shared_ptr<const IChannelModel>& want) {
    if (s.proto == want) return;
    s.proto = want;
    s.inst  = want ? want->clone() : nullptr;
}

void ActuatorModel::sync_users() {
    sync_user(steer_user_,    p_.steer.ch.user);
    sync_user(throttle_user_, p_.throttle.user);
    sync_user(brake_user_,    p_.brake.ch.user);
}

void ActuatorModel::grow_ring(FracDelay& b, double L, double dt) {
    if (L <= 0.0 || dt <= 1e-9) return;
    const int need = static_cast<int>(std::floor(L / dt)) + 3;
    const int sz   = static_cast<int>(b.buf.size());
    if (sz >= need) return;
    // FracDelay::resize() zero-fills, which would wipe the delay line at the
    // exact moment the delay grows.  Re-lay the samples oldest-first instead.
    std::vector<double> out(static_cast<std::size_t>(need), 0.0);
    for (int i = 0; i < sz; ++i)
        out[static_cast<std::size_t>(i)] = b.ago(sz - 1 - i);
    b.buf.swap(out);
    b.w = sz;                      // next write slot; sz < need by construction
}

void ActuatorModel::set_params(const ActuatorParams& p) {
    p_ = p;
    sync_users();
    // Pre-grow here so push_delay()'s own resize() (which zero-fills) never
    // fires as a side effect of a mid-rollout dead-time increase.
    grow_ring(steer_buf_,    p_.steer.ch.dead_time_s, nominal_dt_);
    grow_ring(throttle_buf_, p_.throttle.dead_time_s, nominal_dt_);
    grow_ring(brake_buf_,    p_.brake.ch.dead_time_s, nominal_dt_);
    initialized_ = true;
}

void ActuatorModel::reset() {
    steer_buf_.clear(); throttle_buf_.clear(); brake_buf_.clear();
    steer_lag_ = throttle_lag_ = brake_lag_ = 0.0;
    steer_out_ = throttle_out_ = brake_out_ = 0.0;
    steer_pos_ = steer_vel_ = lugre_z_ = 0.0;
    brake_T_ = p_.brake.T_ambient;
    steer_bl_ = throttle_bl_ = brake_bl_ = 0.0;
    for (UserSlot* u : {&steer_user_, &throttle_user_, &brake_user_})
        if (u->inst) u->inst->reset();
}

/**
 * @brief reset() plus a steering channel preloaded at @p steer0 (0.9.1 A2).
 *
 * The transport ring is sized for the steer dead time at nominal_dt_ (the
 * session tick) and filled with steer0; backlash and lag memory hold steer0;
 * the rate-limit memory and servo position hold steer0 clipped to the travel.
 * @param steer0 road-wheel steer the channel starts at [rad]
 */
void ActuatorModel::reset(double steer0) {
    reset();
    const double L = p_.steer.ch.dead_time_s;
    if (L > 0.0) {
        const int need = static_cast<int>(std::floor(L / nominal_dt_)) + 3;
        if (static_cast<int>(steer_buf_.buf.size()) < need) steer_buf_.resize(need);
        std::fill(steer_buf_.buf.begin(), steer_buf_.buf.end(), steer0);
    }
    steer_bl_  = steer0;
    steer_lag_ = steer0;
    const double y = saturate(steer0, p_.steer.ch.out_min, p_.steer.ch.out_max);
    steer_out_ = y;
    steer_pos_ = y;
}

CmdL4 ActuatorModel::apply(const CmdL4& desired, double speed_mps, double dt) {
    CmdL4 out = desired;
    if (!initialized_ || dt <= 0.0) return out;

    // ---------------- Steering ----------------
    double s_cmd = push_delay(steer_buf_, desired.steer_angle_wheel,
                              p_.steer.ch.dead_time_s, dt);
    s_cmd = play(steer_bl_, s_cmd, p_.steer.ch.backlash);
    if (p_.steer.friction.enabled) {
        // Torque-servo steering with LuGre friction (substepped).
        const auto& L = p_.steer.friction;
        const int nsub = std::max(1, static_cast<int>(std::ceil(dt / 1.0e-4)));
        const double h = dt / nsub;
        for (int i = 0; i < nsub; ++i) {
            const double w = steer_vel_;
            const double g = L.Tc + (L.Ts - L.Tc) * std::exp(-(w / L.ws) * (w / L.ws));
            // Semi-implicit bristle update: unconditionally stable for the
            // stiff sigma0 term. z_{k+1} = (z + h w)/(1 + h sigma0 |w|/g).
            const double z_new = (lugre_z_ + h * w)
                / (1.0 + h * L.sigma0 * std::fabs(w) / std::max(1e-6, g));
            const double dz = (z_new - lugre_z_) / h;            // dz/dt
            const double Tf = L.sigma0 * z_new + L.sigma1 * dz + L.sigma2 * w;
            const double Tservo = p_.steer.servo_kp * (s_cmd - steer_pos_)
                                  - p_.steer.servo_kd * w;
            const double acc = (Tservo - Tf) / std::max(1e-6, p_.steer.inertia);
            lugre_z_   = z_new;
            steer_vel_ += acc * h;
            steer_pos_ += steer_vel_ * h;
            // Hard travel stop with anti-windup: clamp the true servo position
            // and kill velocity into the stop (do not corrupt with an external
            // clip — steer_pos_ stays the physical integrator state).
            if (steer_pos_ > p_.steer.ch.out_max) {
                steer_pos_ = p_.steer.ch.out_max;
                if (steer_vel_ > 0.0) steer_vel_ = 0.0;
            } else if (steer_pos_ < p_.steer.ch.out_min) {
                steer_pos_ = p_.steer.ch.out_min;
                if (steer_vel_ < 0.0) steer_vel_ = 0.0;
            }
        }
        // Optional external slew cap on the realized output; servo state
        // (steer_pos_) is left intact so the integrator never desyncs.
        steer_out_ = (p_.steer.ch.rate_limit > 0.0)
            ? rate_limit(steer_out_, steer_pos_, p_.steer.ch.rate_limit, dt)
            : steer_pos_;
    } else {
        double y = first_order(steer_lag_, s_cmd, p_.steer.ch.tau_s, dt);
        steer_lag_ = y;
        y = rate_limit(steer_out_, y, p_.steer.ch.rate_limit, dt);
        steer_out_ = saturate(y, p_.steer.ch.out_min, p_.steer.ch.out_max);
        steer_pos_ = steer_out_;
    }
    out.steer_angle_wheel = steer_user_.inst ? steer_user_.inst->step(steer_out_, dt)
                                             : steer_out_;

    // ---------------- Throttle ----------------
    {
        double t_in = desired.throttle;
        // Dead-zone (pedal tip-in / motor torque threshold): below it -> no effect.
        const double tdz = p_.throttle.dead_zone;
        if (tdz > 0.0) {
            t_in = (t_in > tdz) ? (t_in - tdz) / std::max(1e-6, 1.0 - tdz) : 0.0;
        }
        double t_cmd = push_delay(throttle_buf_, t_in,
                                  p_.throttle.dead_time_s, dt);
        t_cmd = play(throttle_bl_, t_cmd, p_.throttle.backlash);
        double y = first_order(throttle_lag_, t_cmd, p_.throttle.tau_s, dt);
        throttle_lag_ = y;
        y = rate_limit(throttle_out_, y, p_.throttle.rate_limit, dt);
        const double lo = std::max(0.0, p_.throttle.out_min);
        const double hi = std::min(1.0, p_.throttle.out_max);
        throttle_out_ = saturate(y, lo, hi);
        out.throttle = throttle_user_.inst
            ? saturate(throttle_user_.inst->step(throttle_out_, dt), 0.0, 1.0)
            : throttle_out_;
    }

    // ---------------- Brake ----------------
    {
        double b_in = desired.brake;
        // Dead-zone (pad clearance fill): below threshold -> no effect.
        const double dz = p_.brake.ch.dead_zone;
        if (dz > 0.0) {
            b_in = (b_in > dz) ? (b_in - dz) / std::max(1e-6, 1.0 - dz) : 0.0;
        }
        double b_cmd = push_delay(brake_buf_, b_in, p_.brake.ch.dead_time_s, dt);
        b_cmd = play(brake_bl_, b_cmd, p_.brake.ch.backlash);
        double y = first_order(brake_lag_, b_cmd, p_.brake.ch.tau_s, dt);
        brake_lag_ = y;
        y = rate_limit(brake_out_, y, p_.brake.ch.rate_limit, dt);

        // Temperature fade: integrate brake temperature, scale effectiveness.
        double mu_scale = 1.0;
        if (p_.brake.thermal_enabled) {
            const double heat = p_.brake.heat_coeff * std::fabs(y) * std::fabs(speed_mps);
            const double cool = p_.brake.cool_coeff * (brake_T_ - p_.brake.T_ambient);
            brake_T_ += (heat - cool) * dt;
            mu_scale = lerp_table(p_.brake.mu_T_temp, p_.brake.mu_T_scale, brake_T_, 1.0);
        }
        const double lo = std::max(0.0, p_.brake.ch.out_min);
        const double hi = std::min(1.0, p_.brake.ch.out_max);
        brake_out_ = saturate(y, lo, hi);
        out.brake = saturate(brake_out_ * mu_scale, 0.0, 1.0);
        if (brake_user_.inst)
            out.brake = saturate(brake_user_.inst->step(out.brake, dt), 0.0, 1.0);
    }

    return out;
}

// ---------------- SensorDelay ----------------
void SensorDelay::initialize(double delay_s, double nominal_dt) {
    delay_s_ = std::max(0.0, delay_s);
    nominal_dt_ = (nominal_dt > 1e-6) ? nominal_dt : 0.005;
    buf_.clear();
    initialized_ = true;
}

void SensorDelay::reset(const State& s) {
    buf_.assign(1, s);
}

State SensorDelay::apply(const State& measured, double dt) {
    if (!initialized_ || delay_s_ <= 0.0 || dt <= 0.0) return measured;
    buf_.push_back(measured);
    // Whole-State snapshots cannot be interpolated, so the sensor delay is
    // quantized to the nearest sample (round), unlike the scalar command delay
    // which interpolates fractionally. Intentional.
    const int N = static_cast<int>(std::round(delay_s_ / dt));
    const int maxlen = N + 2;
    if (static_cast<int>(buf_.size()) > maxlen)
        buf_.erase(buf_.begin(), buf_.end() - maxlen);
    const int idx = static_cast<int>(buf_.size()) - 1 - N;
    return buf_[std::max(0, idx)];
}

// ---- R8 snapshot ----------------------------------------------------------

namespace {
void put_ring(std::vector<double>& v, const std::vector<double>& buf, int w) {
    v.push_back(static_cast<double>(buf.size()));
    v.push_back(static_cast<double>(w));
    v.insert(v.end(), buf.begin(), buf.end());
}
}  // namespace

void ActuatorModel::save_aux(std::vector<double>& v) const {
    put_ring(v, steer_buf_.buf, steer_buf_.w);
    put_ring(v, throttle_buf_.buf, throttle_buf_.w);
    put_ring(v, brake_buf_.buf, brake_buf_.w);
    v.push_back(steer_lag_);   v.push_back(throttle_lag_); v.push_back(brake_lag_);
    v.push_back(steer_out_);   v.push_back(throttle_out_); v.push_back(brake_out_);
    v.push_back(steer_pos_);   v.push_back(steer_vel_);    v.push_back(lugre_z_);
    v.push_back(brake_T_);
    v.push_back(steer_bl_); v.push_back(throttle_bl_); v.push_back(brake_bl_);
    for (const UserSlot* u : {&steer_user_, &throttle_user_, &brake_user_}) {
        const std::vector<double> st = u->inst ? u->inst->get_state()
                                               : std::vector<double>{};
        v.push_back(static_cast<double>(st.size()));
        v.insert(v.end(), st.begin(), st.end());
    }
}

void ActuatorModel::restore_aux(const std::vector<double>& v, std::size_t& p) {
    auto get_ring = [&](FracDelay& d) {
        const std::size_t n = static_cast<std::size_t>(snap::get(v, p));
        d.w = static_cast<int>(snap::get(v, p));
        d.buf.assign(n, 0.0);
        for (std::size_t i = 0; i < n; ++i) d.buf[i] = snap::get(v, p);
    };
    get_ring(steer_buf_); get_ring(throttle_buf_); get_ring(brake_buf_);
    steer_lag_ = snap::get(v, p); throttle_lag_ = snap::get(v, p);
    brake_lag_ = snap::get(v, p);
    steer_out_ = snap::get(v, p); throttle_out_ = snap::get(v, p);
    brake_out_ = snap::get(v, p);
    steer_pos_ = snap::get(v, p); steer_vel_ = snap::get(v, p);
    lugre_z_   = snap::get(v, p); brake_T_   = snap::get(v, p);
    steer_bl_ = snap::get(v, p); throttle_bl_ = snap::get(v, p);
    brake_bl_ = snap::get(v, p);
    for (UserSlot* u : {&steer_user_, &throttle_user_, &brake_user_}) {
        const std::size_t n = static_cast<std::size_t>(snap::get(v, p));
        std::vector<double> st(n);
        for (std::size_t i = 0; i < n; ++i) st[i] = snap::get(v, p);
        if (u->inst) u->inst->set_state(st);
    }
}

void SensorDelay::save_aux(std::vector<double>& v) const {
    v.push_back(static_cast<double>(buf_.size()));
    for (const State& s : buf_) snap::put_state(v, s);
}

void SensorDelay::restore_aux(const std::vector<double>& v, std::size_t& p) {
    const std::size_t n = static_cast<std::size_t>(snap::get(v, p));
    buf_.clear();
    buf_.reserve(n);
    for (std::size_t i = 0; i < n; ++i) buf_.push_back(snap::get_state(v, p));
}

}  // namespace vdsim
