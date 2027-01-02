// L2 7-DOF planar vehicle dynamics.
//
//   State derivative: [x_w, y_w, yaw, vx, vy, r, omega_FL, omega_FR, omega_RL, omega_RR]
//   DOF count        : 3 (planar pose) + 4 wheel spin = 7
//
// Differences from L1 bicycle:
//   - Per-wheel velocity / slip / Pacejka call (4 tires instead of 2 axles).
//   - Per-tire Fz with longitudinal + lateral weight transfer
//     using 1-step lag on ax, ay.  Roll-stiffness ratio splits lateral
//     transfer between front / rear axles.
//
// Limitations (L3 territory):
//   - No suspension dynamics (springs/dampers/unsprung).
//   - No roll / pitch angle in pose; quasi-static transfer only.
//   - Aerodynamic lift is applied per axle; no anti-dive geometry.

#include "vdsim/snapshot.hpp"
#include "vdsim/aero.hpp"
#include "seven_dof_aero_internal.hpp"
#include "steer_obs_internal.hpp"
#include "module_guard_internal.hpp"
#include "vdsim/coordinate.hpp"
#include "vdsim/contact_frame.hpp"
#include "vdsim/default_subsystems.hpp"
#include "vdsim/drivetrain_inertia.hpp"
#include "vdsim/steering_kinematics.hpp"
#include "vdsim/interfaces.hpp"
#include "vdsim/ladder_lowering.hpp"
#include "vdsim/low_speed.hpp"
#include "vdsim/subsystems.hpp"

#include "contact_frame_internal.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <numeric>
#include <type_traits>
#include <variant>

namespace vdsim {

namespace {

inline CmdL4 lower_to_l4(const ControlInput& u) {
    return std::visit([](const auto& cmd) -> CmdL4 {
        using T = std::decay_t<decltype(cmd)>;
        CmdL4 out;
        if constexpr (std::is_same_v<T, CmdL1>) {
            const double T_drive = std::accumulate(cmd.motor_torque.begin(),
                                                    cmd.motor_torque.end(), 0.0);
            const double T_brake = std::accumulate(cmd.brake_torque.begin(),
                                                    cmd.brake_torque.end(), 0.0);
            motor_brake_torque_to_pedal(T_drive, T_brake, out.throttle, out.brake);
            out.steer_angle_wheel = cmd.steer_angle_wheel;
        } else if constexpr (std::is_same_v<T, CmdL2>) {
            axle_torque_to_pedal(cmd.drive_torque, cmd.brake_torque,
                                 out.throttle, out.brake);
            out.steer_angle_wheel = cmd.steer_angle_wheel;
        } else if constexpr (std::is_same_v<T, CmdL3>) {
            const double scale = fx_total_pedal_scale(cmd.Fx_total);
            out.throttle = std::clamp(scale, 0.0, 1.0);
            out.brake    = std::clamp(-scale, 0.0, 1.0);
            out.steer_angle_wheel = cmd.steer_angle_wheel;
        } else if constexpr (std::is_same_v<T, CmdL4>) {
            out = cmd;
        }
        return out;
    }, u);
}

constexpr double kGravity    = 9.80665;
// kStickBlend / kStickC / kKinTau: shared low-speed constants in vdsim/low_speed.hpp

class SevenDOFDynamics final : public IVehicleDynamics, public detail::ModuleGuardHost {
public:
    SevenDOFDynamics() = default;
    explicit SevenDOFDynamics(std::unique_ptr<ITireModel> tire)
        : inj_tire_(std::move(tire)) {}

    Level level() const noexcept override { return Level::L2_SevenDOF; }
    bool models_channel(ModeledChannel c) const noexcept override {
        switch (c) {
            case ModeledChannel::RollPitchRate: return false;  // roll/pitch are quasi-static angles, no rate state
            case ModeledChannel::WheelTravel:   return false;  // no suspension state
        }
        return false;
    }

    void initialize(const VehicleParams& vp,
                    const TireSetup& ts,
                    const SolverParams& sp) override {
        vp_ = vp;
        ts_ = ts;
        sp_ = sp;
        init_wheel_tire_models(tire_, ts_, &inj_tire_);
        const double R = vp.wheel_radius_nominal;
        Re_w_.fill(R);   // until the first force loop writes Re(Fz); keeps the
                         // first-substep LuGre slip velocity on the nominal radius.
        for (int i = 0; i < NUM_WHEELS; ++i) {
            // Explicit wheel_inertia overrides the solid-disk approximation.
            if (vp.wheel_inertia[i] > 0.0) {
                I_wheel_[i] = vp.wheel_inertia[i];
            } else {
                const double m_w = vp.unsprung_mass[i] > 0.0 ? vp.unsprung_mass[i] : 25.0;
                I_wheel_[i] = std::max(0.01, 0.5 * m_w * R * R);
            }
        }
        if (aero_module_) aero_module_->reset();
        rebuild_actuators_(false);
        steer_kin_  = make_ratio_steering_kinematics(
                          std::max(1e-6, vp_.steering_ratio));
        spdlog::debug("[L2 7-DOF] init: mass={:.0f} kg, L={:.2f} m, Tw_f={:.2f} m, "
                      "diff={}, ackerman={:.0f}%, EBD={}",
                      vp.mass, vp.wheelbase, vp.track_front,
                      static_cast<int>(vp.differential), vp.ackerman_percent,
                      vp.brake_ebd_enabled);
        validate_steer_input(vp);
        warn_if_steer_input_unused(vp);
    }

    // R8: the per-wheel tire relaxation (belt) transients are the model state
    // that State does not carry.
    void save_aux(std::vector<double>& v) const override {
        for (const auto& tr : transient_) {
            v.push_back(tr.belt_kappa);   v.push_back(tr.belt_alpha);
            v.push_back(tr.belt_vlong);   v.push_back(tr.belt_vlat);
            v.push_back(tr.lugre_z_long); v.push_back(tr.lugre_z_lat);
            v.push_back(tr.alpha_dyn);
        }

        // R8 extra lag state (quasi-static transfer / attitude carried forward)
        v.push_back(ax_prev_);
        v.push_back(ay_prev_);
        v.push_back(ax_felt_);
        v.push_back(ay_felt_);
        v.push_back(roll_qs_);
        v.push_back(pitch_qs_);
        v.push_back(mz_front_sum_);
        v.push_back(centripetal_accel_substep_);
        v.push_back(vy_r_substep_);
    }
    void restore_aux(const std::vector<double>& v, std::size_t& p) override {
        for (auto& tr : transient_) {
            tr.belt_kappa   = snap::get(v, p); tr.belt_alpha = snap::get(v, p);
            tr.belt_vlong   = snap::get(v, p); tr.belt_vlat  = snap::get(v, p);
            tr.lugre_z_long = snap::get(v, p); tr.lugre_z_lat = snap::get(v, p);
            tr.alpha_dyn    = snap::get(v, p);
        }

        // R8 extra lag state
        ax_prev_ = snap::get(v, p);
        ay_prev_ = snap::get(v, p);
        ax_felt_ = snap::get(v, p);
        ay_felt_ = snap::get(v, p);
        roll_qs_ = snap::get(v, p);
        pitch_qs_ = snap::get(v, p);
        mz_front_sum_ = snap::get(v, p);
        centripetal_accel_substep_ = snap::get(v, p);
        vy_r_substep_ = snap::get(v, p);
    }

    void reset(const State& s) noexcept override {
        state_   = s;
        ax_prev_ = 0.0;
        ay_prev_ = 0.0;
        ax_ext_prev_ = 0.0;
        ay_ext_prev_ = 0.0;
        Re_w_.fill(vp_.wheel_radius_nominal > 1e-6 ? vp_.wheel_radius_nominal : 0.32);
        contact_dy_.fill(0.0);
        mx_w_.fill(0.0);
        transient_.fill(ITireModel::Transient{});
        contact_active_.fill(false);
        contact_loads_.fill(detail::ContactLoad{});
        l4_contact_kinematics_ = detail::L4ContactKinematics{};
        ci_.fill(ITireModel::ContactInput{});
        rebuild_actuators_(true);
        steer_kin_  = make_ratio_steering_kinematics(
                          std::max(1e-6, vp_.steering_ratio));
        // Clear diagnostics so accessors don't return stale values before step().
        tire_F_.fill(Vec3::Zero());
        tire_F_wheel_.fill(Vec3::Zero());
        tire_Fz_.fill(0.0);
        slip_ratio_.fill(0.0);
        slip_angle_.fill(0.0);
        wheel_mu_.fill(0.0);
        wheel_mu_peak_.fill(0.0);
        wheel_alpha_peak_.fill(0.0);
        wheel_kappa_peak_.fill(0.0);
        mz_front_sum_ = 0.0;
        direct_l1_ = false;
    }

    void step(const ControlInput& u,
              const ContactArray& contacts,
              double dt) noexcept override {
        direct_l1_ = false;
        if (std::holds_alternative<CmdL1>(u)) {
            direct_l1_ = true;
            cmd_l1_    = std::get<CmdL1>(u);
        } else {
            cmd_l4_ = lower_to_l4(u);
        }
        if (!(dt > 0.0)) return;

        if (!direct_l1_) {
            const DriverCmd driver_cmd{
                cmd_l4_.steer_angle_wheel,
                cmd_l4_.throttle,
                cmd_l4_.brake,
                cmd_l4_.gear,
                cmd_l4_.handbrake,
                cmd_l4_.steer_mode,
                cmd_l4_.steer_actuator,
            };
            SubsystemContext ctx{state_, driver_cmd, dt};
            brake_->begin_step(ctx, dt);
            drivetrain_->begin_step(ctx, dt);
            steering_->begin_step(ctx, dt);
            if (aero_module_) aero_module_->begin_step(ctx, dt);
        } else {
            const DriverCmd driver_cmd{
                cmd_l1_.steer_angle_wheel, 0.0, 0.0, 1, false,
                SteerMode::Angle, 0.0,
            };
            SubsystemContext ctx{state_, driver_cmd, dt};
            steering_->begin_step(ctx, dt);
            if (aero_module_) aero_module_->begin_step(ctx, dt);
        }

        const int N = solver_substeps(sp_, dt);
        const double h = dt / static_cast<double>(N);
        for (int i = 0; i < N; ++i) substep(contacts, h);
    }

    const State& state() const noexcept override { return state_; }

    std::array<Vec3, NUM_WHEELS>   tire_forces_body() const override { return tire_F_; }
    std::array<Vec3, NUM_WHEELS>   tire_forces_wheel() const override { return tire_F_wheel_; }
    double engine_rpm()   const override { return drivetrain_->engine_rpm(); }
    int    current_gear() const override { return drivetrain_->current_gear(); }
    bool   set_shift_policy(ShiftPolicy fn) override {
        return drivetrain_->set_shift_policy(std::move(fn)); }

    /** Set one-step L4 spatial kinematics without extending the public plant interface. */
    void set_l4_contact_kinematics(const detail::L4ContactKinematics& context) noexcept {
        l4_contact_kinematics_ = context;
    }

    /** Return full contact loads and corrections for the internal L4 consumer. */
    const std::array<detail::ContactLoad, NUM_WHEELS>& contact_loads() const noexcept {
        return contact_loads_;
    }
    /**
     * @brief Build the built-in drivetrain / brake / steering; keep user modules (51c).
     *
     * A slot filled by set_*_module() keeps its (guarded) user module across
     * initialize() and reset(); the other slots get a new built-in module as before.
     * @param reset_user true on the reset path: call reset() on the kept user modules.
     */
    void rebuild_actuators_(bool reset_user) noexcept {
        if (user_drivetrain_) { if (reset_user) drivetrain_->reset(); }
        else drivetrain_ = make_default_drivetrain(vp_, vp_.drive_deadtime_s);
        if (user_brake_) { if (reset_user) brake_->reset(); }
        else brake_ = make_default_brake(vp_, vp_.brake_deadtime_s);
        if (user_steering_) { if (reset_user) steering_->reset(); }
        else steering_ = vp_.steering_dynamic
                 ? std::unique_ptr<ISteeringSystem>(std::make_unique<DynamicSteering>(vp_))
                 : make_default_steering(vp_, vp_.steer_deadtime_s);
    }
    bool   set_brake_module(std::shared_ptr<IBrakeSystem> m) override {
        if (!m) return false;
        brake_ = detail::guard_brake(std::move(m), &module_latch_);
        user_brake_ = true;
        return true;
    }
    bool   set_steering_module(std::shared_ptr<ISteeringSystem> m) override {
        if (!m) return false;
        steering_ = detail::guard_steering(std::move(m), &module_latch_);
        user_steering_ = true;
        return true;
    }
    bool   set_drivetrain_module(std::shared_ptr<IDrivetrain> m) override {
        if (!m) return false;
        drivetrain_ = detail::guard_drivetrain(std::move(m), &module_latch_);
        user_drivetrain_ = true;
        return true;
    }
    void set_aero_ride(double dz, double pitch, double roll) noexcept {
        aero_ride_.dz = dz;
        aero_ride_.pitch = pitch;
        aero_ride_.roll = roll;
    }
    bool   set_aero_module(std::shared_ptr<IAeroModel> m) override {
        if (!m) return false;
        warn_aero_module_replaces(vp_);
        aero_module_ = detail::guard_aero(std::move(m), &module_latch_);
        return true;
    }
    std::array<double, NUM_WHEELS> tire_Fz()           const override { return tire_Fz_; }
    std::array<double, NUM_WHEELS> wheel_slip_ratio()  const override { return slip_ratio_; }
    std::array<double, NUM_WHEELS> wheel_slip_angle()  const override { return slip_angle_; }
    std::array<double, NUM_WHEELS> wheel_mu()          const override { return wheel_mu_; }
    std::array<double, NUM_WHEELS> wheel_mu_peak()     const override { return wheel_mu_peak_; }
    std::array<double, NUM_WHEELS> wheel_alpha_peak()  const override { return wheel_alpha_peak_; }
    std::array<double, NUM_WHEELS> wheel_kappa_peak()  const override { return wheel_kappa_peak_; }
    const ITireModel* tire(int wheel) const override {
        if (wheel < 0 || wheel >= NUM_WHEELS) return nullptr;
        return tire_[wheel].get();
    }
    std::array<double, NUM_WHEELS> wheel_overturning_moment() const override { return mx_w_; }

    // Quasi-static roll/pitch incl. the CG-migration (jacking) feedback —
    // computed in step() (needs cos_slope) and stored. See the weight-transfer
    // block for the K_phi*phi = M_roll/(1-eps) derivation.
    double roll_angle_qs()  const override { return roll_qs_;  }
    double pitch_angle_qs() const override { return pitch_qs_; }
    double ax_body_est() const override { return ax_prev_; }
    double ay_body_est() const override { return ay_prev_; }
    // Hand-wheel feedback torque: front-axle aligning moment reduced through the
    // steering ratio (large ratio -> small torque at the hand wheel).
    double steering_rack_torque() const override {
        return mz_front_sum_ / std::max(1e-6, vp_.steering_ratio);
    }

    void set_camber_per_wheel(
        const std::array<double, NUM_WHEELS>& gamma) noexcept override {
        camber_ext_ = gamma;
    }

    void set_toe_per_wheel(
        const std::array<double, NUM_WHEELS>& toe) noexcept override {
        toe_ext_ = toe;
    }

    /// @brief 52b plan B: front command steer 0 (the external toe carries the wheel yaw).
    /// @param on true when the host front corner steers from its geometry
    void set_front_steer_external(bool on) noexcept { front_steer_external_ = on; }

    /// @brief Road-wheel angles of the last tyre loop (read-only observation, 52b G1/G2).
    /// @return steer + toe per wheel [rad, ISO yaw]
    std::array<double, NUM_WHEELS> wheel_angle_obs() const noexcept { return obs_wheel_angle_; }

    void set_external_fz(
        const std::array<double, NUM_WHEELS>& fz) noexcept override {
        ext_fz_ = fz; use_ext_fz_ = true;
    }

    bool set_external_body_load(const ExternalBodyLoad& load) noexcept override {
        ext_load_ = load;
        ext_load_active_ = (load.force.x() != 0.0 || load.force.y() != 0.0 ||
                            load.moment.z() != 0.0);
        return true;
    }

    /// User-module fault latch (work order 51b).
    detail::ModuleFaultLatch& module_latch() override { return module_latch_; }

private:
    detail::ModuleFaultLatch module_latch_;
    struct Deriv {
        double dx_world {0.0};
        double dy_world {0.0};
        double dyaw     {0.0};
        double dvx      {0.0};
        double dvy      {0.0};
        double dr       {0.0};
        double ax_body  {0.0};   // Fx_total / m  (kinematic body-x accel)
        double ay_body  {0.0};   // Fy_total / m  (kinematic body-y accel)
        std::array<double, NUM_WHEELS> domega {{0.0, 0.0, 0.0, 0.0}};
        // Rack EOM (Dynamic steering mode): drack_travel = rack_velocity,
        // drack_velocity = (F_motor - F_tire_fb - c_rack * rack_vel) / m_rack
        double drack_travel   {0.0};
        double drack_velocity {0.0};
    };

    static int axle_of(int i) { return (i < 2) ? 0 : 1; }   // 0 = front, 1 = rear
    static int side_of(int i) { return i % 2; }              // 0 = left (FL/RL), 1 = right (FR/RR)

    Deriv derivatives(const State& s,
                      const ContactArray& contacts) {
        const CmdL4& cmd = cmd_l4_;
        const double steer_cmd = direct_l1_ ? cmd_l1_.steer_angle_wheel
                                            : cmd.steer_angle_wheel;
        const double vx  = s.velocity.x();
        const double vy  = s.velocity.y();
        const double r   = s.angular_velocity.z();
        const double yaw = yaw_from_quat(s.orientation);

        const double m   = vp_.mass;
        const double Izz = vp_.inertia_diag.z();
        const double a   = vp_.cg_to_front;
        const double b   = vp_.cg_to_rear;
        const double L   = vp_.wheelbase;
        const double Tw_f = vp_.track_front;
        const double Tw_r = vp_.track_rear;
        const double R   = vp_.wheel_radius_nominal;
        const double h_cg = vp_.cg_height;

        // ---- Exact road frame and gravity resolution (flat -> no effect) ----
        // Contacts carry world-ENU normals.  Resolve one common road frame without
        // a small-angle approximation: x_road is body-forward projected onto the
        // road plane and y_road completes the right-handed frame.  D1 already adds
        // the non-flat normal-force increment to the planar EOM, so the gravity
        // term below is applied as a residual after that increment is known.
        Vec3 n_road = Vec3::Zero();
        for (const auto& contact : contacts) {
            if (!contact.is_valid || !contact.normal.allFinite()) continue;
            const double normal_norm = contact.normal.norm();
            if (normal_norm > 1e-12) n_road += contact.normal / normal_norm;
        }
        const double nn = n_road.norm();
        const bool has_road_normal = nn > 1e-9;
        if (has_road_normal) n_road /= nn;
        const double cos_slope = has_road_normal
            ? std::max(0.0, n_road.z()) : 0.0;
        const Vec3 forward_world(std::cos(yaw), std::sin(yaw), 0.0);
        Vec3 x_road = forward_world;
        Vec3 y_road(-std::sin(yaw), std::cos(yaw), 0.0);
        if (has_road_normal) {
            x_road -= x_road.dot(n_road) * n_road;
            const double x_norm = x_road.norm();
            if (x_norm > 1e-12) {
                x_road /= x_norm;
                y_road = n_road.cross(x_road).normalized();
            } else {
                // Degenerate: body-forward is (anti)parallel to the contact
                // normal (near-vertical surface faced head-on).  Do NOT fail
                // open: leaving x_road unnormalized gives it length ~0, which
                // silently zeroes gx/gy_gravity and drops gravity out of the
                // planar EOM.  Rebuild an explicit orthonormal road frame from
                // body-lateral and surface the event (flag + one-shot warning).
                Vec3 lateral(-std::sin(yaw), std::cos(yaw), 0.0);
                lateral -= lateral.dot(n_road) * n_road;
                if (lateral.norm() > 1e-12) {
                    y_road = lateral.normalized();
                } else {
                    Vec3 seed = n_road.cross(Vec3::UnitZ());
                    if (seed.norm() <= 1e-12) seed = n_road.cross(Vec3::UnitY());
                    y_road = seed.normalized();
                }
                x_road = y_road.cross(n_road).normalized();
                road_frame_degenerate_ = true;
                if (!road_frame_degenerate_logged_) {
                    road_frame_degenerate_logged_ = true;
                    spdlog::warn("[L2 7-DOF] degenerate road frame: heading is "
                                 "parallel to the contact normal "
                                 "n=({:.3f},{:.3f},{:.3f}); road frame rebuilt "
                                 "from body-lateral (gravity kept in the EOM)",
                                 n_road.x(), n_road.y(), n_road.z());
                }
            }
        }
        const double gx_gravity = -kGravity * x_road.z();
        const double gy_gravity = -kGravity * y_road.z();
        const double nx_b =  std::cos(yaw) * n_road.x() + std::sin(yaw) * n_road.y();
        const double ny_b = -std::sin(yaw) * n_road.x() + std::cos(yaw) * n_road.y();

        // Specific force the chassis feels in the road-tangent plane = inertial
        // accel minus the tangential gravity the tires already react. On a banked
        // straight ay_kin->0 but ay_felt = -gy_b != 0, so the bank/slope produces
        // quasi-static load transfer (and the reported roll/pitch). Flat: ==0.
        // External CG force acts at the CG (zero height arm) and does not generate
        // tire-level load transfer (non-CG points enter through point x F -> Mx/My).
        const double ax_wt = (ax_ext_prev_ != 0.0) ? (ax_prev_ - ax_ext_prev_) : ax_prev_;
        const double ay_wt = (ay_ext_prev_ != 0.0) ? (ay_prev_ - ay_ext_prev_) : ay_prev_;
        const double ax_felt = ax_wt - gx_gravity;
        const double ay_felt = ay_wt - gy_gravity;
        ax_felt_ = ax_felt; ay_felt_ = ay_felt;

        // ---- Per-tire Fz with 1-step lag weight transfer + aero downforce ----
        // Four-key path keeps its original arithmetic; elements / drag height
        // use compute_aero_loads (left/right halves, y ignored on L2).
        // An aero module (work order 51) replaces the built-in aero. A stand-alone L2 has
        // no ride states; inside L3 / L4 the host sets them each step (aero_ride_).
        const bool aero_el = aero_module_ != nullptr || aero_uses_element_path(vp_);
        AeroLoads aero;
        if (aero_module_) {
            const DriverCmd aero_cmd{
                steer_cmd,
                direct_l1_ ? 0.0 : cmd.throttle,
                direct_l1_ ? 0.0 : cmd.brake,
                direct_l1_ ? 1   : cmd.gear,
                direct_l1_ ? false : cmd.handbrake,
                direct_l1_ ? SteerMode::Angle : cmd.steer_mode,
                direct_l1_ ? 0.0 : cmd.steer_actuator,
            };
            const SubsystemContext actx{s, aero_cmd, 0.0};
            aero = aero_loads_from_forces(
                vp_, aero_module_->compute(actx, make_aero_input(vp_, s.velocity, aero_ride_)),
                false);
        } else if (aero_el) {
            AeroState as = aero_ride_;   // ride states from the L3 host (0 on L2)
            as.vx = vx;
            aero = compute_aero_loads(vp_, as);
        }
        const double q_aero  = 0.5 * vp_.air_density * vp_.frontal_area * vx * std::abs(vx);
        const double Fz_aero_f_per = aero_el ? aero.fz_wheel_split[WHEEL_FL]
                                             : 0.5 * vp_.aero_lift_front * q_aero;
        const double Fz_aero_r_per = aero_el ? aero.fz_wheel_split[WHEEL_RL]
                                             : 0.5 * vp_.aero_lift_rear  * q_aero;
        // Exact normal-force balance (no small-angle step).  Dotting
        //   m*a = m*g_vec + N*n + F_tangential      (F_tangential . n == 0)
        // with n gives  N/m = g*n_z + a.n.  For a vehicle that stays on a
        // locally planar surface v.n == 0, so a.n = -v.n_dot: the term exists
        // only because the normal turns under the vehicle.  With the normal
        // carried around by the yaw rate (banked-track geometry)
        // n_dot = r * (e_z x n), hence
        //   a.n = r * (v_x*n_y(body) - v_y*n_x(body)),
        // whose leading part is the textbook centripetal contribution
        // (v_x*r)*n_y.  Force-path load, never an equivalent lateral-accel
        // offset.  NOTE a tangential force must not enter here: on a fixed
        // inclined plane N = m*g*cos(theta) whatever a_x is (braking/traction
        // accelerates the CG inside the road plane, so its a.n is zero) - see
        // GradeAndBankCombinedNormalLoadIsBrakingIndependent.
        // Limitation (P3-5): the max(0,.) clamp is a C1 cliff.  At bank b with
        // the heading along the bank axis the bracket vanishes at
        // v_x*r = -g*cos(b)/sin(b) = -g/tan(b)  (-21.0 m/s^2 at b = 25 deg),
        // where all four Fz reach 0 together and the load path stops being
        // differentiable.  Valid range: g*n_z + a.n > 0.
        const double g_perp = has_road_normal
            ? std::max(0.0, kGravity * cos_slope
                             + centripetal_accel_substep_ * ny_b
                             - vy_r_substep_ * nx_b) : 0.0;
        const double Fz_static_f = m * g_perp * b / (2.0 * L) + Fz_aero_f_per;
        const double Fz_static_r = m * g_perp * a / (2.0 * L) + Fz_aero_r_per;

        // Longitudinal transfer + pitch, with CG-migration (jacking): a pitched
        // body shifts the CG by h_cg*sin(theta), adding a gravity pitch moment ->
        // effective pitch stiffness drops by m*g_perp*h_cg (amplifies by 1/(1-eps)).
        const double k_avg = 0.25 * (vp_.spring_stiffness[WHEEL_FL] + vp_.spring_stiffness[WHEEL_FR]
                                   + vp_.spring_stiffness[WHEEL_RL] + vp_.spring_stiffness[WHEEL_RR]);
        const double K_pitch = std::max(1.0, k_avg * (a * a + b * b) * 2.0);
        const double eps_pitch = std::clamp(m * g_perp * h_cg / K_pitch, 0.0, 0.8);
        const double pitch_gain = 1.0 / (1.0 - eps_pitch);
        const double dFz_long_total = m * ax_felt * h_cg / L * pitch_gain;  // incl. grade + jacking
        const double dFz_long_half  = dFz_long_total * 0.5;
        pitch_qs_ = -m * ax_felt * h_cg / K_pitch * pitch_gain;   // ISO: nose-down +

        // ---- Lateral load transfer = geometric (jacking through the roll center)
        //      + elastic (roll about the roll axis, split by axle roll stiffness)
        //      + unsprung. Roll stiffness is derived from springs + ARB.
        const double Kf   = axle_roll_stiffness(vp_, 0);
        const double Kr   = axle_roll_stiffness(vp_, 1);
        const double Ktot = std::max(1e-6, Kf + Kr);
        const double hrc_f = vp_.roll_center_height_front;
        const double hrc_r = vp_.roll_center_height_rear;
        const double h_ra  = hrc_f * (b / L) + hrc_r * (a / L);   // roll axis under CG
        const double m_s   = vp_.mass_sprung;
        const double Fys   = m_s * ay_felt;                      // sprung lateral force (incl. bank)
        // CG-migration: a rolled body shifts the CG by (h_cg-h_ra)*sin(phi), adding
        // a gravity roll moment -> effective roll stiffness drops (amplify 1/(1-eps)).
        const double arm = h_cg - h_ra;
        const double eps_roll = std::clamp(m_s * g_perp * arm / Ktot, 0.0, 0.8);
        const double Mroll = Fys * arm / (1.0 - eps_roll);        // roll moment incl. jacking
        roll_qs_ = Mroll / Ktot;
        const double m_uf  = vp_.unsprung_mass[WHEEL_FL] + vp_.unsprung_mass[WHEEL_FR];
        const double m_ur  = vp_.unsprung_mass[WHEEL_RL] + vp_.unsprung_mass[WHEEL_RR];
        const double dFz_lat_f = (Tw_f > 1e-3)
            ? (Fys * (b / L) * hrc_f + Mroll * (Kf / Ktot) + m_uf * ay_felt * R) / Tw_f
            : 0.0;
        const double dFz_lat_r = (Tw_r > 1e-3)
            ? (Fys * (a / L) * hrc_r + Mroll * (Kr / Ktot) + m_ur * ay_felt * R) / Tw_r
            : 0.0;
        // Sign: ay > 0 (+y, left) shifts load to the right (-y); applied below as
        //   Fz_FL -= dFz_lat_f, Fz_FR += dFz_lat_f (rear analogously).

        std::array<double, NUM_WHEELS> Fz;
        Fz[WHEEL_FL] = Fz_static_f - dFz_long_half - dFz_lat_f;
        Fz[WHEEL_FR] = Fz_static_f - dFz_long_half + dFz_lat_f;
        Fz[WHEEL_RL] = Fz_static_r + dFz_long_half - dFz_lat_r;
        Fz[WHEEL_RR] = Fz_static_r + dFz_long_half + dFz_lat_r;
        for (auto& v : Fz) if (v < 0.0) v = 0.0;
        for (int i = 0; i < NUM_WHEELS; ++i)
            if (!contacts[i].is_valid) Fz[i] = 0.0;
        // L3 may supply a dynamic (ride/road-coupled) tire load for grip in place
        // of this quasi-static Fz. One-shot: consumed here, re-set each L3 step.
        // KNOWN DEFECT (P1-2), left in place deliberately: only RK stage k1 sees
        // the injected load, k2..k4 fall back to the quasi-static Fz above, and
        // tire_Fz_ therefore reports the k4 (quasi-static) value.  Making it
        // step-scoped is a one-line change but moves the frozen D0 flat-road
        // baseline (measured: L3 state 5.01e-2 / force 2.08e2 N, L4 state
        // 6.67e-2 / force 1.82e2 N against tests/fixtures/d0_flat_contact_*),
        // i.e. it is a behavior change on flat road and needs the D0 fixtures
        // re-frozen as an explicit decision, not a silent one.
        if (use_ext_fz_) { Fz = ext_fz_; use_ext_fz_ = false; }
        // `is_valid=false` is non-contact, including on the L3/L4 external-Fz
        // path.  Re-mask after the override so no normal load, rolling
        // resistance, tire wrench, or transient update leaks through.
        for (int i = 0; i < NUM_WHEELS; ++i)
            if (!contacts[i].is_valid) Fz[i] = 0.0;

        const DriverCmd driver_cmd{
            steer_cmd,
            direct_l1_ ? 0.0 : cmd.throttle,
            direct_l1_ ? 0.0 : cmd.brake,
            direct_l1_ ? 1   : cmd.gear,
            direct_l1_ ? false : cmd.handbrake,
            direct_l1_ ? SteerMode::Angle : cmd.steer_mode,
            direct_l1_ ? 0.0 : cmd.steer_actuator,
        };
        SubsystemContext ctx{s, driver_cmd, 0.0};
        ctx.Fz = Fz;
        const SteeringOutput steer_out = steering_->apply(ctx);

        // Steer angle from rack_travel.
        // Dynamic mode: rack_travel from State (RK4-integrated via Rack EOM below).
        // Kinematic mode: rack_travel from steer_out (subsystem sets it directly).
        // Legacy subsystems set roadwheel_angle only (rack_travel=0) → fall through.
        const double rack_for_kin = (steer_out.mode == SteeringOutput::Mode::Dynamic)
            ? s.rack_travel : steer_out.rack_travel;
        const double d = (steer_kin_ && std::abs(rack_for_kin) > 1e-9)
            ? steer_kin_->compute(rack_for_kin).angle_avg()
            : steer_out.roadwheel_angle;

        // ---- Per-wheel steer angle with Ackerman correction ----
        // Average steer d -> per-axle inner/outer split.  Ackerman 0% = parallel,
        // 100% = perfect kinematic Ackerman (low-speed turning).
        double d_FL = d, d_FR = d;
        if (std::abs(d) > 1e-6 && vp_.ackerman_percent > 1e-9) {
            const double frac = std::clamp(vp_.ackerman_percent / 100.0, 0.0, 1.0);
            const double half = Tw_f * 0.5;
            const double sgn  = (d >= 0.0) ? 1.0 : -1.0;
            const double td_a = std::tan(std::abs(d));
            // R = L/tan(d): inner = atan(|tan d|/(1-|tan d|·half/L)), outer = +half term.
            const double d_inner = sgn * std::atan(td_a / (1.0 - td_a * half / L));
            const double d_outer = sgn * std::atan(td_a / (1.0 + td_a * half / L));
            const double d_FL_ack = (d > 0.0) ? d_inner : d_outer;
            const double d_FR_ack = (d > 0.0) ? d_outer : d_inner;
            d_FL = d + frac * (d_FL_ack - d);
            d_FR = d + frac * (d_FR_ack - d);
        }
        if (front_steer_external_) { d_FL = 0.0; d_FR = 0.0; }

        // ---- Per-tire velocity, slip, force ----
        std::array<Vec3,   NUM_WHEELS> F_body;
        std::array<Vec3,   NUM_WHEELS> F_applied;
        std::array<Vec3,   NUM_WHEELS> tire_F_disp;   // reported force (lateral faded by lambda)
        std::array<Vec3,   NUM_WHEELS> tire_F_wheel_disp;  // same, wheel frame (pre steer rotation)
        std::array<double, NUM_WHEELS> kappa, alpha;
        std::array<double, NUM_WHEELS> mz_wheel {{0.0, 0.0, 0.0, 0.0}};

        // Wheel position offsets in body frame (ax, ay relative to CG):
        const std::array<double, NUM_WHEELS> r_x = {{ +a,      +a,      -b,      -b      }};
        const std::array<double, NUM_WHEELS> r_y = {{ +Tw_f*0.5, -Tw_f*0.5, +Tw_r*0.5, -Tw_r*0.5 }};
        // Per-wheel total wheel-angle = Ackerman-corrected steer (front) +
        // bump-steer / kinematic toe from Ld4 (any wheel).
        const std::array<double, NUM_WHEELS> d_wheel = {{
            d_FL + toe_ext_[WHEEL_FL],
            d_FR + toe_ext_[WHEEL_FR],
            0.0  + toe_ext_[WHEEL_RL],
            0.0  + toe_ext_[WHEEL_RR],
        }};
        obs_wheel_angle_ = d_wheel;   // observation only (52b G1/G2)

        const bool plant    = skip_kinematic_blend(vp_, ts_);
        const double speed = std::hypot(vx, vy);
        double lambda_body = 1.0;
        if (!plant) {
            double lam_min = 1.0;
            for (int wi = 0; wi < NUM_WHEELS; ++wi) {
                if (ts_.for_wheel(wi).lugre.enabled) continue;
                double lam = std::clamp(speed / kStickBlend, 0.0, 1.0);
                lam = lam * lam * (3.0 - 2.0 * lam);
                lam_min = std::min(lam_min, lam);
            }
            lambda_body = lam_min;
        }
        std::array<double, NUM_WHEELS> fx_kin {{0.0, 0.0, 0.0, 0.0}};

        for (int i = 0; i < NUM_WHEELS; ++i) {
            const double di = d_wheel[i];
            const double cd_i = std::cos(di), sd_i = std::sin(di);
            // Contact normals are injected in world ENU.  Resolve them into
            // the planar body frame, then construct one shared exact contact
            // basis for both L3 and L4 (which delegate through this path).
            const Vec3& nw = contacts[i].normal;
            const bool canonical_flat = nw.x() == 0.0 && nw.y() == 0.0
                                      && nw.z() > 0.0;
            Vec3 normal_body;
            if (l4_contact_kinematics_.enabled && !canonical_flat) {
                normal_body = l4_contact_kinematics_.body_to_world.conjugate() * nw;
            } else {
                normal_body = Vec3(
                    std::cos(yaw) * nw.x() + std::sin(yaw) * nw.y(),
                   -std::sin(yaw) * nw.x() + std::cos(yaw) * nw.y(),
                    nw.z());
            }
            const ContactFrame contact_frame = make_contact_frame(
                normal_body, Vec3(cd_i, sd_i, 0.0));
            if (!contacts[i].is_valid || !contact_frame.valid) {
                F_body[i]      = Vec3::Zero();
                F_applied[i]   = Vec3::Zero();
                tire_F_disp[i] = Vec3::Zero();
                tire_F_wheel_disp[i] = Vec3::Zero();
                kappa[i]       = 0.0;
                alpha[i]       = 0.0;
                mz_wheel[i]    = 0.0;
                mx_w_[i]       = 0.0;   // airborne: no overturning (don't leak stale Mx to roll)
                contact_dy_[i] = 0.0;
                fx_kin[i]      = 0.0;
                wheel_mu_[i]       = 0.0;
                wheel_mu_peak_[i]  = 0.0;
                wheel_alpha_peak_[i] = 0.0;
                wheel_kappa_peak_[i] = 0.0;
                ci_[i]         = ITireModel::ContactInput{};  // neutral: no bristle/relax evolution
                transient_[i]  = ITireModel::Transient{};
                contact_active_[i] = false;
                contact_loads_[i] = detail::ContactLoad{};
                continue;
            }
            const double v_x_body = vx - r * r_y[i];
            const double v_y_body = vy + r * r_x[i];
            Vec3 wheel_velocity_body(v_x_body, v_y_body, 0.0);
            if (l4_contact_kinematics_.enabled && !canonical_flat) {
                const Vec3 lever(r_x[i], r_y[i], -h_cg);
                const Vec3 rigid_velocity = s.velocity
                    + l4_contact_kinematics_.angular_velocity_body.cross(lever);
                Vec3 wheel_velocity_world =
                    l4_contact_kinematics_.body_to_world * rigid_velocity;
                wheel_velocity_world.z() =
                    l4_contact_kinematics_.wheel_vertical_velocity_world[i];
                wheel_velocity_body =
                    l4_contact_kinematics_.body_to_world.conjugate()
                    * wheel_velocity_world;
            }
            const Vec3 contact_velocity = contact_frame.resolve_velocity(
                wheel_velocity_body);
            contact_active_[i] = true;

            const double mu_long_i = contacts[i].mu_long;
            const double mu_lat_i  = contacts[i].mu_lat;
            wheel_mu_[i] = std::min(mu_long_i, mu_lat_i);

            const bool lugre_i = ts_.for_wheel(i).lugre.enabled;
            const double lambda_i = (lugre_i || plant) ? 1.0 : lambda_body;

            // Raw contact kinematics + load handed to the tire; the tire owns slip /
            // Re / camber migration / transient. Stored per wheel so the per-stage
            // advance_bristle() / per-substep advance_relaxation() see this stage's
            // kinematics (mirrors the old *_last_ scratch).
            ITireModel::ContactInput ci;
            ci.Fz = Fz[i];
            ci.Vx = contact_velocity.x();
            ci.Vy = contact_velocity.y();
            ci.omega = s.wheel_spin[i]; ci.gamma = camber_ext_[i];
            ci.mu_long = mu_long_i; ci.mu_lat = mu_lat_i; ci.R0 = R;
            ci_[i] = ci;

            // Frozen per-RK4-stage force: slip / Re / camber / transient all live in
            // the tire now. The transient_ state is held frozen within the stage and
            // advanced between stages/substeps below.
            const ITireModel::Wrench w = wheel_tire_model(tire_, i)
                                             .evaluate(ci, transient_[i]);
            wheel_mu_peak_[i] = w.mu_peak;
            wheel_alpha_peak_[i] = w.alpha_peak;
            wheel_kappa_peak_[i] = w.kappa_peak;
            Re_w_[i]       = w.Re;
            contact_dy_[i] = w.contact_dy;
            mx_w_[i]       = w.Mx;        // camber migration (+ carcass Mx if any)
            const double k_slip = w.kappa;
            const double a_slip = w.alpha;

            const double muFz = std::min(mu_long_i, mu_lat_i) * std::max(0.0, Fz[i]);

            // Vehicle-side low-speed shaping stays here (integrator stabilization, not
            // tire physics): stick-blend lambda, Fx_hold creep, combined-slip clamp.
            double Fx_w = 0.0, Fy_w = 0.0;
            double Fxd = 0.0, Fyd = 0.0;
            if (lugre_i) {
                Fx_w = w.Fx;
                Fy_w = w.Fy;
                mz_wheel[i] = w.Mz;
                Fxd = Fx_w;
                Fyd = Fy_w;
            } else {
                const double hold_gate = plant ? 0.0
                    : (1.0 - lambda_i) * std::clamp(cmd.brake - cmd.throttle, 0.0, 1.0);
                double Fx_hold = -kStickC * contact_velocity.x() * hold_gate;
                if (std::abs(Fx_hold) > muFz) Fx_hold = std::copysign(muFz, Fx_hold);
                Fx_w = w.Fx + Fx_hold;
                Fy_w = lambda_i * w.Fy;
                fx_kin[i] = w.Fx;
                mz_wheel[i] = w.Mz * lambda_i;
                Fxd = lambda_i * w.Fx + Fx_hold;
                Fyd = Fy_w;
            }
            const double Fmag = std::hypot(Fx_w, Fy_w);
            if (!ts_.for_wheel(i).model_provides_combined_slip() && Fmag > muFz && Fmag > 1e-9) {
                const double c = muFz / Fmag;
                Fx_w *= c;
                Fy_w *= c;
            }
            if (lugre_i) fx_kin[i] = Fx_w;
            F_body[i] = contact_frame.tangential_force(Fx_w, Fy_w);
            const Vec3 full_contact_force =
                contact_frame.contact_force(Fx_w, Fy_w, Fz[i]);
            auto force_to_world = [&](const Vec3& force_body) {
                if (l4_contact_kinematics_.enabled && !canonical_flat) {
                    return l4_contact_kinematics_.body_to_world * force_body;
                }
                return Vec3(
                    std::cos(yaw) * force_body.x() - std::sin(yaw) * force_body.y(),
                    std::sin(yaw) * force_body.x() + std::cos(yaw) * force_body.y(),
                    force_body.z());
            };
            auto force_from_world = [&](const Vec3& force_world) {
                if (l4_contact_kinematics_.enabled && !canonical_flat) {
                    return l4_contact_kinematics_.body_to_world.conjugate()
                        * force_world;
                }
                return Vec3(
                    std::cos(yaw) * force_world.x() + std::sin(yaw) * force_world.y(),
                   -std::sin(yaw) * force_world.x() + std::cos(yaw) * force_world.y(),
                    force_world.z());
            };
            const Vec3 full_force_world = force_to_world(full_contact_force);
            Vec3 applied_force_world;
            if (canonical_flat) {
                // Preserve the legacy arithmetic exactly on flat road: the
                // suspension already carries Fz*world-z and the tire path only
                // applies its tangential body force.
                F_applied[i] = F_body[i];
                applied_force_world = force_to_world(F_applied[i]);
            } else {
                // road_dz and the L4 vertical spring are defined on world z.
                // Subtract that legacy load on the same axis, then resolve the
                // remaining physical force back to body coordinates for planar
                // body equations.  Subtracting Fz*body-z is incorrect at roll/pitch.
                applied_force_world = full_force_world - Fz[i] * Vec3::UnitZ();
                F_applied[i] = force_from_world(applied_force_world);
            }
            contact_loads_[i].full_force_body = full_contact_force;
            contact_loads_[i].applied_force_body = F_applied[i];
            contact_loads_[i].full_force_world = full_force_world;
            contact_loads_[i].applied_force_world = applied_force_world;
            if (canonical_flat) {
                contact_loads_[i].moment_delta_body = Vec3::Zero();
            } else {
                const double vertical_delta = F_applied[i].z();
                // The existing m*a*h terms already carry the horizontal-force
                // lever arm, and suspension carries r_xy cross Fz*e_z.  Only
                // the non-flat vertical correction remains for roll/pitch.
                contact_loads_[i].moment_delta_body = Vec3(
                    r_y[i] * vertical_delta,
                   -r_x[i] * vertical_delta,
                    0.0);
            }
            const double Fdm = std::hypot(Fxd, Fyd);
            if (!ts_.for_wheel(i).model_provides_combined_slip() && Fdm > muFz && Fdm > 1e-9) {
                const double c = muFz / Fdm;
                Fxd *= c;
                Fyd *= c;
            }
            tire_F_disp[i] = contact_frame.tangential_force(Fxd, Fyd);
            tire_F_wheel_disp[i] = Vec3(Fxd, Fyd, 0.0);
            kappa[i]  = k_slip;
            alpha[i]  = a_slip;
        }

        const auto dt_out = direct_l1_ ? DrivetrainOutput{}
                                       : drivetrain_->apply(ctx);
        const std::array<double, NUM_WHEELS> Td = dt_out.wheel_torque;
        std::array<double, NUM_WHEELS> Tb {{0.0, 0.0, 0.0, 0.0}};
        if (!direct_l1_) {
            const double effective_brake = driver_cmd.brake
                                           * (1.0 - std::clamp(dt_out.brake_absorbed, 0.0, 1.0));
            const DriverCmd cmd_residual{driver_cmd.handwheel_angle,
                                         driver_cmd.throttle, effective_brake,
                                         driver_cmd.gear, driver_cmd.handbrake};
            const SubsystemContext ctx_brake{s, cmd_residual, ctx.dt, ctx.Fz};
            Tb = brake_->wheel_torque(ctx_brake);
        }

        // ---- Body equations ----
        double Fx_total = 0.0, Fy_total = 0.0, Mz_total = 0.0;
        for (int i = 0; i < NUM_WHEELS; ++i) {
            Fx_total += F_applied[i].x();
            Fy_total += F_applied[i].y();
            Mz_total += r_x[i] * F_applied[i].y() - r_y[i] * F_applied[i].x();
        }
        // Per-tire Mz_wheel adds directly to body z (parallel axes, camber=0).
        for (int i = 0; i < NUM_WHEELS; ++i) Mz_total += mz_wheel[i];
        mz_front_sum_ = mz_wheel[WHEEL_FL] + mz_wheel[WHEEL_FR];
        const double F_aero = aero_el ? aero.fx_total
                            : 0.5 * vp_.air_density * vp_.aero_drag_coeff *
                              vp_.frontal_area * vx * std::abs(vx);
        double F_rr = 0.0;
        for (int wi = 0; wi < NUM_WHEELS; ++wi)
            F_rr += ts_.for_wheel(wi).rolling_resistance * Fz[wi];
        F_rr *= std::tanh(vx / 0.5);
        Fx_total -= F_aero;
        Fx_total -= F_rr;
        // D1's applied force contains Fz*n in the planar components because the
        // legacy suspension path subtracts only Fz*world-Z.  Add exactly the
        // residual required to obtain the road-frame gravity components.  This
        // avoids double-counting the normal contribution and is identically zero
        // on canonical flat road.
        // The leak is per wheel, sum_i Fz[i]*n_planar(i); an average normal
        // reproduces it only when all four normals are equal.  Heterogeneous
        // normals (one wheel on a banked patch) otherwise leave a spurious
        // in-plane force sum_i Fz[i]*n(i) - (sum_i Fz[i])*n_avg (1.1 kN,
        // 0.76 m/s^2 for 30 deg under one wheel).  F_applied - F_body is
        // exactly Fz[i]*(n_body(i) - R^T e_z), i.e. the leaked term in the very
        // frame D1 added it in (full quaternion on L4, yaw-only otherwise), so
        // this cancels identically - and is exactly zero on canonical flat road.
        double normal_leak_x = 0.0;
        double normal_leak_y = 0.0;
        for (int i = 0; i < NUM_WHEELS; ++i) {
            normal_leak_x += F_applied[i].x() - F_body[i].x();
            normal_leak_y += F_applied[i].y() - F_body[i].y();
        }
        Fx_total += m * gx_gravity - normal_leak_x;
        Fy_total += m * gy_gravity - normal_leak_y;
        if (ext_load_active_) {
            Fx_total += ext_load_.force.x();
            Fy_total += ext_load_.force.y();
            Mz_total += ext_load_.moment.z();
        }

        Deriv d_out;
        d_out.dx_world = vx * std::cos(yaw) - vy * std::sin(yaw);
        d_out.dy_world = vx * std::sin(yaw) + vy * std::cos(yaw);
        d_out.dyaw     = r;
        d_out.dvx      = Fx_total / m + vy * r;
        // Kinematic-dynamic blend (Kong 2015 / Polack 2017): the *lateral* states
        // (vy, r) cross-fade from pure dynamic at speed to pure slip-free kinematic
        // at rest. The lateral *force* is already faded by lambda (above), so the
        // dynamic part dies on its own as Vx->0; we just add the (1-lambda)
        // kinematic relaxation that pulls (vy, r) onto the geometric constraint
        // r = vx·tan(delta)/L. At rest this is pure kinematic (no force-induced
        // yaw -> no spin / stop oscillation); at lambda=1 it is the validated
        // dynamic model. Longitudinal (vx) stays fully dynamic.
        const double dvy_dyn = Fy_total / m - vx * r;
        const double dr_dyn  = Mz_total / Izz;
        const double delta_f = 0.5 * (d_wheel[WHEEL_FL] + d_wheel[WHEEL_FR]);
        const double r_kin   = (L > 1e-6) ? vx * std::tan(delta_f) / L : 0.0;
        const double vy_kin  = r_kin * b;
        bool lugre_all = true;
        for (int wi = 0; wi < NUM_WHEELS; ++wi)
            lugre_all = lugre_all && ts_.for_wheel(wi).lugre.enabled;
        if (lugre_all || plant) {
            d_out.dvy = dvy_dyn;
            d_out.dr  = dr_dyn;
        } else {
            d_out.dvy = dvy_dyn + (1.0 - lambda_body) * (vy_kin - vy) / kKinTau;
            d_out.dr  = dr_dyn  + (1.0 - lambda_body) * (r_kin  - r ) / kKinTau;
        }
        d_out.ax_body  = Fx_total / m;
        d_out.ay_body  = Fy_total / m;
        const bool open_diff = vp_.differential == VehicleParams::Differential::Open;
        // Effective per-wheel reflected engine inertia: gear-dependent from the
        // powertrain when it provides one (sentinel <0 -> legacy final-drive
        // reflection). The open-diff carrier inertia is derived from the SAME
        // per-wheel shares (axle = sum of its pair) so the divisor and the
        // coupling never disagree. For the legacy path this reproduces
        // axle_reflected_shares exactly (per-wheel share = 0.5 * axle).
        std::array<double, NUM_WHEELS> I_eng_w{};
        for (int i = 0; i < NUM_WHEELS; ++i) {
            double ie = drivetrain_->wheel_engine_inertia(i);
            I_eng_w[i] = (ie < 0.0) ? wheel_engine_inertia_share(vp_, i) : ie;
        }
        const double I_axle_f = I_eng_w[WHEEL_FL] + I_eng_w[WHEEL_FR];
        const double I_axle_r = I_eng_w[WHEEL_RL] + I_eng_w[WHEEL_RR];
        // Tire-force reaction torque uses the same effective rolling radius as the
        // slip definition (energetically consistent: free roll → kappa=0 → Fx=0).
        std::array<double, NUM_WHEELS> T_net{};
        if (direct_l1_) {
            // Brake opposes wheel rotation and must NOT drive it backwards (a friction brake
            // can only resist, not propel). tanh(omega/eps) gives the signed, vanishing-at-rest
            // brake direction, so a locked wheel settles at kappa~-1 instead of spinning
            // backward to kappa->-inf under a constant over-brake torque.
            constexpr double kBrakeOmegaEps = 2.0;  // [rad/s]
            for (int i = 0; i < NUM_WHEELS; ++i) {
                const double brake = cmd_l1_.brake_torque[i]
                    * std::tanh(s.wheel_spin[i] / kBrakeOmegaEps);
                T_net[i] = cmd_l1_.motor_torque[i] - brake - fx_kin[i] * Re_w_[i];
            }
        } else {
            for (int i = 0; i < NUM_WHEELS; ++i)
                T_net[i] = Td[i] + Tb[i] - fx_kin[i] * Re_w_[i];
        }
        if (open_diff) {
            // Open diff: each axle's engine/carrier inertia couples its wheel pair
            // (felt under symmetric accel, transparent to wheel-to-wheel differences).
            open_axle_spin_accel(d_out.domega[WHEEL_FL], d_out.domega[WHEEL_FR],
                                 T_net[WHEEL_FL], T_net[WHEEL_FR],
                                 I_wheel_[WHEEL_FL], I_wheel_[WHEEL_FR], I_axle_f);
            open_axle_spin_accel(d_out.domega[WHEEL_RL], d_out.domega[WHEEL_RR],
                                 T_net[WHEEL_RL], T_net[WHEEL_RR],
                                 I_wheel_[WHEEL_RL], I_wheel_[WHEEL_RR], I_axle_r);
        } else {
            // Locked / LSD: each wheel rigidly carries its half of the axle inertia.
            for (int i = 0; i < NUM_WHEELS; ++i)
                d_out.domega[i] = T_net[i] / (I_wheel_[i] + I_eng_w[i]);
        }

        // ---- Rack EOM (Dynamic steering mode only) ----
        // m_rack * xr'' = F_motor - F_tire_fb - c_rack * xr'
        //   F_tire_fb = sum(Mz_front)/R_pinion + sum(Fy_front)*caster_trail
        // Kinematic mode leaves drack_* = 0 (rack position is a constraint, not a state).
        if (steer_out.mode == SteeringOutput::Mode::Dynamic) {
            const double m_rack   = std::max(1e-3, vp_.rack_mass);
            const double c_rack   = vp_.rack_damping;
            const double R_pinion = std::max(1e-4, vp_.pinion_radius);
            const double trail    = vp_.caster_trail;
            const double Mz_front = mz_wheel[WHEEL_FL] + mz_wheel[WHEEL_FR];
            const double Fy_front = F_body[WHEEL_FL].y() + F_body[WHEEL_FR].y();
            const double F_tire_fb = Mz_front / R_pinion + Fy_front * trail;
            d_out.drack_travel   = s.rack_velocity;
            d_out.drack_velocity = (steer_out.motor_force - F_tire_fb
                                    - c_rack * s.rack_velocity) / m_rack;
        }

        // ---- Diagnostics ----
        tire_F_       = tire_F_disp;
        tire_F_wheel_ = tire_F_wheel_disp;
        tire_Fz_  = Fz;  // scalar normal-load magnitude along each contact z_c
        slip_ratio_ = kappa;
        slip_angle_ = alpha;

        return d_out;
    }

    State apply(const State& s0, const Deriv& d, double h) {
        State s = s0;
        s.position.x() = s0.position.x() + d.dx_world * h;
        s.position.y() = s0.position.y() + d.dy_world * h;
        const double new_yaw = yaw_from_quat(s0.orientation) + d.dyaw * h;
        s.orientation = quat_from_euler({0.0, 0.0, new_yaw});
        s.velocity.x() = s0.velocity.x() + d.dvx * h;
        s.velocity.y() = s0.velocity.y() + d.dvy * h;
        s.angular_velocity.z() = s0.angular_velocity.z() + d.dr * h;
        for (int i = 0; i < NUM_WHEELS; ++i) {
            s.wheel_spin[i] = s0.wheel_spin[i] + d.domega[i] * h;
        }
        // Rack EOM (Dynamic steering mode only; zero when Kinematic).
        s.rack_travel   = s0.rack_travel   + d.drack_travel   * h;
        s.rack_velocity = s0.rack_velocity + d.drack_velocity * h;
        // Steering lock: clamp rack travel to ±(max_steer · ratio); kill velocity
        // into the stop so a constant motor torque rests at the lock (no runaway).
        const double rack_lock = vp_.max_steer_angle_wheel * std::max(1e-6, vp_.steering_ratio);
        if (s.rack_travel >  rack_lock) { s.rack_travel =  rack_lock; if (s.rack_velocity > 0.0) s.rack_velocity = 0.0; }
        if (s.rack_travel < -rack_lock) { s.rack_travel = -rack_lock; if (s.rack_velocity < 0.0) s.rack_velocity = 0.0; }
        return s;
    }

    // LuGre bristle z — advanced once per RK4 stage at the sub-substep dt, against the
    // kinematics of the stage just evaluated (stored in ci_).
    void advance_bristle_(double dt) {
        for (int i = 0; i < NUM_WHEELS; ++i) {
            if (!contact_active_[i]) continue;
            if (!ts_.for_wheel(i).lugre.enabled) continue;
            transient_[i] = wheel_tire_model(tire_, i)
                                .advance_bristle(ci_[i], transient_[i], dt);
        }
    }
    // Carcass/belt + relaxation-length lag — advanced once per substep at the full dt,
    void advance_relaxation_(double dt) {
        for (int i = 0; i < NUM_WHEELS; ++i) {
            if (contact_active_[i]) {
                transient_[i] = wheel_tire_model(tire_, i)
                                    .advance_relaxation(ci_[i], transient_[i], dt);
            }
        }
    }

    void substep(const ContactArray& contacts, double h) {
        const State s0 = state_;
        // Keep the normal-load forcing fixed across the four RK stages.  Stage-
        // local yaw-rate drift otherwise breaks the exact +/-bank mirror even as
        // h->0.  It is refreshed at every physical substep, not held for a full
        // caller step when substepping is active.
        // Known limitation (P3-7): freezing this forcing over the four stages
        // leaves the load channel first-order accurate in h (its state-
        // dependent part is held at the stage-0 value) even though the state
        // integrator is RK4.  Not restructured here; substep size bounds it.
        centripetal_accel_substep_ = s0.velocity.x()
                                      * s0.angular_velocity.z();
        vy_r_substep_ = s0.velocity.y() * s0.angular_velocity.z();
        const bool lugre_on = [&]() {
            for (int wi = 0; wi < NUM_WHEELS; ++wi)
                if (ts_.for_wheel(wi).lugre.enabled) return true;
            return false;
        }();
        const double hz = 0.25 * h;
        if (sp_.integrator == SolverParams::Integrator::Euler) {
            const Deriv k = derivatives(s0, contacts);
            state_   = apply(s0, k, h);
            ax_prev_ = k.ax_body;
            ay_prev_ = k.ay_body;
            ax_ext_prev_ = ext_load_active_ ? ext_load_.force.x() / vp_.mass : 0.0;
            ay_ext_prev_ = ext_load_active_ ? ext_load_.force.y() / vp_.mass : 0.0;
            if (lugre_on) advance_bristle_(h);
            return;
        }
        const Deriv k1 = derivatives(s0,                       contacts);
        if (lugre_on) advance_bristle_(hz);
        const Deriv k2 = derivatives(apply(s0, k1, 0.5 * h),  contacts);
        if (lugre_on) advance_bristle_(hz);
        const Deriv k3 = derivatives(apply(s0, k2, 0.5 * h),  contacts);
        if (lugre_on) advance_bristle_(hz);
        const Deriv k4 = derivatives(apply(s0, k3, h),        contacts);
        if (lugre_on) advance_bristle_(hz);

        Deriv k;
        k.dx_world = (k1.dx_world + 2*k2.dx_world + 2*k3.dx_world + k4.dx_world) / 6.0;
        k.dy_world = (k1.dy_world + 2*k2.dy_world + 2*k3.dy_world + k4.dy_world) / 6.0;
        k.dyaw     = (k1.dyaw     + 2*k2.dyaw     + 2*k3.dyaw     + k4.dyaw)     / 6.0;
        k.dvx      = (k1.dvx      + 2*k2.dvx      + 2*k3.dvx      + k4.dvx)      / 6.0;
        k.dvy      = (k1.dvy      + 2*k2.dvy      + 2*k3.dvy      + k4.dvy)      / 6.0;
        k.dr       = (k1.dr       + 2*k2.dr       + 2*k3.dr       + k4.dr)       / 6.0;
        k.ax_body  = (k1.ax_body  + 2*k2.ax_body  + 2*k3.ax_body  + k4.ax_body)  / 6.0;
        k.ay_body  = (k1.ay_body  + 2*k2.ay_body  + 2*k3.ay_body  + k4.ay_body)  / 6.0;
        for (int i = 0; i < NUM_WHEELS; ++i) {
            k.domega[i] = (k1.domega[i] + 2*k2.domega[i] + 2*k3.domega[i] + k4.domega[i]) / 6.0;
        }
        k.drack_travel   = (k1.drack_travel   + 2*k2.drack_travel   + 2*k3.drack_travel   + k4.drack_travel)   / 6.0;
        k.drack_velocity = (k1.drack_velocity + 2*k2.drack_velocity + 2*k3.drack_velocity + k4.drack_velocity) / 6.0;
        state_   = apply(s0, k, h);
        ax_prev_ = k.ax_body;
        ay_prev_ = k.ay_body;
        ax_ext_prev_ = ext_load_active_ ? ext_load_.force.x() / vp_.mass : 0.0;
        ay_ext_prev_ = ext_load_active_ ? ext_load_.force.y() / vp_.mass : 0.0;
        // Carcass relaxation + relaxation-length lag, once per substep against the final
        // stage's geometric slip. The tire owns the update; the cadence (per-substep at h,
        // not per-stage) is preserved here. See advance_relaxation_.
        advance_relaxation_(h);
    }

    VehicleParams vp_;
    TireSetup     ts_;
    SolverParams  sp_;
    std::unique_ptr<ITireModel> inj_tire_;
    std::array<std::unique_ptr<ITireModel>, NUM_WHEELS> tire_ {};
    std::shared_ptr<IDrivetrain>         drivetrain_;
    std::shared_ptr<IAeroModel> aero_module_;   // work order 51 (null = built-in aero)
    AeroState aero_ride_ {};   // ride states of the L3 host (work order 51); vx unused
    std::shared_ptr<IBrakeSystem>        brake_;
    std::shared_ptr<ISteeringSystem>     steering_;
    // 51c: slots holding a user module (kept across initialize / reset).
    bool user_drivetrain_ {false}, user_brake_ {false}, user_steering_ {false};
    std::unique_ptr<ISteeringKinematics> steer_kin_;  // rack_travel → FL/FR angles
    mutable std::array<double, NUM_WHEELS> obs_wheel_angle_ {};  // 52b G1/G2 observation
    std::array<double, NUM_WHEELS> I_wheel_ {{1.0, 1.0, 1.0, 1.0}};

    State state_;
    double ax_prev_ {0.0};
    double ay_prev_ {0.0};
    double ax_felt_ {0.0};   // specific force (accel - tangential gravity) for transfer/attitude
    double ay_felt_ {0.0};
    double centripetal_accel_substep_ {0.0};  // v_x*r fixed across one RK substep [m/s^2]
    double vy_r_substep_ {0.0};               // v_y*r fixed across one RK substep [m/s^2]
    // Set when body-forward was (anti)parallel to the contact normal and the
    // road frame had to be rebuilt (see derivatives()); warned once.
    bool road_frame_degenerate_ {false};
    bool road_frame_degenerate_logged_ {false};
    double roll_qs_ {0.0};   // quasi-static roll/pitch incl. CG-migration (set in step)
    double pitch_qs_ {0.0};
    double mz_front_sum_ {0.0};
    std::array<Vec3,   NUM_WHEELS> tire_F_     {};
    std::array<Vec3,   NUM_WHEELS> tire_F_wheel_ {};
    std::array<double, NUM_WHEELS> tire_Fz_    {};
    std::array<double, NUM_WHEELS> slip_ratio_ {};
    std::array<double, NUM_WHEELS> slip_angle_ {};
    std::array<double, NUM_WHEELS> wheel_mu_       {};
    std::array<double, NUM_WHEELS> wheel_mu_peak_ {};
    std::array<double, NUM_WHEELS> wheel_alpha_peak_ {};
    std::array<double, NUM_WHEELS> wheel_kappa_peak_ {};
    CmdL4 cmd_l4_ {};
    CmdL1 cmd_l1_ {};
    bool  direct_l1_ {false};
    // Per-wheel tire transient (belt / relaxation / LuGre bristle z), OWNED here so the
    // RK4 integrator can freeze/advance it; the tire backend integrates it via
    // advance_bristle()/advance_relaxation(). ci_ holds the contact kinematics the tire
    // was last evaluated at (per stage), feeding those advance calls.
    std::array<ITireModel::Transient, NUM_WHEELS> transient_ {};
    std::array<bool, NUM_WHEELS> contact_active_ {{false, false, false, false}};
    detail::L4ContactKinematics l4_contact_kinematics_ {};
    std::array<detail::ContactLoad, NUM_WHEELS> contact_loads_ {};
    mutable std::array<ITireModel::ContactInput, NUM_WHEELS> ci_ {};
    mutable std::array<double, NUM_WHEELS> Re_w_ {{0.31, 0.31, 0.31, 0.31}};  // effective rolling radius per wheel
    mutable std::array<double, NUM_WHEELS> contact_dy_ {{0.0, 0.0, 0.0, 0.0}};  // camber lateral contact offset
    mutable std::array<double, NUM_WHEELS> mx_w_ {{0.0, 0.0, 0.0, 0.0}};  // per-wheel overturning moment
    // External per-wheel camber input (set by Ld3 or caller before step).
    std::array<double, NUM_WHEELS> camber_ext_      {{0.0, 0.0, 0.0, 0.0}};
    // External per-wheel toe input (additive to Ackerman steer angle).
    std::array<double, NUM_WHEELS> toe_ext_         {{0.0, 0.0, 0.0, 0.0}};
    bool front_steer_external_ {false};   // 52b plan B, set by the L3 / L4 host
    // External per-wheel Fz for grip (L3 dynamic load), one-shot per step.
    std::array<double, NUM_WHEELS> ext_fz_          {{0.0, 0.0, 0.0, 0.0}};
    bool use_ext_fz_ {false};
    ExternalBodyLoad ext_load_ {};
    bool ext_load_active_ {false};
    double ax_ext_prev_ {0.0};
    double ay_ext_prev_ {0.0};
};

}  // namespace

std::unique_ptr<IVehicleDynamics> create_seven_dof() {
    return std::make_unique<SevenDOFDynamics>();
}

std::unique_ptr<IVehicleDynamics> create_seven_dof(std::unique_ptr<ITireModel> tire) {
    return std::make_unique<SevenDOFDynamics>(std::move(tire));
}

bool detail::set_l4_contact_kinematics(
    IVehicleDynamics& dynamics,
    const detail::L4ContactKinematics& context) noexcept {
    auto* seven = dynamic_cast<SevenDOFDynamics*>(&dynamics);
    if (seven == nullptr) return false;
    seven->set_l4_contact_kinematics(context);
    return true;
}

std::array<detail::ContactLoad, NUM_WHEELS> detail::contact_loads(
    const IVehicleDynamics& dynamics) noexcept {
    const auto* seven = dynamic_cast<const SevenDOFDynamics*>(&dynamics);
    if (seven == nullptr) return {};
    return seven->contact_loads();
}

namespace detail {

void seven_dof_set_aero_ride(IVehicleDynamics& dyn, double dz, double pitch, double roll) {
    if (auto* p = dynamic_cast<SevenDOFDynamics*>(&dyn)) p->set_aero_ride(dz, pitch, roll);
}

void seven_dof_set_front_steer_external(IVehicleDynamics& dyn, bool on) {
    if (auto* p = dynamic_cast<SevenDOFDynamics*>(&dyn)) p->set_front_steer_external(on);
}

std::array<double, NUM_WHEELS> seven_dof_wheel_angle_obs(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const SevenDOFDynamics*>(&dyn);
    return p ? p->wheel_angle_obs() : std::array<double, NUM_WHEELS>{};
}

}  // namespace detail

}  // namespace vdsim
