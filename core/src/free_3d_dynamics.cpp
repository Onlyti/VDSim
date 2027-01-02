#include "vdsim/snapshot.hpp"
#include "vdsim/aero.hpp"
#include "vdsim/coordinate.hpp"
#include "vdsim/default_subsystems.hpp"
#include "vdsim/drivetrain_inertia.hpp"
#include "vdsim/interfaces.hpp"
#include "vdsim/ladder_lowering.hpp"
#include "vdsim/multibody.hpp"
#include "vdsim/subsystems.hpp"

#include "free_3d_aero_internal.hpp"
#include "module_guard_internal.hpp"
#include "free_3d_jacking_internal.hpp"
#include "free_3d_reaction_internal.hpp"
#include "free_3d_rotor_internal.hpp"
#include "free_3d_wheel_gyro_internal.hpp"
#include "steer_geometry_internal.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <limits>
#include <memory>
#include <numeric>
#include <type_traits>
#include <utility>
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
constexpr double kStickBlend   = 3.0;
constexpr double kStickC       = 6.0e4;
constexpr double kWheelSpinDrag = 2.5;
constexpr double kTireDampRatio = 0.08;   // tire-spring damping ratio (strut path)
constexpr double kStopStiffness = 2.0e6;  // bump/rebound stop rate [N/m] (strut path)
// Free-3D unsprung: stiff perpendicular bushing standing in for the rigid suspension
// links (the wheel is located horizontally by the A-arms). Soft along the strut axis
// (the coilover); stiff perpendicular so the link is effectively rigid. At 1e8 N/m the
// cornering-load compliance is ~40 um (vs 0.4 mm at 1e7) — a hard link for all practical
// purposes — while the unsprung natural frequency (~250 Hz on 40 kg, critically damped)
// stays comfortably RK4-stable at 2e-4 s. A TRUE hard constraint is not used: in the
// k->inf limit the wheel collapses onto the strut line (x_u = mount + s*u_hat), which
// makes the spring deflection the independent coordinate again -> the reduced-coordinate
// loss of quasi-static roll stiffness. The stiff penalty IS that limit minus a few um and
// already delivers the link reaction to the body, so it keeps the roll stiffness. Verified
// stable up to 1e9 (4 um); 1e10 is RK4-unstable (omega*dt > 2.8). Env: VDSIM_KLINK.
constexpr double kLinkStiffness = 1.0e8;   // [N/m] perpendicular (rigid-link penalty)
// Unsprung drive/brake reaction through the corner linkage (knuckle pitch rate +
// detail::split_knuckle_reaction). Off until that route is validated together with the
// corner-model pitch behaviour (PROP-1915, user decision 10-29); while off, an unsprung
// reaction on a linkage path resolves like sprung and an explicit key warns once.
constexpr bool kKnuckleReactionRoute = false;

class Free3DDynamics final : public IVehicleDynamics, public detail::ModuleGuardHost {
public:
    Free3DDynamics() = default;
    explicit Free3DDynamics(std::unique_ptr<ITireModel> tire)
        : inj_tire_(std::move(tire)) {}

    Level level() const noexcept override { return Level::L5_Stunt; }
    bool models_channel(ModeledChannel c) const noexcept override {
        switch (c) {
            case ModeledChannel::RollPitchRate: return true;   // full 3D angular velocity is the integrated state
            // Strut travel exists only on the spatial-suspension path; the penalty
            // path rides the wheel rigidly and leaves susp_compression at 0.
            case ModeledChannel::WheelTravel:   return sp_.l5_spatial_suspension;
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
        for (int i = 0; i < NUM_WHEELS; ++i) {
            if (vp.wheel_inertia[i] > 0.0) {
                I_wheel_[i] = vp.wheel_inertia[i];
            } else {
                const double m_w = vp.unsprung_mass[i] > 0.0 ? vp.unsprung_mass[i] : 25.0;
                I_wheel_[i] = std::max(0.01, 0.5 * m_w * R * R);
            }
        }
        const double a = vp.cg_to_front, b = vp.cg_to_rear;
        const double tw_f = vp.track_front * 0.5, tw_r = vp.track_rear * 0.5;
        // cg_height is the whole-vehicle CG (work order 47). The penalty path rides the
        // whole vehicle as one rigid body, so its origin is that CG. The strut / DAE path
        // integrates the sprung body alone, whose CG sits at the derived h_s above
        // ground; cg_height_ref=sprung keeps the 0.8.1 body-at-cg_height meaning.
        validate_cg_height_ref(vp);
        sprung_ref_ = cg_height_ref_is_sprung(vp);
        const double h_body = sp.l5_spatial_suspension ? l5_strut_body_height(vp)
                                                       : vp.cg_height;
        // Aero wrenches are formed about the ground-referenced point at cg_height
        // (aero.cpp); shifting them to the body origin adds dz x F with dz = h - h_body.
        aero_origin_dz_ = vp.cg_height - h_body;
        aero_slopes_ = aero_has_active_slopes(vp);
        const double hz  = -(h_body - R);
        r_body_[WHEEL_FL] = Vec3(a,  tw_f, hz);
        r_body_[WHEEL_FR] = Vec3(a, -tw_f, hz);
        r_body_[WHEEL_RL] = Vec3(-b,  tw_r, hz);
        r_body_[WHEEL_RR] = Vec3(-b, -tw_r, hz);
        I_body_inv_ = Vec3(
            1.0 / std::max(1.0, vp.inertia_diag.x()),
            1.0 / std::max(1.0, vp.inertia_diag.y()),
            1.0 / std::max(1.0, vp.inertia_diag.z()));
        // Spatial-strut static preload: each strut carries the sprung corner load so
        // comp=0 is the static ride position (sum F_preload = m_sprung·g). Droop stop
        // at the spring's free length (F_susp=0); bump room above static.
        const double ms = vp.mass_sprung > 1.0 ? vp.mass_sprung : vp.mass;
        const double Lwb = vp.wheelbase > 1e-6 ? vp.wheelbase : 2.7;
        const double Fs_f = 0.5 * ms * kGravity * vp.cg_to_rear  / Lwb;
        const double Fs_r = 0.5 * ms * kGravity * vp.cg_to_front / Lwb;
        F_preload_ = {{Fs_f, Fs_f, Fs_r, Fs_r}};
        for (int i = 0; i < NUM_WHEELS; ++i) {
            const double ks = std::max(1.0, vp.spring_stiffness[i]);
            comp_min_[i] = -F_preload_[i] / ks;   // rebound stop engages (spring free length)
            comp_max_[i] =  0.10;                 // bump stop engages [m] above static
        }
        rebuild_actuators_(false);
        validate_steer_input(vp_);
        validate_l5_steer_input(vp_);
        gyro_mode_ = wheel_gyro_mode(vp_);
        rotor_axis_ = rotor_axis_vector(vp_);
        validate_rack_per_rad(vp_);
        for (int axle = 0; axle < 2; ++axle) {
            const bool front = (axle == 0);
            drive_unsprung_[axle] = resolved_torque_reaction(vp_, true, front)
                                    == VehicleParams::TorqueReaction::Unsprung;
            brake_unsprung_[axle] = resolved_torque_reaction(vp_, false, front)
                                    == VehicleParams::TorqueReaction::Unsprung;
        }
        targets_checked_ = false;
        refresh_all_hardpoints();
        if (const char* kl = std::getenv("VDSIM_KLINK")) k_link_ = std::atof(kl);
        spdlog::debug("[L5 free-3D] init: mass={:.0f} kg, I=({:.0f},{:.0f},{:.0f})",
                      vp.mass, vp.inertia_diag.x(), vp.inertia_diag.y(), vp.inertia_diag.z());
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
        v.push_back(mz_front_sum_);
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
        mz_front_sum_ = snap::get(v, p);
    }

    void reset(const State& s) noexcept override {
        state_ = s;
        state_.orientation.normalize();
        // Seed the wheel-centre world position/velocity at the static mount (rides with the
        // body). The strut path then integrates these as free-3D particles; the penalty path
        // keeps them rigid. Maintained on every step (see apply), so always the true wheel
        // centre — no path-dependent special-casing.
        {
            const Mat3 R = state_.orientation.toRotationMatrix();
            for (int i = 0; i < NUM_WHEELS; ++i) {
                state_.unsprung_pos[i] = state_.position + R * r_body_[i];
                state_.unsprung_vel[i] =
                    R * (state_.velocity + state_.angular_velocity.cross(r_body_[i]));
                state_.susp_compression[i] = 0.0;
                state_.susp_velocity[i]    = 0.0;
                mount_query_[i] = state_.unsprung_pos[i];
            }
        }
        ax_prev_ = 0.0;
        ay_prev_ = 0.0;
        direct_l1_ = false;
        transient_.fill(ITireModel::Transient{});
        ci_.fill(ITireModel::ContactInput{});
        Re_w_.fill(vp_.wheel_radius_nominal > 1e-6 ? vp_.wheel_radius_nominal : 0.32);
        if (aero_module_ && !aero_settling_) aero_module_->reset();
        rebuild_actuators_(true);
        tire_F_.fill(Vec3::Zero());
        tire_Fz_.fill(0.0);
        slip_ratio_.fill(0.0);
        slip_angle_.fill(0.0);
        wheel_mu_.fill(0.0);
        mz_front_sum_ = 0.0;
        gamma_dae_.fill(0.0);
        toe_dae_.fill(0.0);
        rack_dy_.fill(0.0);
        path_valid_.fill(false);
        zdot_prev_.fill(0.0);
        zdot_init_.fill(false);
        path_off_.fill(Vec3::Zero());
        path_tan_.fill(Vec3::UnitZ());
        theta_p_.fill(0.0);
        theta_valid_.fill(false);
        spring_valid_.fill(false);
        const mb::PrescribedCornerMotion mot {};
        if (mb_dae_front_) {
            mb_state_[WHEEL_FL] = {}; mb_state_[WHEEL_FR] = {};
            mb_dae_front_->initialize(mb_state_[WHEEL_FL], mot);
            mb_dae_front_->initialize(mb_state_[WHEEL_FR], mot);
        }
        if (mb_dae_rear_) {
            mb_state_[WHEEL_RL] = {}; mb_state_[WHEEL_RR] = {};
            mb_dae_rear_->initialize(mb_state_[WHEEL_RL], mot);
            mb_dae_rear_->initialize(mb_state_[WHEEL_RR], mot);
        }
        refresh_all_hardpoints();
    }

    void step(const ControlInput& u,
              const ContactArray& contacts,
              double dt) noexcept override {
        // CmdL1 drives the wheels with its own per-wheel torques (0.9.1 D1a, same
        // rule as the 7-DOF model): the drivetrain and brake subsystems are bypassed,
        // their pedal channels stay 0 and only the steer is taken from CmdL1.
        direct_l1_ = std::holds_alternative<CmdL1>(u);
        CmdL4 cmd;
        if (direct_l1_) {
            cmd_l1_ = std::get<CmdL1>(u);
            cmd.steer_angle_wheel = cmd_l1_.steer_angle_wheel;
            bool bad = false;
            for (int i = 0; i < NUM_WHEELS; ++i) {
                if (!std::isfinite(cmd_l1_.motor_torque[i])) { cmd_l1_.motor_torque[i] = 0.0; bad = true; }
                if (!std::isfinite(cmd_l1_.brake_torque[i])) { cmd_l1_.brake_torque[i] = 0.0; bad = true; }
            }
            if (bad) spdlog::warn("[L5] non-finite CmdL1 torque sanitized");
        } else {
            cmd = lower_to_l4(u);
        }
        if (!(dt > 0.0)) return;
        if (!targets_checked_) warn_equivalent_reactions();

        const DriverCmd driver_cmd{
            cmd.steer_angle_wheel, cmd.throttle, cmd.brake, cmd.gear, cmd.handbrake};
        SubsystemContext ctx{state_, driver_cmd, dt};
        brake_->begin_step(ctx, dt);
        drivetrain_->begin_step(ctx, dt);
        steering_->begin_step(ctx, dt);
        if (aero_module_ && !aero_settling_) aero_module_->begin_step(ctx, dt);

        // Free-3D strut: freeze the wheel-particle position the (once-per-step) contact
        // query evaluated penetration at (the provider now samples the surface at the actual
        // x_u, not the rigid hub), so the substep correction only tracks the SMALL wheel
        // motion within the step — exact on curved surfaces, no planar-extrapolation false
        // contact when the wheel leaves a loop/bank.
        if (sp_.l5_spatial_suspension) {
            for (int i = 0; i < NUM_WHEELS; ++i)
                mount_query_[i] = state_.unsprung_pos[i];
        }

        // Advance the corner suspension kinematics once per outer step (toe/camber from
        // the prescribed strut travel), held constant through the substeps below — like
        // L4's once-per-step DAE update. No-op unless strut path + a corner DAE attached.
        update_corner_dae(cmd, dt);

        const int N = solver_substeps(sp_, dt);
        const double h = dt / static_cast<double>(N);
        for (int i = 0; i < N; ++i) substep(cmd, contacts, h);
    }

    const State& state() const noexcept override { return state_; }

    // User-defined modules. L5 carries the planar actuator subsystems (no vertical
    // suspension/ARB objects), so brake/steering/drivetrain can be replaced.
    /**
     * @brief Build the built-in drivetrain / brake / steering; keep user modules (51c).
     *
     * A slot filled by set_*_module() keeps its (guarded) user module across
     * initialize() and reset(), except during the aero settle run, which runs on the
     * built-in modules; set_aero_settling(false) puts the user modules back.
     * @param reset_user true on the reset path: call reset() on the kept user modules.
     */
    void rebuild_actuators_(bool reset_user) noexcept {
        const bool keep = !aero_settling_;
        if (user_drivetrain_ && keep) {
            drivetrain_ = user_drivetrain_;
            if (reset_user) drivetrain_->reset();
        } else {
            drivetrain_ = make_default_drivetrain(vp_, vp_.drive_deadtime_s);
        }
        if (user_brake_ && keep) {
            brake_ = user_brake_;
            if (reset_user) brake_->reset();
        } else {
            brake_ = make_default_brake(vp_, vp_.brake_deadtime_s);
        }
        if (user_steering_ && keep) {
            steering_ = user_steering_;
            if (reset_user) steering_->reset();
        } else {
            steering_ = make_default_steering(vp_, vp_.steer_deadtime_s);
        }
    }
    bool set_brake_module(std::shared_ptr<IBrakeSystem> m) override {
        if (!m) return false;
        brake_ = detail::guard_brake(std::move(m), &module_latch_);
        user_brake_ = brake_;
        return true;
    }
    bool set_steering_module(std::shared_ptr<ISteeringSystem> m) override {
        if (!m) return false;
        steering_ = detail::guard_steering(std::move(m), &module_latch_);
        user_steering_ = steering_;
        return true;
    }
    bool set_drivetrain_module(std::shared_ptr<IDrivetrain> m) override {
        if (!m) return false;
        drivetrain_ = detail::guard_drivetrain(std::move(m), &module_latch_);
        user_drivetrain_ = drivetrain_;
        return true;
    }
    // Aero module (work order 51). Attach before reset(): reset runs the settle run that
    // gives the module its static reference.
    bool set_aero_module(std::shared_ptr<IAeroModel> m) override {
        if (!m) return false;
        warn_aero_module_replaces(vp_);
        aero_module_ = detail::guard_aero(std::move(m), &module_latch_);
        return true;
    }

    // B2: attach the L4 corner DAE for an axle (FL/FR if front, else RL/RR). The same
    // topology drives both corners; each keeps its own DAE state fed by its strut travel.
    void attach_mb_corner(bool front, mb::SuspensionTopology topo, bool enable) {
        mb::PrescribedCornerMotion mot {};
        targets_checked_ = false;
        if (front) {
            mb_topo_front_   = std::move(topo);
            mb_enabled_front_ = enable;
            mb_dae_front_ = enable ? mb::create_hard_joint_dae_model(mb_topo_front_) : nullptr;
            rack_ratio_dae_ = nullptr;
            if (mb_dae_front_) {
                mb_dae_front_->initialize(mb_state_[WHEEL_FL], mot);
                mb_dae_front_->initialize(mb_state_[WHEEL_FR], mot);
                const mb::CornerTravelMaps t0 = mb_dae_front_->travel_maps(0.0, 0.0, Vec3::Zero());
                w0_[WHEEL_FL] = t0.w; w0_[WHEEL_FR] = t0.w;
                cache_coil(WHEEL_FL, t0); cache_coil(WHEEL_FR, t0);
            }
        } else {
            mb_topo_rear_   = std::move(topo);
            mb_enabled_rear_ = enable;
            mb_dae_rear_ = enable ? mb::create_hard_joint_dae_model(mb_topo_rear_) : nullptr;
            if (mb_dae_rear_) {
                mb_dae_rear_->initialize(mb_state_[WHEEL_RL], mot);
                mb_dae_rear_->initialize(mb_state_[WHEEL_RR], mot);
                const mb::CornerTravelMaps t0 = mb_dae_rear_->travel_maps(0.0, 0.0, Vec3::Zero());
                w0_[WHEEL_RL] = t0.w; w0_[WHEEL_RR] = t0.w;
                cache_coil(WHEEL_RL, t0); cache_coil(WHEEL_RR, t0);
            }
        }
        refresh_all_hardpoints();
    }

    // 48c: exported names and axle offsets of one axle, from its corner model and vp_.
    void update_hardpoint_layout(int axle) {
        const mb::IHardJointDaeModel* dae = axle == 0 ? mb_dae_front_.get()
                                                      : mb_dae_rear_.get();
        if (!dae) {
            hp_names_[axle].clear();
            hp_excluded_[axle].clear();
            hp_dx_[axle] = 0.0;
            hp_dy_[axle] = 0.0;
            return;
        }
        const Vec3 w = dae->wheel_center_design();
        hp_excluded_[axle] = dae->hardpoint_export_excluded();
        hp_names_[axle] = hp_excluded_[axle].empty() ? dae->hardpoint_names()
                                                     : std::vector<std::string>{};
        hp_dx_[axle] = axle == 0 ? (0.0 - w.x()) : (-vp_.wheelbase - w.x());
        hp_dy_[axle] = w.y() - 0.5 * (axle == 0 ? vp_.track_front : vp_.track_rear);
    }
    // 48c: hardpoints of wheel i at its current corner state and rack input, in the
    // vehicle design frame (axle x offset, right side mirrored). Pure read of the model.
    void refresh_hardpoints(int i, double rack_dy) {
        const bool front = (i == WHEEL_FL || i == WHEEL_FR);
        const bool right = (i == WHEEL_FR || i == WHEEL_RR);
        const mb::IHardJointDaeModel* dae = front ? mb_dae_front_.get() : mb_dae_rear_.get();
        if (!dae || !hp_excluded_[front ? 0 : 1].empty()) {
            hp_count_[i] = 0;
            hp_[i].fill(Vec3::Zero());
            return;
        }
        mb::CornerPoints raw {};
        const int n = dae->hardpoints_at(mb_state_[i], rack_dy, raw);
        mb::corner_points_to_vehicle(raw, n, right, hp_dx_[front ? 0 : 1], hp_[i]);
        hp_count_[i] = n;
    }
    void refresh_all_hardpoints() {
        update_hardpoint_layout(0);
        update_hardpoint_layout(1);
        for (int i = 0; i < NUM_WHEELS; ++i) refresh_hardpoints(i, rack_dy_[i]);
    }
    // Cache the coil rate / free length at attach so the coil-spring (k_coil*(l-l_free)*MR)
    // reproduces the wheel-rate model's STATIC load and rate (k_coil = ks/MR0^2), then turns
    // progressive away from static. Needs F_preload_ already set (initialize runs first).
    void cache_coil(int i, const mb::CornerTravelMaps& t0) {
        if (t0.spring_len < 0.0 || std::abs(t0.motion_ratio) < 1e-4) return;
        const double MR0 = t0.motion_ratio;
        const double ks  = std::max(1.0, vp_.spring_stiffness[i]);
        k_coil_[i] = ks / std::max(MR0 * MR0, 1e-6);
        l_free_[i] = t0.spring_len - F_preload_[i] / (k_coil_[i] * MR0);
        mr0_[i]    = MR0;
    }
    bool mb_enabled(int axle) const noexcept {
        return axle == 0 ? mb_enabled_front_ : mb_enabled_rear_;
    }
    void set_contact_provider(IContactProvider* p) noexcept { provider_ = p; }
    // Work order 51: static aero reference hooks (free_3d_aero_internal.hpp).
    bool aero_needs_settle() const noexcept { return aero_slopes_ || aero_module_ != nullptr; }
    void set_aero_settling(bool on) noexcept {
        aero_settling_ = on;
        // 51c: the user modules (reset by the reset() before the settle run) come back.
        if (!on) {
            if (user_drivetrain_) drivetrain_ = user_drivetrain_;
            if (user_brake_) brake_ = user_brake_;
            if (user_steering_) steering_ = user_steering_;
        }
    }
    // Work order 51 B3b-L5i: read-only observation of the first aero evaluation.
    void arm_aero_obs() noexcept { aero_obs_ = detail::AeroObs{}; }
    detail::AeroObs aero_obs() const noexcept { return aero_obs_; }
    void record_aero_obs(const AeroLoads& al, const AeroState& as, double vx) noexcept {
        if (aero_obs_.count++ != 0) return;
        aero_obs_.fz_front = al.fz_front;
        aero_obs_.fz_rear = al.fz_rear;
        aero_obs_.dz = as.dz;
        aero_obs_.pitch = as.pitch;
        aero_obs_.vx = vx;
    }
    void set_aero_reference(double z, double pitch, double roll) noexcept {
        aero_ref_z_ = z;
        aero_ref_pitch_ = pitch;
        aero_ref_roll_ = roll;
    }
    /// @brief Install the 49a P10b connection-pair probe (empty = off). @param p sink
    void set_jacking_probe(detail::JackingPairProbe p) { jack_probe_ = std::move(p); }
    std::array<double, NUM_WHEELS> wheel_camber() const noexcept { return gamma_dae_; }
    /// Reflected spin inertia per wheel of the last spin equation (work order 52).
    std::array<double, NUM_WHEELS> engine_inertia_obs() const noexcept { return obs_I_eng_; }
    /// Wheel spin inertia per wheel the spin equation uses (work order 52).
    std::array<double, NUM_WHEELS> wheel_inertia_obs() const noexcept { return I_wheel_; }
    std::array<double, NUM_WHEELS> wheel_toe()    const noexcept { return toe_dae_; }
    std::array<double, NUM_WHEELS> rack_dy()      const noexcept { return rack_dy_; }
    // 52b plan B: rack ratio of the front corner DAE, probed once per attach.
    mutable const mb::IHardJointDaeModel* rack_ratio_dae_ = nullptr;
    mutable detail::RackRatio rack_ratio_ {};
    /**
     * @brief Rack ratio of the attached front corner DAE (warns once when not derivable).
     * @return derived ratio, or the rack_per_rad fallback (derived false)
     */
    const detail::RackRatio& front_rack_ratio() const {
        const mb::IHardJointDaeModel* dae = mb_dae_front_.get();
        if (!dae) {
            rack_ratio_ = detail::RackRatio{vp_.rack_per_rad, 0.0, false};
            rack_ratio_dae_ = nullptr;
            return rack_ratio_;
        }
        if (dae != rack_ratio_dae_) {
            rack_ratio_ = detail::derive_rack_ratio(
                [dae](double y) { return dae->pose_at_travel(0.0, y, Vec3::Zero()).toe_rad; },
                vp_.rack_per_rad);
            rack_ratio_dae_ = dae;
            if (!rack_ratio_.derived)
                detail::warn_rack_ratio_not_derivable("L5", rack_ratio_.dpsi_drack);
        }
        return rack_ratio_;
    }
    /// @brief True when the front hardpoint corner steers from its geometry (plan B).
    bool front_geometry_steer() const {
        return sp_.l5_spatial_suspension && mb_enabled_front_ && mb_dae_front_ != nullptr
               && front_rack_ratio().derived;
    }
    std::array<bool, NUM_WHEELS> kin_valid() const noexcept {
        std::array<bool, NUM_WHEELS> v {};
        for (int i = 0; i < NUM_WHEELS; ++i) {
            const bool front = (i == WHEEL_FL || i == WHEEL_FR);
            v[i] = sp_.l5_spatial_suspension &&
                   (front ? mb_dae_front_ != nullptr : mb_dae_rear_ != nullptr);
        }
        return v;
    }
    std::array<WheelHardpoints, NUM_WHEELS> wheel_hardpoints() const {
        static_assert(kMaxWheelHardpoints == mb::kMaxCornerHardpoints,
                      "WheelHardpoints and CornerPoints must hold the same count");
        const auto valid = kin_valid();
        std::array<WheelHardpoints, NUM_WHEELS> out {};
        for (int i = 0; i < NUM_WHEELS; ++i) {
            if (!valid[i]) continue;
            out[i].count = hp_count_[i];
            out[i].p = hp_[i];
        }
        return out;
    }
    HardpointLayout hardpoint_layout() const {
        HardpointLayout lay;
        lay.names = hp_names_;
        lay.axle_offset_x = hp_dx_;
        lay.wheel_center_dy = hp_dy_;
        lay.excluded = hp_excluded_;
        return lay;
    }

    // Strut spring + stop force [N] at the current state (damper excluded); NaN off
    // the spatial-strut path.
    std::array<double, NUM_WHEELS> strut_force() const noexcept {
        std::array<double, NUM_WHEELS> f;
        f.fill(std::numeric_limits<double>::quiet_NaN());
        if (!sp_.l5_spatial_suspension) return f;
        for (int i = 0; i < NUM_WHEELS; ++i) {
            double F_spring = 0.0, F_stop = 0.0;
            strut_spring(i, state_.susp_compression[i], F_spring, F_stop);
            f[i] = F_spring + F_stop;
        }
        return f;
    }

    // A corner linkage exists only on the strut path with an attached corner model that
    // reports the knuckle orientation.
    bool linkage_present(int axle) const {
        if (!sp_.l5_spatial_suspension) return false;
        const mb::IHardJointDaeModel* dae = axle == 0 ? mb_dae_front_.get()
                                                      : mb_dae_rear_.get();
        return dae && detail::knuckle_pitch_rate(*dae, 0.0, 0.0, Vec3::Zero()).has_value();
    }

    // An unsprung reaction goes through the knuckle only where a linkage is present and
    // the knuckle route is enabled; it is not, until that route is validated (PROP-1915),
    // so every unsprung reaction currently lands on the chassis like sprung.
    bool linkage_available(int axle) const {
        return kKnuckleReactionRoute && linkage_present(axle);
    }

    // drive_front, drive_rear, brake_front, brake_rear -> sprung/unsprung/equivalent.
    std::array<std::string, 4> reaction_targets() const {
        std::array<std::string, 4> out;
        int k = 0;
        for (const bool drive : {true, false}) {
            for (const bool front : {true, false}) {
                const bool uns = resolved_torque_reaction(vp_, drive, front)
                                 == VehicleParams::TorqueReaction::Unsprung;
                out[k++] = !uns ? "sprung"
                                : (linkage_available(front ? 0 : 1) ? "unsprung" : "equivalent");
            }
        }
        return out;
    }

    std::array<Vec3, NUM_WHEELS>   tire_forces_body() const override { return tire_F_; }
    std::array<double, NUM_WHEELS> tire_Fz()           const override { return tire_Fz_; }
    std::array<double, NUM_WHEELS> wheel_slip_ratio()  const override { return slip_ratio_; }
    std::array<double, NUM_WHEELS> wheel_slip_angle()  const override { return slip_angle_; }
    // Friction coefficient each wheel's contact reported at the last force
    // evaluation (0.9.1 A4): min(mu_long, mu_lat), 0 for an invalid contact.
    std::array<double, NUM_WHEELS> wheel_mu()          const override { return wheel_mu_; }
    const ITireModel* tire(int wheel) const override {
        if (wheel < 0 || wheel >= NUM_WHEELS) return nullptr;
        return tire_[wheel].get();
    }

    double roll_angle_qs()  const override {
        return euler_from_quat(state_.orientation).roll;
    }
    double pitch_angle_qs() const override {
        return euler_from_quat(state_.orientation).pitch;
    }
    double ax_body_est() const override { return ax_prev_; }
    double ay_body_est() const override { return ay_prev_; }
    double steering_rack_torque() const override {
        return mz_front_sum_ / std::max(1e-6, vp_.steering_ratio);
    }

    bool set_external_body_load(const ExternalBodyLoad& load) noexcept override {
        ext_load_ = load;
        ext_load_active_ = (load.force != Vec3::Zero() || load.moment != Vec3::Zero());
        return true;
    }

    /// User-module fault latch (work order 51b).
    detail::ModuleFaultLatch& module_latch() override { return module_latch_; }

private:
    detail::ModuleFaultLatch module_latch_;
    // Strut spring force along the strut axis at compression comp (+ toward body):
    // coil rate via the held eye-to-eye length and motion ratio when the DAE exposes
    // the spring geometry, else the constant wheel rate; plus the bump/rebound stop.
    void strut_spring(int i, double comp, double& F_spring, double& F_stop) const noexcept {
        const double ks  = std::max(1.0, vp_.spring_stiffness[i]);
        if (spring_valid_[i]) {
            const double MR = motion_ratio_[i];
            const double l_local = spring_len_[i] + MR * (comp - comp_held_[i]);
            F_spring = k_coil_[i] * (l_local - l_free_[i]) * MR;
        } else {
            F_spring = F_preload_[i] + ks * comp;
        }
        if (F_spring < 0.0) F_spring = 0.0;          // coilover cannot pull
        F_stop = 0.0;
        if (comp > comp_max_[i])                     // bump/rebound stops engage at
            F_stop = kStopStiffness * (comp - comp_max_[i]);   // the real wheel travel
        else if (comp < comp_min_[i])                // (comp), so they stay on comp.
            F_stop = kStopStiffness * (comp - comp_min_[i]);
    }

    // An explicit "unsprung" that the current path resolves like sprung is reported
    // once per process (the unset default is not): one warning where no linkage exists,
    // a separate one where a linkage exists but the knuckle route is not enabled.
    void warn_equivalent_reactions() {
        targets_checked_ = true;
        static std::atomic<bool> warned{false};
        static std::atomic<bool> warned_linkage{false};
        const char* names[4] = {"drive_reaction_front", "drive_reaction_rear",
                                "brake_reaction_front", "brake_reaction_rear"};
        const std::optional<VehicleParams::TorqueReaction>* vals[4] = {
            &vp_.drive_reaction_front, &vp_.drive_reaction_rear,
            &vp_.brake_reaction_front, &vp_.brake_reaction_rear};
        for (int k = 0; k < 4; ++k) {
            const bool front = (k % 2 == 0);
            if (!(*vals[k] && **vals[k] == VehicleParams::TorqueReaction::Unsprung)
                || linkage_available(front ? 0 : 1))
                continue;
            if (!linkage_present(front ? 0 : 1)) {
                if (!warned.exchange(true))
                    spdlog::warn("[vdsim L5] {}=unsprung has no corner linkage on this path "
                                 "(penalty, or strut without a corner model); the reaction "
                                 "goes to the chassis, same as sprung", names[k]);
            } else if (!warned_linkage.exchange(true)) {
                spdlog::warn("[vdsim L5] {}=unsprung through the corner linkage is not "
                             "validated yet; the reaction goes to the chassis, same as "
                             "sprung", names[k]);
            }
        }
    }

    struct Deriv {
        Vec3 dp_world {Vec3::Zero()};
        Vec3 d_v_body {Vec3::Zero()};
        Vec3 d_omega  {Vec3::Zero()};
        double ax_body {0.0};
        double ay_body {0.0};
        std::array<double, NUM_WHEELS> domega {{0.0, 0.0, 0.0, 0.0}};
        // Free-3D unsprung point-mass DOF (zero on the penalty path): d/dt of the
        // world-frame wheel-centre position (= unsprung velocity) and velocity (= accel).
        std::array<Vec3, NUM_WHEELS> d_u_pos {{Vec3::Zero(), Vec3::Zero(),
                                               Vec3::Zero(), Vec3::Zero()}};
        std::array<Vec3, NUM_WHEELS> d_u_vel {{Vec3::Zero(), Vec3::Zero(),
                                               Vec3::Zero(), Vec3::Zero()}};
    };

    static Vec3 wheel_tangent_frame(const Vec3& n_in, const Vec3& body_fwd,
                                    double steer, Vec3& t_lat_out) {
        Vec3 n = n_in.normalized();
        Vec3 t_long = body_fwd - n * body_fwd.dot(n);
        if (t_long.squaredNorm() < 1e-12) {
            Vec3 lat = n.cross(Vec3::UnitX());
            if (lat.squaredNorm() < 1e-12) lat = n.cross(Vec3::UnitY());
            t_long = lat.cross(n);
        }
        t_long.normalize();
        if (std::abs(steer) > 1e-12) {
            const Quat q(Eigen::AngleAxisd(steer, n));
            t_long = q * t_long;
        }
        t_lat_out = n.cross(t_long).normalized();
        return t_long;
    }


    Deriv derivatives(const State& s,
                    const CmdL4& cmd,
                    const ContactArray& contacts) {
        for (int i = 0; i < NUM_WHEELS; ++i)
            wheel_mu_[i] = contacts[i].is_valid
                ? std::min(contacts[i].mu_long, contacts[i].mu_lat) : 0.0;
        const Mat3 R = s.orientation.toRotationMatrix();
        const Vec3 v_body = s.velocity;
        const Vec3 omega  = s.angular_velocity;
        const double m    = vp_.mass;
        const double Rwh  = vp_.wheel_radius_nominal;
        // Spatial-strut path: the 6-DOF body is the sprung mass; the (unclamped) tire
        // stiffness acts on the per-corner unsprung mass. Penalty path leaves m_body==m,
        // so its arithmetic is byte-identical to before.
        const bool strut = sp_.l5_spatial_suspension;
        // Body = sprung mass only: total minus the four unsprung particles, so the whole
        // vehicle sums back to the total mass (keeps flat handling matched to L2/L3).
        double m_unsprung_sum = 0.0;
        for (int i = 0; i < NUM_WHEELS; ++i)
            m_unsprung_sum += std::max(1.0, vp_.unsprung_mass[i]);
        const double m_body = strut ? std::max(1.0, m - m_unsprung_sum) : m;
        const double L = vp_.wheelbase;
        const double Tw_f = vp_.track_front;

        const DriverCmd driver_cmd{
            cmd.steer_angle_wheel, cmd.throttle, cmd.brake, cmd.gear, cmd.handbrake};
        SubsystemContext ctx{s, driver_cmd, 0.0};

        // Penalty-path contact cap (stability of the rigid-glued contact). The loop is now
        // a general surface (LoopGround penalty contact), so there is no loop-specific cap.
        const double Fz_cap = 6.0 * m * kGravity / static_cast<double>(NUM_WHEELS);
        double k_tire_sum = 0.0;
        for (int wi = 0; wi < NUM_WHEELS; ++wi)
            k_tire_sum += ts_.for_wheel(wi).tire_vertical_stiffness;
        const double k_tire_pen_avg = k_tire_sum / static_cast<double>(NUM_WHEELS);
        const double c_vert = 2.0 * std::sqrt(
            std::max(1.0, k_tire_pen_avg) * m / static_cast<double>(NUM_WHEELS));
        const Vec3 ez_world = R.col(2);   // body up axis in world (strut travel axis)
        std::array<double, NUM_WHEELS> Fz {};
        for (int i = 0; i < NUM_WHEELS; ++i) {
            if (!contacts[i].is_valid) { Fz[i] = 0.0; continue; }
            const Vec3& rb = r_body_[i];
            const Vec3 n = contacts[i].normal.normalized();
            if (strut) {
                // Free-3D unsprung: the wheel centre is the inertial particle x_u. The
                // contact provider reported penetration for the RIGID hub frozen at the
                // step-start mount (mount_query_); the real penetration corrects for the
                // wheel's displacement from that frozen hub along the contact normal.
                const Vec3 x_u = s.unsprung_pos[i];
                const Vec3 v_u = s.unsprung_vel[i];
                // The provider sampled the surface AT the wheel particle (wheel_world_positions
                // uses unsprung_pos), so penetration<=0 means the wheel is genuinely off the
                // surface -> no force. (Don't let the within-step correction below manufacture
                // contact from the clamped-to-zero gap, which gave false contact when the wheel
                // left a loop/bank.) When in contact, the correction tracks the wheel's small
                // within-step motion relative to the once-per-step contact query.
                const double pen_rigid = contacts[i].penetration;
                if (pen_rigid <= 0.0) { Fz[i] = 0.0; continue; }
                const double pen = pen_rigid - (x_u - mount_query_[i]).dot(n);
                if (pen <= 0.0) { Fz[i] = 0.0; continue; }
                const double pen_dot = -v_u.dot(n);   // road frozen -> rate is wheel only
                const double m_u = std::max(1.0, vp_.unsprung_mass[i]);
                const double k_tire_strut = std::max(1.0, ts_.for_wheel(i).tire_vertical_stiffness);
                const double c_t = kTireDampRatio * 2.0 * std::sqrt(k_tire_strut * m_u);
                // No artificial cap: the tire deforms, so Fz keeps rising with the
                // (penetration) deformation. The stunt Fz_cap is a penalty-path-only hack.
                Fz[i] = std::max(0.0, k_tire_strut * pen + c_t * pen_dot);
                continue;
            }
            if (contacts[i].penetration <= 0.0) { Fz[i] = 0.0; continue; }
            const Vec3 v_hub = R * (v_body + omega.cross(rb));
            const double pen = contacts[i].penetration;
            const double vn  = -v_hub.dot(n);
            const double k_tire_i = std::min(80000.0,
                std::max(1.0, ts_.for_wheel(i).tire_vertical_stiffness));
            Fz[i] = std::clamp(k_tire_i * pen + c_vert * vn, 0.0, Fz_cap);
        }
        ctx.Fz = Fz;
        const bool rack_mode = steer_input_is_rack(vp_);
        const double d_cmd = rack_mode ? 0.0 : steering_->apply(ctx).roadwheel_angle;
        // 52b plan B: a geometry-steered front hardpoint corner carries the whole
        // road-wheel yaw in its toe (knuckle rotation), so the tyre loop adds no command
        // steer (ackerman_percent ignored there). The steering call above is kept.
        const double d = front_geometry_steer() ? 0.0 : d_cmd;

        double d_FL = d, d_FR = d;
        if (!rack_mode && std::abs(d) > 1e-6 && vp_.ackerman_percent > 1e-9) {
            const double frac = std::clamp(vp_.ackerman_percent / 100.0, 0.0, 1.0);
            const double half = Tw_f * 0.5;
            const double sgn  = (d >= 0.0) ? 1.0 : -1.0;
            const double td_a = std::tan(std::abs(d));
            const double d_inner = sgn * std::atan(td_a / (1.0 - td_a * half / L));
            const double d_outer = sgn * std::atan(td_a / (1.0 + td_a * half / L));
            const double d_FL_ack = (d > 0.0) ? d_inner : d_outer;
            const double d_FR_ack = (d > 0.0) ? d_outer : d_inner;
            d_FL = d + frac * (d_FL_ack - d);
            d_FR = d + frac * (d_FR_ack - d);
        }
        const std::array<double, NUM_WHEELS> d_wheel = {{
            d_FL, d_FR, 0.0, 0.0}};

        const Vec3 body_fwd = R * Vec3::UnitX();
        const double speed = (R * v_body).norm();
        double lambda_body = 1.0;
        for (int wi = 0; wi < NUM_WHEELS; ++wi) {
            if (ts_.for_wheel(wi).lugre.enabled) continue;
            double lam = std::clamp(speed / kStickBlend, 0.0, 1.0);
            lam = lam * lam * (3.0 - 2.0 * lam);
            lambda_body = std::min(lambda_body, lam);
        }

        Vec3 F_total_world = Vec3(0.0, 0.0, -m_body * kGravity);
        Vec3 tau_body = Vec3::Zero();
        std::array<Vec3, NUM_WHEELS> F_body {};
        std::array<double, NUM_WHEELS> kappa {}, alpha {};
        std::array<double, NUM_WHEELS> mz_wheel {{0.0, 0.0, 0.0, 0.0}};
        std::array<double, NUM_WHEELS> fx_kin {{0.0, 0.0, 0.0, 0.0}};
        // Free-3D unsprung derivatives (zero on the penalty path): d(x_u)/dt = v_u and
        // d(v_u)/dt = a_u, both world frame.
        std::array<Vec3, NUM_WHEELS> d_upos {{Vec3::Zero(), Vec3::Zero(),
                                              Vec3::Zero(), Vec3::Zero()}};
        std::array<Vec3, NUM_WHEELS> d_uvel {{Vec3::Zero(), Vec3::Zero(),
                                              Vec3::Zero(), Vec3::Zero()}};

        for (int i = 0; i < NUM_WHEELS; ++i) {
            if (strut) {
                // Free-3D unsprung point mass x_u, connected to the body mount by a
                // two-point bushing: SOFT along the strut axis u_hat (= body up) is the
                // coilover; STIFF perpendicular stands in for the rigid links. The tire
                // force acts on the wheel (arbitrary-surface: Fz along the contact normal
                // n, slip from the real wheel-centre velocity v_u). The body feels ONLY
                // the connection reaction at the mount (+ its moment) — the tire reaches
                // the chassis through the bushing, so every body<->wheel force is a genuine
                // two-point element and the strut roll moment is delivered directly.
                const Vec3& rb = r_body_[i];
                const Vec3 F_total_before = F_total_world;           // P10b probe only
                const Vec3 mount   = s.position + R * rb;             // current mount, world
                const Vec3 v_mount = R * (v_body + omega.cross(rb));  // its world velocity
                const Vec3 u_hat   = ez_world;                        // strut axis (body up)
                const Vec3 x_u = s.unsprung_pos[i];
                const Vec3 v_u = s.unsprung_vel[i];
                const double m_u = std::max(1.0, vp_.unsprung_mass[i]);
                const Vec3 rel  = x_u - mount;
                const Vec3 vrel = v_u - v_mount;
                const double comp     = rel.dot(u_hat);   // strut compression (+ toward body)
                const double comp_dot = vrel.dot(u_hat);
                const double cs  = std::max(0.0, vp_.damper_coefficient[i]);
                // Strut spring force (body-up, +up when compressed). With a DAE exposing the
                // real spring geometry: coil rate via eye-to-eye length and motion ratio,
                // F = k_coil*(l-l_free)*MR, linearised in comp within the step (slope =
                // k_coil*MR^2 = local wheel rate) -> progressive + bump/rebound asymmetric.
                // Otherwise: constant wheel rate (preload + ks*comp). Plus the stops.
                double F_spring = 0.0, F_stop = 0.0;
                strut_spring(i, comp, F_spring, F_stop);
                // Damper: coil-over rate scales with MR^2 too (force along the strut =
                // c_coil*MR*comp_dot, generalized force = *MR), matched to cs at static.
                double cs_eff = cs;
                if (spring_valid_[i]) {
                    const double r = motion_ratio_[i] / mr0_[i];
                    cs_eff = cs * r * r;
                }
                const double F_susp = F_spring + cs_eff * comp_dot + F_stop;
                // Perpendicular bushing (rigid-link penalty), critically damped. With a corner
                // DAE attached it constrains the wheel to the REAL hardpoint travel path
                // (target = mount + R*migration, perpendicular to the path tangent), so the
                // tangent's fore-aft/lateral slope turns tyre Fx/Fy into a vertical reaction
                // -> anti-dive/squat and roll-centre migration emerge from geometry. Without a
                // DAE it falls back to a straight body-up strut (constant motion ratio).
                Vec3 rel_perp, vrel_perp;
                if (path_valid_[i]) {
                    const Vec3 target = mount + R * path_off_[i];
                    Vec3 t_hat = R * path_tan_[i];
                    const double tn = t_hat.norm();
                    t_hat = tn > 1e-9 ? (t_hat / tn) : u_hat;
                    const Vec3 dev = x_u - target;
                    rel_perp  = dev  - dev.dot(t_hat)  * t_hat;
                    vrel_perp = vrel - vrel.dot(t_hat) * t_hat;
                } else {
                    rel_perp  = rel  - comp     * u_hat;
                    vrel_perp = vrel - comp_dot * u_hat;
                }
                const double cb = 2.0 * std::sqrt(k_link_ * m_u);
                const Vec3 F_bush = -k_link_ * rel_perp - cb * vrel_perp;  // on wheel

                Vec3 tire_total = Vec3::Zero();
                if (Fz[i] > 1.0) {
                    Vec3 n = contacts[i].normal.normalized();
                    Vec3 t_lat;
                    // DAE toe adds to the steer angle (bump-steer); camber flows via gamma.
                    Vec3 t_long = wheel_tangent_frame(n, body_fwd,
                                                      d_wheel[i] + toe_dae_[i], t_lat);
                    const double v_long_k = v_u.dot(t_long);
                    const double v_lat    = v_u.dot(t_lat);
                    ITireModel::ContactInput ci;
                    ci.Fz = Fz[i]; ci.Vx = v_long_k; ci.Vy = v_lat;
                    ci.omega = s.wheel_spin[i]; ci.gamma = gamma_dae_[i];
                    ci.mu_long = contacts[i].mu_long; ci.mu_lat = contacts[i].mu_lat;
                    ci.R0 = Rwh;
                    ci_[i] = ci;
                    const ITireModel::Wrench w = wheel_tire_model(tire_, i)
                                                     .evaluate(ci, transient_[i]);
                    Re_w_[i] = w.Re; kappa[i] = w.kappa; alpha[i] = w.alpha;

                    const double muFz = std::min(contacts[i].mu_long, contacts[i].mu_lat)
                                        * std::max(0.0, Fz[i]);
                    const bool lugre_i = ts_.for_wheel(i).lugre.enabled;
                    const double lambda_i = lugre_i ? 1.0 : lambda_body;
                    double Fx_w = 0.0, Fy_w = 0.0;
                    if (lugre_i) {
                        Fx_w = w.Fx; Fy_w = w.Fy; mz_wheel[i] = w.Mz;
                    } else {
                        const double hold_gate = (1.0 - lambda_i) *
                            std::clamp(cmd.brake - cmd.throttle, 0.0, 1.0);
                        double Fx_hold = -kStickC * (R * v_body).dot(t_long) * hold_gate;
                        if (std::abs(Fx_hold) > muFz) Fx_hold = std::copysign(muFz, Fx_hold);
                        Fx_w = w.Fx + Fx_hold;
                        Fy_w = lambda_i * w.Fy;
                        fx_kin[i] = w.Fx;
                        mz_wheel[i] = w.Mz * lambda_i;
                    }
                    const double Fmag = std::hypot(Fx_w, Fy_w);
                    if (!ts_.for_wheel(i).model_provides_combined_slip()
                        && Fmag > muFz && Fmag > 1e-9) {
                        const double c = muFz / Fmag; Fx_w *= c; Fy_w *= c;
                    }
                    if (lugre_i) fx_kin[i] = Fx_w;
                    tire_total = Fx_w * t_long + Fy_w * t_lat + Fz[i] * n;
                } else {
                    ci_[i] = ITireModel::ContactInput{};   // neutral: no transient evolution
                }
                // Unsprung Newton (world): tire + strut (-F_susp along u_hat) + bushing +
                // gravity. No frame-coupling shortcut — x_u is a genuine inertial particle.
                const Vec3 F_strut_on_u = -F_susp * u_hat;
                const Vec3 a_u = (tire_total + F_strut_on_u + F_bush
                                  + Vec3(0.0, 0.0, -m_u * kGravity)) / m_u;
                d_upos[i] = v_u;
                d_uvel[i] = a_u;
                // Body feels the equal-opposite connection reaction. The massless links
                // between the mount and the wheel particle carry it to the particle, so the
                // chassis also takes the couple (x_u - mount) x F_conn: the reaction acts on
                // the line through the particle and the internal pair has no net moment
                // (work order 57 C). cg_height_ref: sprung keeps the 0.8.1 mount arm.
                const Vec3 F_conn = -(F_strut_on_u + F_bush);   // = F_susp*u_hat - F_bush
                F_total_world += F_conn;
                F_body[i] = R.transpose() * F_conn;
                const Vec3 r_arm = sprung_ref_ ? rb : Vec3(rb + R.transpose() * rel);
                tau_body += r_arm.cross(F_body[i]);
                tau_body.z() += mz_wheel[i];
                if (jack_probe_) {   // 49a P10b diagnostic: observes, never feeds back
                    detail::JackingPairSample js;
                    js.corner = i;
                    js.path_valid = path_valid_[i];
                    js.f_on_body = F_total_world - F_total_before;
                    js.f_on_body_moment = R * F_body[i];
                    js.f_on_wheel = m_u * a_u - tire_total
                                    - Vec3(0.0, 0.0, -m_u * kGravity);
                    js.jack_radius = jack_radius_[i];
                    js.contact_radius = vp_.wheel_radius_nominal;
                    js.tyre_force_body = R.transpose() * tire_total;
                    js.unsprung_inertia_body = R.transpose() * (m_u * a_u);
                    js.unsprung_weight_body =
                        R.transpose() * Vec3(0.0, 0.0, -m_u * kGravity);
                    js.conn_on_body_body = F_body[i];
                    js.strut_force = F_susp;
                    js.path_tangent_body = path_tan_[i];
                    js.cp_slope_body = probe_cp_slope_[i];
                    jack_probe_(js);
                }
                continue;
            }
            if (!contacts[i].is_valid || contacts[i].penetration <= 0.0) {
                F_body[i] = Vec3::Zero();
                ci_[i] = ITireModel::ContactInput{};   // neutral: no transient evolution
                continue;
            }
            const Vec3& rb = r_body_[i];
            const Vec3 v_hub_world = R * (v_body + omega.cross(rb));
            Vec3 n = contacts[i].normal.normalized();
            Vec3 t_lat;
            Vec3 t_long = wheel_tangent_frame(n, body_fwd, d_wheel[i], t_lat);
            // General contact-frame slip on any surface (flat / banked / loop): the
            // wheel-heading projection onto the contact tangent plane is the longitudinal
            // direction everywhere, no loop-specific tangent fallback.
            const double v_long_k = v_hub_world.dot(t_long);
            const double v_lat = v_hub_world.dot(t_lat);

            // Inverted tire: kinematics in (contact-frame), wrench out. The tire owns slip /
            // Re / transient; this model keeps only the integrator stabilization below.
            ITireModel::ContactInput ci;
            ci.Fz = Fz[i]; ci.Vx = v_long_k; ci.Vy = v_lat;
            ci.omega = s.wheel_spin[i]; ci.gamma = 0.0;
            ci.mu_long = contacts[i].mu_long; ci.mu_lat = contacts[i].mu_lat; ci.R0 = Rwh;
            ci_[i] = ci;
            const ITireModel::Wrench w = wheel_tire_model(tire_, i)
                                             .evaluate(ci, transient_[i]);
            Re_w_[i] = w.Re;
            kappa[i] = w.kappa;
            alpha[i] = w.alpha;

            if (Fz[i] < 1.0) {
                F_body[i] = Vec3::Zero();
                continue;
            }

            const double muFz = std::min(contacts[i].mu_long, contacts[i].mu_lat)
                                * std::max(0.0, Fz[i]);
            const bool lugre_i = ts_.for_wheel(i).lugre.enabled;
            const double lambda_i = lugre_i ? 1.0 : lambda_body;
            double Fx_w = 0.0, Fy_w = 0.0;
            if (lugre_i) {
                Fx_w = w.Fx;
                Fy_w = w.Fy;
                mz_wheel[i] = w.Mz;
            } else {
                const double hold_gate = (1.0 - lambda_i) *
                    std::clamp(cmd.brake - cmd.throttle, 0.0, 1.0);
                double Fx_hold = -kStickC * (R * v_body).dot(t_long) * hold_gate;
                if (std::abs(Fx_hold) > muFz) Fx_hold = std::copysign(muFz, Fx_hold);
                Fx_w = w.Fx + Fx_hold;
                Fy_w = lambda_i * w.Fy;
                fx_kin[i] = w.Fx;
                mz_wheel[i] = w.Mz * lambda_i;
            }
            const double Fmag = std::hypot(Fx_w, Fy_w);
            if (!ts_.for_wheel(i).model_provides_combined_slip() && Fmag > muFz && Fmag > 1e-9) {
                const double c = muFz / Fmag;
                Fx_w *= c;
                Fy_w *= c;
            }
            if (lugre_i) fx_kin[i] = Fx_w;
            Vec3 F_w = Fx_w * t_long + Fy_w * t_lat + Fz[i] * n;
            F_total_world += F_w;
            F_body[i] = R.transpose() * F_w;
            tau_body += rb.cross(F_body[i]);
            tau_body.z() += mz_wheel[i];
        }

        const double vx_fwd = v_body.x();
        if (aero_settling_) {
            // In-reset settle run (work order 51): aero contributes exactly 0.
        } else if (aero_module_) {
            // Aero module (work order 51): the whole built-in aero is replaced; Fy acts.
            AeroState as;
            const Euler e = euler_from_quat(s.orientation);
            as.dz = s.position.z() - aero_ref_z_;
            as.pitch = e.pitch - aero_ref_pitch_;
            as.roll = e.roll - aero_ref_roll_;
            const DriverCmd aero_cmd{
                cmd.steer_angle_wheel, cmd.throttle, cmd.brake, cmd.gear, cmd.handbrake};
            const SubsystemContext actx{s, aero_cmd, 0.0};
            const AeroLoads al = aero_loads_from_forces(
                vp_, aero_module_->compute(actx, make_aero_input(vp_, v_body, as)), true);
            record_aero_obs(al, as, vx_fwd);
            F_total_world += R * al.force_body;
            tau_body += al.torque_body;
            if (aero_origin_dz_ != 0.0)
                tau_body += Vec3(0.0, 0.0, aero_origin_dz_).cross(al.force_body);
        } else if (!aero_uses_element_path(vp_)) {
            // Four-key path: drag at the whole-vehicle CG height (cg_height above
            // ground); the lift keys now also act on L5 (front axle x=0 / rear axle
            // x=-L at the ground). The penalty path's body origin is that CG (zero
            // arm); the strut / DAE body origin sits at h_s, so the drag gets the arm
            // (cg_height - h_s).
            const double F_aero = 0.5 * vp_.air_density * vp_.aero_drag_coeff *
                                  vp_.frontal_area * vx_fwd * std::abs(vx_fwd);
            F_total_world -= R * Vec3(F_aero, 0.0, 0.0);
            if (aero_origin_dz_ != 0.0)
                tau_body += Vec3(0.0, 0.0, aero_origin_dz_).cross(Vec3(-F_aero, 0.0, 0.0));
            if (vp_.aero_lift_front != 0.0 || vp_.aero_lift_rear != 0.0) {
                // The drag piece sits at the CG (zero arm), so torque_body is
                // the lift moment alone; take only the vertical force here.
                const AeroLoads al = compute_aero_loads(vp_, AeroState{vx_fwd});
                F_total_world += R * Vec3(0.0, 0.0, al.force_body.z());
                tau_body += al.torque_body;
            }
        } else {
            // Elements / drag height: each force at its own point (wrench about the CG).
            // Ride slopes read heave / pitch of the body origin relative to the static
            // reference of the in-reset settle run (work order 51).
            AeroState as;
            as.vx = vx_fwd;
            if (aero_slopes_) {
                const Euler e = euler_from_quat(s.orientation);
                as.dz = s.position.z() - aero_ref_z_;
                as.pitch = e.pitch - aero_ref_pitch_;
                as.roll = e.roll - aero_ref_roll_;
            }
            const AeroLoads al = compute_aero_loads(vp_, as);
            warn_negative_element_height(vp_, al, aero_h_warned_);
            record_aero_obs(al, as, vx_fwd);
            F_total_world += R * al.force_body;
            tau_body += al.torque_body;
            if (aero_origin_dz_ != 0.0)
                tau_body += Vec3(0.0, 0.0, aero_origin_dz_).cross(al.force_body);
        }

        double F_rr = 0.0;
        for (int wi = 0; wi < NUM_WHEELS; ++wi)
            F_rr += ts_.for_wheel(wi).rolling_resistance * Fz[wi];
        F_rr *= std::tanh(vx_fwd / 0.5);
        F_total_world -= R * Vec3(F_rr, 0.0, 0.0);

        std::array<double, NUM_WHEELS> Td{};
        std::array<double, NUM_WHEELS> Tb{};
        if (direct_l1_) {
            // CmdL1 per-wheel torques. The brake resists the wheel spin with the same
            // tanh(omega / 1 rad/s) direction as the default proportional brake.
            constexpr double kL1BrakeWidth = 1.0;  // [rad/s]
            for (int i = 0; i < NUM_WHEELS; ++i) {
                Td[i] = cmd_l1_.motor_torque[i];
                Tb[i] = -std::tanh(s.wheel_spin[i] / kL1BrakeWidth) * cmd_l1_.brake_torque[i];
            }
        } else {
            const auto dt_out = drivetrain_->apply(ctx);
            Td = dt_out.wheel_torque;
            const double effective_brake = driver_cmd.brake
                                           * (1.0 - std::clamp(dt_out.brake_absorbed, 0.0, 1.0));
            const DriverCmd cmd_residual{driver_cmd.handwheel_angle,
                                         driver_cmd.throttle, effective_brake,
                                         driver_cmd.gear, driver_cmd.handbrake};
            const SubsystemContext ctx_brake{s, cmd_residual, ctx.dt, ctx.Fz};
            Tb = brake_->wheel_torque(ctx_brake);
        }

        // Drive / brake torque reactions (work order 43). The spin equation below puts
        // Td + Tb on the wheel; the equal-opposite moment -(Td + Tb) about the spin axis
        // (body-y turned by the steer, as in the gyroscopic term) lands on the reaction
        // body. The chassis takes it directly (sprung, and any path without a corner
        // linkage); on the strut + corner-model path an unsprung reaction goes through
        // the knuckle: a travel-direction force on the wheel particle plus the matching
        // chassis force and couple (detail::split_knuckle_reaction). Td uses the spin
        // equation's ground gate, so each reaction pairs exactly with the applied torque.
        for (int i = 0; i < NUM_WHEELS; ++i) {
            const bool grounded = contacts[i].is_valid && contacts[i].penetration > 0.0
                                  && Fz[i] >= 1.0;
            const double T_drive = grounded ? Td[i] : 0.0;
            const int axle = (i == WHEEL_FL || i == WHEEL_FR) ? 0 : 1;
            const double delta = d_wheel[i] + toe_dae_[i];
            Vec3 s_hat(-delta, 1.0, 0.0);
            s_hat.normalize();
            double T_knuckle = 0.0;
            if (kKnuckleReactionRoute && strut && path_valid_[i] && theta_valid_[i])
                T_knuckle = (drive_unsprung_[axle] ? T_drive : 0.0)
                          + (brake_unsprung_[axle] ? Tb[i] : 0.0);
            tau_body -= ((T_drive + Tb[i]) - T_knuckle) * s_hat;
            if (T_knuckle != 0.0) {
                const Vec3 M_k = -T_knuckle * s_hat;               // moment on the knuckle
                const double M_pitch = M_k.y();
                tau_body += M_k - Vec3(0.0, M_pitch, 0.0);         // steer-tilted part: chassis
                const Vec3 r_wheel = R.transpose() * (s.unsprung_pos[i] - s.position);
                const detail::KnuckleReactionSplit sp = detail::split_knuckle_reaction(
                    M_pitch, theta_p_[i], path_tan_[i], r_wheel, r_body_[i]);
                const double m_u = std::max(1.0, vp_.unsprung_mass[i]);
                d_uvel[i] += (R * sp.force_on_wheel) / m_u;
                F_total_world += R * sp.force_on_body;
                tau_body += r_body_[i].cross(sp.force_on_body) + sp.couple_on_body;
            }
        }

        if (ext_load_active_) {
            F_total_world += R * ext_load_.force;
            tau_body += ext_load_.moment;
        }
        // Free-3D strut path: the body is purely the sprung mass (m_body = mass - sum
        // unsprung); each unsprung is its own inertial particle, so there is no mass split
        // and no frame-coupling shortcut — the body feels only the mount connection forces.
        // The whole vehicle (body + 4 unsprung) sums to the total mass, so flat-ground
        // handling still matches the planar L2/L3 models. Penalty path: m_body == mass.
        const Vec3 a_world = F_total_world / m_body;
        const Vec3 a_body = R.transpose() * a_world - omega.cross(v_body);
        // Reported ax/ay are the inertial acceleration in body axes, gravity excluded:
        // R^T a_world = d_v_body + omega x v_body. On flat ground this is the planar
        // L2/L3 Fx/m, Fy/m; it is not the body-velocity derivative alone (~0 in a
        // steady turn) and not the accelerometer specific force (which adds g R^T z,
        // i.e. -g sin(pitch) on ax and g sin(roll) cos(pitch) on ay).
        const Vec3 accel_in_body = R.transpose() * a_world;
        // Gyroscopic coupling of the spinning wheels (theory 20.3, work order 50). Each
        // wheel carries spin angular momentum H_i = I_wheel*omega_spin along its spin axis;
        // a body rotating at omega must supply omega x H, so the wheels exert the reaction
        // -omega x H on the body (yaw<->roll coupling at speed). wheel_gyro selects the
        // spin axis: legacy = steer + DAE toe tilt, full = legacy + DAE camber tilt,
        // off = no term. Applies on both the strut and penalty paths.
        if (gyro_mode_ != WheelGyro::Off) {
            std::array<double, NUM_WHEELS> delta_g {}, gamma_g {};
            for (int i = 0; i < NUM_WHEELS; ++i) {
                delta_g[i] = d_wheel[i] + toe_dae_[i];
                gamma_g[i] = gamma_dae_[i];
            }
            tau_body += detail::wheel_gyro_moment(gyro_mode_, omega, I_wheel_,
                                                  s.wheel_spin, delta_g, gamma_g);
        }
        // Rotor gyroscope (work order 52, theory 20): the motor / engine rotor spins at
        // the carrier speed times the ratio about a body-fixed axis, H_r = I_r G omega_c
        // e_axis, from the same storage as the reflected spin inertia I_r G^2. The body
        // takes -omega x H_r. Independent of wheel_gyro and of ground contact. rotor_axis
        // none leaves the arithmetic untouched.
        if (rotor_axis_ != Vec3::Zero()) {
            double H_mag = 0.0;
            if (vp_.powertrain.enabled) {
                // Drivetrain v2: engine inertia at the engine speed (information path).
                H_mag = vp_.powertrain.engine.inertia * drivetrain_->engine_rpm() *
                        (2.0 * 3.14159265358979323846 / 60.0);
            } else {
                const double I_r = vp_.engine_rotational_inertia > 0.0
                                       ? vp_.engine_rotational_inertia : 0.0;
                const double w_f = 0.5 * (s.wheel_spin[WHEEL_FL] + s.wheel_spin[WHEEL_FR]);
                const double w_r = 0.5 * (s.wheel_spin[WHEEL_RL] + s.wheel_spin[WHEEL_RR]);
                double w_c = w_r;
                if (vp_.drive_type == VehicleParams::Drive::FWD) w_c = w_f;
                else if (vp_.drive_type == VehicleParams::Drive::AWD) w_c = 0.5 * w_f + 0.5 * w_r;
                H_mag = I_r * vp_.final_drive_ratio * w_c;
            }
            tau_body -= omega.cross(H_mag * rotor_axis_);
        }
        const Vec3 Iw(
            vp_.inertia_diag.x() * omega.x(),
            vp_.inertia_diag.y() * omega.y(),
            vp_.inertia_diag.z() * omega.z());
        const Vec3 alpha_body = Vec3(
            I_body_inv_.x() * (tau_body.x() - omega.y() * Iw.z() + omega.z() * Iw.y()),
            I_body_inv_.y() * (tau_body.y() - omega.z() * Iw.x() + omega.x() * Iw.z()),
            I_body_inv_.z() * (tau_body.z() - omega.x() * Iw.y() + omega.y() * Iw.x()));

        Deriv d_out;
        d_out.dp_world = R * v_body;
        d_out.d_v_body = a_body;
        d_out.d_omega  = alpha_body;
        d_out.ax_body  = accel_in_body.x();
        d_out.ay_body  = accel_in_body.y();
        d_out.d_u_pos = d_upos;
        d_out.d_u_vel = d_uvel;

        const bool open_diff = vp_.differential == VehicleParams::Differential::Open;
        // Effective per-wheel reflected engine inertia: gear-dependent from the
        // drivetrain when provided (sentinel <0 -> legacy reflection). The
        // open-diff carrier inertia is the sum of the axle's pair, consistent
        // with the per-wheel divisor (legacy path == axle_reflected_shares).
        auto eff_wheel_I = [&](int i) {
            const double e = drivetrain_->wheel_engine_inertia(i);
            return (e < 0.0) ? wheel_engine_inertia_share(vp_, i) : e;
        };
        // Net wheel torque + per-wheel reflected inertia, gated by ground contact
        // (an airborne wheel gets no drive and no engine coupling — clutch/diff open).
        std::array<double, NUM_WHEELS> T_net{};
        std::array<double, NUM_WHEELS> I_eng_w{};
        for (int i = 0; i < NUM_WHEELS; ++i) {
            const bool grounded = contacts[i].is_valid && contacts[i].penetration > 0.0
                                  && Fz[i] >= 1.0;
            const double T_drive = grounded ? Td[i] : 0.0;
            // Strut / DAE path: the contact force acts at the wheel-centre height
            // (work order 47 scope extension); penalty and cg_height_ref=sprung keep Re.
            const double T_react = grounded
                ? fx_kin[i] * detail::wheel_reaction_arm(strut, sprung_ref_, Re_w_[i], Rwh,
                                                         contacts[i].penetration)
                : kWheelSpinDrag * s.wheel_spin[i];
            T_net[i]   = T_drive + Tb[i] - T_react;
            I_eng_w[i] = grounded ? eff_wheel_I(i) : 0.0;
        }
        obs_I_eng_ = I_eng_w;
        if (open_diff) {
            open_axle_spin_accel(d_out.domega[WHEEL_FL], d_out.domega[WHEEL_FR],
                                 T_net[WHEEL_FL], T_net[WHEEL_FR],
                                 I_wheel_[WHEEL_FL], I_wheel_[WHEEL_FR],
                                 I_eng_w[WHEEL_FL] + I_eng_w[WHEEL_FR]);
            open_axle_spin_accel(d_out.domega[WHEEL_RL], d_out.domega[WHEEL_RR],
                                 T_net[WHEEL_RL], T_net[WHEEL_RR],
                                 I_wheel_[WHEEL_RL], I_wheel_[WHEEL_RR],
                                 I_eng_w[WHEEL_RL] + I_eng_w[WHEEL_RR]);
        } else {
            for (int i = 0; i < NUM_WHEELS; ++i)
                d_out.domega[i] = T_net[i] / (I_wheel_[i] + I_eng_w[i]);
        }

        tire_F_   = F_body;
        tire_Fz_  = Fz;
        slip_ratio_ = kappa;
        slip_angle_ = alpha;
        mz_front_sum_ = mz_wheel[WHEEL_FL] + mz_wheel[WHEEL_FR];
        return d_out;
    }

    State apply(const State& s0, const Deriv& d, double h) const {
        State s = s0;
        s.position += d.dp_world * h;
        s.velocity += d.d_v_body * h;
        s.angular_velocity += d.d_omega * h;
        const Vec3 dw = s.angular_velocity * h;
        const double ang = dw.norm();
        if (ang > 1e-14) {
            const Quat dq(Eigen::AngleAxisd(ang, dw.normalized()));
            s.orientation = (s0.orientation * dq).normalized();
        }
        for (int i = 0; i < NUM_WHEELS; ++i)
            s.wheel_spin[i] = s0.wheel_spin[i] + d.domega[i] * h;
        // Wheel-centre world position: ALWAYS maintained (the contact provider samples the
        // surface there). Strut path: integrate the free-3D inertial particle and DERIVE the
        // strut-axis travel (susp_compression/velocity) for the L4 DAE / FMI / cosim contract
        // ("suspension travel is the real vertical wheel travel"). Penalty path: the wheel
        // rides rigidly with the body. Either way unsprung_pos is the true wheel centre, so
        // it never goes stale and needs no path-dependent guard elsewhere.
        const Mat3 Rn = s.orientation.toRotationMatrix();
        for (int i = 0; i < NUM_WHEELS; ++i) {
            const Vec3 mount   = s.position + Rn * r_body_[i];
            const Vec3 v_mount = Rn * (s.velocity + s.angular_velocity.cross(r_body_[i]));
            if (sp_.l5_spatial_suspension) {
                s.unsprung_pos[i] = s0.unsprung_pos[i] + d.d_u_pos[i] * h;
                s.unsprung_vel[i] = s0.unsprung_vel[i] + d.d_u_vel[i] * h;
                const Vec3 u_hat = Rn.col(2);
                s.susp_compression[i] = (s.unsprung_pos[i] - mount).dot(u_hat);
                s.susp_velocity[i]    = (s.unsprung_vel[i] - v_mount).dot(u_hat);
            } else {
                s.unsprung_pos[i] = mount;       // rigid wheel centre rides with the body
                s.unsprung_vel[i] = v_mount;
            }
        }
        return s;
    }

    // B2: advance each attached corner DAE with the prescribed strut travel (comp + rate)
    // and the last corner tire load, reading back per-wheel toe/camber (L/R sign flip).
    void update_corner_dae(const CmdL4& cmd, double dt) {
        if (!sp_.l5_spatial_suspension) return;
        if (!(mb_enabled_front_ || mb_enabled_rear_)) return;
        const DriverCmd dc{cmd.steer_angle_wheel, cmd.throttle, cmd.brake,
                           cmd.gear, cmd.handbrake};
        SubsystemContext ctx{state_, dc, 0.0};
        const SteeringOutput so = steering_->apply(ctx);
        const char* disable = std::getenv("VDSIM_DISABLE_L5_RACK_TRAVEL");
        const bool rack_disabled = disable && disable[0] == '1';
        const bool rack = steer_input_is_rack(vp_) && !rack_disabled;
        const double steer_rad = so.roadwheel_angle;
        const Mat3 R = state_.orientation.toRotationMatrix();
        // 52b plan B: front rack per road-wheel rad from the corner steering arm.
        const bool front_geo = front_geometry_steer();
        const double k_front = front_geo ? front_rack_ratio().k : vp_.rack_per_rad;
        if (front_geo && !rack) detail::warn_rack_per_rad_ignored_once(vp_.rack_per_rad);
        for (int i = 0; i < NUM_WHEELS; ++i) {
            const bool front = (i == WHEEL_FL || i == WHEEL_FR);
            const bool right = (i == WHEEL_FR || i == WHEEL_RR);
            mb::IHardJointDaeModel* dae = front ? mb_dae_front_.get() : mb_dae_rear_.get();
            if (!dae) continue;
            mb::PrescribedCornerMotion mot;
            mot.travel_z      = state_.susp_compression[i];
            mot.travel_z_dot  = state_.susp_velocity[i];
            // Work order 49a: prescribed travel acceleration (finite difference of the strut
            // travel rate over the outer step) so the corner DAE tracks the prescribed travel
            // without the constraint-stabilisation lag.
            if (dt > 0.0 && zdot_init_[i])
                mot.travel_z_ddot = (mot.travel_z_dot - zdot_prev_[i]) / dt;
            zdot_prev_[i] = mot.travel_z_dot;
            zdot_init_[i] = true;
            mot.steer_rack_dy = front
                ? (rack ? so.rack_travel : steer_rad * k_front)
                : 0.0;
            if (right) mot.steer_rack_dy = -mot.steer_rack_dy;
            mb::WheelLoad wl;
            wl.force_world = R * tire_F_[i];
            const mb::WheelPose wp = dae->step(mb_state_[i], mot, wl, dt);
            const double s = right ? -1.0 : 1.0;
            gamma_dae_[i] = s * wp.camber_rad;
            // 52b plan B: toe channel = ISO wheel yaw (-s * left-frame toe) on every
            // hardpoint corner; a front corner without a rack ratio keeps the old sign.
            toe_dae_[i]   = ((front && !front_geo) ? s : -s) * wp.toe_rad;
            rack_dy_[i]   = mot.steer_rack_dy;
            refresh_hardpoints(i, mot.steer_rack_dy);
            // Real linkage travel geometry at the current vertical travel: the wheel-centre
            // migration (vs static) and the path tangent, so the strut bushing follows the
            // hardpoint path instead of a straight line -> anti-dive/squat + roll-centre
            // migration emerge from geometry. y mirrored on the right side (kin yaml is left).
            const mb::CornerTravelMaps tm =
                dae->travel_maps(mot.travel_z, mot.steer_rack_dy, mb_state_[i].knuckle_aa);
            const Vec3 dwr = tm.w - w0_[i];
            path_off_[i] = Vec3(dwr.x(), s * dwr.y(), dwr.z());
            path_tan_[i] = Vec3(tm.w_dq.x(), s * tm.w_dq.y(), tm.w_dq.z());
            // Work order 49a: the tyre lateral force acts at the contact patch, so the
            // lateral slope that turns it into a vertical (jacking) reaction is the
            // contact-patch slope dy_cp/dz_v = dy_wc/dz_v - R dgamma/dz_v, R being the
            // radius the contact query reads. x and z stay those of the wheel-centre path.
            jack_radius_[i] = vp_.wheel_radius_nominal;
            path_tan_[i].y() = s * detail::contact_patch_lateral_slope(
                *dae, mot.travel_z, mot.steer_rack_dy, mb_state_[i].knuckle_aa, jack_radius_[i]);
            if (jack_probe_)   // 49a P10c diagnostic: observes, never feeds back
                probe_cp_slope_[i] = s * detail::contact_patch_lateral_slope(
                    *dae, mot.travel_z, mot.steer_rack_dy, mb_state_[i].knuckle_aa,
                    vp_.wheel_radius_nominal);
            path_valid_[i] = true;
            // Knuckle pitch rate for an unsprung torque reaction (pitch is unchanged by
            // the left/right mirror). Only evaluated when the axle needs it.
            const int axle = front ? 0 : 1;
            if (kKnuckleReactionRoute && (drive_unsprung_[axle] || brake_unsprung_[axle])) {
                const std::optional<double> tp = detail::knuckle_pitch_rate(
                    *dae, mot.travel_z, mot.steer_rack_dy, mb_state_[i].knuckle_aa);
                theta_valid_[i] = tp.has_value();
                theta_p_[i] = tp.value_or(0.0);
            } else {
                theta_valid_[i] = false;
            }
            // Coil spring: hold l(z_v), MR(z_v) and the travel they were sampled at (the
            // strut force is linearised in comp around this point within the substeps).
            if (tm.spring_len >= 0.0 && k_coil_[i] > 0.0) {
                spring_len_[i]   = tm.spring_len;
                motion_ratio_[i] = tm.motion_ratio;
                comp_held_[i]    = mot.travel_z;
                spring_valid_[i] = true;
            }
        }
    }

    void substep(const CmdL4& cmd, const ContactArray& contacts_in, double h) {
        const State s0 = state_;
        // Per-substep contact re-query (free-3D only): if a provider is attached, refresh
        // the contact (normal + penetration + the frozen rigid-hub reference) at this
        // substep's pose instead of holding the once-per-outer-step query. Shrinks the
        // frozen-contact O(dt) energy term on curved surfaces (loop / bank). Backward
        // compatible: null provider -> use the ContactArray the caller passed in.
        ContactArray local;
        const ContactArray* cptr = &contacts_in;
        if (provider_ && sp_.l5_spatial_suspension) {
            provider_->query(s0, vp_, local);
            cptr = &local;
            for (int i = 0; i < NUM_WHEELS; ++i)
                mount_query_[i] = s0.unsprung_pos[i];   // wheel particle the query sampled at
        }
        const ContactArray& contacts = *cptr;
        const bool lugre_on = [&]() {
            for (int wi = 0; wi < NUM_WHEELS; ++wi)
                if (ts_.for_wheel(wi).lugre.enabled) return true;
            return false;
        }();
        const double hz = 0.25 * h;
        if (sp_.integrator == SolverParams::Integrator::Euler) {
            const Deriv k = derivatives(s0, cmd, contacts);
            state_ = apply(s0, k, h);
            ax_prev_ = k.ax_body;
            ay_prev_ = k.ay_body;
            if (lugre_on) advance_bristle_(h);
            return;
        }
        const Deriv k1 = derivatives(s0, cmd, contacts);
        if (lugre_on) advance_bristle_(hz);
        const Deriv k2 = derivatives(apply(s0, k1, 0.5 * h), cmd, contacts);
        if (lugre_on) advance_bristle_(hz);
        const Deriv k3 = derivatives(apply(s0, k2, 0.5 * h), cmd, contacts);
        if (lugre_on) advance_bristle_(hz);
        const Deriv k4 = derivatives(apply(s0, k3, h), cmd, contacts);
        if (lugre_on) advance_bristle_(hz);
        Deriv k;
        k.dp_world = (k1.dp_world + 2*k2.dp_world + 2*k3.dp_world + k4.dp_world) / 6.0;
        k.d_v_body = (k1.d_v_body + 2*k2.d_v_body + 2*k3.d_v_body + k4.d_v_body) / 6.0;
        k.d_omega  = (k1.d_omega  + 2*k2.d_omega  + 2*k3.d_omega  + k4.d_omega) / 6.0;
        k.ax_body  = (k1.ax_body  + 2*k2.ax_body  + 2*k3.ax_body  + k4.ax_body) / 6.0;
        k.ay_body  = (k1.ay_body  + 2*k2.ay_body  + 2*k3.ay_body  + k4.ay_body) / 6.0;
        for (int i = 0; i < NUM_WHEELS; ++i) {
            k.domega[i] = (k1.domega[i] + 2*k2.domega[i] + 2*k3.domega[i] + k4.domega[i]) / 6.0;
            k.d_u_pos[i] = (k1.d_u_pos[i] + 2*k2.d_u_pos[i]
                          + 2*k3.d_u_pos[i] + k4.d_u_pos[i]) / 6.0;
            k.d_u_vel[i] = (k1.d_u_vel[i] + 2*k2.d_u_vel[i]
                          + 2*k3.d_u_vel[i] + k4.d_u_vel[i]) / 6.0;
        }
        state_ = apply(s0, k, h);
        ax_prev_ = k.ax_body;
        ay_prev_ = k.ay_body;
        advance_relaxation_(h);
    }

    // LuGre bristle z — per RK4 stage (tire-owned).
    void advance_bristle_(double dt) {
        for (int i = 0; i < NUM_WHEELS; ++i) {
            if (!ts_.for_wheel(i).lugre.enabled) continue;
            transient_[i] = wheel_tire_model(tire_, i)
                                .advance_bristle(ci_[i], transient_[i], dt);
        }
    }
    // Carcass/belt + relaxation-length lag — once per substep (tire-owned).
    void advance_relaxation_(double dt) {
        for (int i = 0; i < NUM_WHEELS; ++i)
            transient_[i] = wheel_tire_model(tire_, i)
                                .advance_relaxation(ci_[i], transient_[i], dt);
    }

    VehicleParams vp_;
    TireSetup     ts_;
    SolverParams  sp_;
    std::unique_ptr<ITireModel> inj_tire_;
    std::array<std::unique_ptr<ITireModel>, NUM_WHEELS> tire_ {};
    std::shared_ptr<IDrivetrain> drivetrain_;
    std::shared_ptr<IBrakeSystem> brake_;
    std::shared_ptr<ISteeringSystem> steering_;
    // 51c: user modules (guarded), kept across initialize / reset; null = built-in.
    std::shared_ptr<IDrivetrain> user_drivetrain_;
    std::shared_ptr<IBrakeSystem> user_brake_;
    std::shared_ptr<ISteeringSystem> user_steering_;
    std::array<Vec3, NUM_WHEELS> r_body_ {};
    double aero_origin_dz_ {0.0};   // cg_height - body origin height [m] (aero arm shift)
    // Work order 51: static aero reference (body-origin z [m], pitch / roll [rad]) set by
    // SimSession's in-reset settle run; reset() leaves it alone (snapshot restore keeps it).
    std::shared_ptr<IAeroModel> aero_module_;   // null = built-in aero
    bool   aero_slopes_ {false};     // some element has a non-zero ride slope
    bool   aero_settling_ {false};   // settle run in progress: aero off
    bool   aero_h_warned_ {false};   // element below ground warned (once per model)
    double aero_ref_z_ {0.0}, aero_ref_pitch_ {0.0}, aero_ref_roll_ {0.0};
    detail::AeroObs aero_obs_ {};   // B3b-L5i observation (diagnostic only)
    std::array<double, NUM_WHEELS> zdot_prev_ {};   // 49a ZDDOT: last travel rate
    std::array<bool, NUM_WHEELS> zdot_init_ {};
    bool sprung_ref_ {false};       // cg_height_ref = sprung: 0.8.1 strut behaviour (Re arm)
    std::array<double, NUM_WHEELS> I_wheel_ {};
    WheelGyro gyro_mode_ {WheelGyro::Legacy};   // VehicleParams::wheel_gyro
    Vec3 rotor_axis_ {Vec3::Zero()};             // VehicleParams::rotor_axis (zero = none)
    // Reflected engine / rotor spin inertia per wheel the last spin equation used
    // (read-only observation, work order 52 V5b2).
    std::array<double, NUM_WHEELS> obs_I_eng_ {};
    Vec3 I_body_inv_ {Vec3::Zero()};
    // Spatial strut (l5_spatial_suspension): per-corner sprung static load (preload so
    // comp=0 is the static ride position) and travel limits (bump / droop stops).
    std::array<double, NUM_WHEELS> F_preload_ {};
    std::array<double, NUM_WHEELS> comp_min_ {};   // droop limit [m] (spring topped out)
    std::array<double, NUM_WHEELS> comp_max_ {};   // bump limit [m]
    // Free-3D: rigid-hub world position the step-start contact query assumed (frozen
    // through the substeps so the tire penetration tracks the wheel particle vs the road).
    std::array<Vec3, NUM_WHEELS> mount_query_ {{Vec3::Zero(), Vec3::Zero(),
                                                Vec3::Zero(), Vec3::Zero()}};
    // Perpendicular link bushing rate (env-overridable for the hard-constraint sweep).
    double k_link_ {kLinkStiffness};
    // Optional contact provider for per-substep re-query (shrinks the once-per-step
    // frozen-contact O(dt) term). Non-owning; null -> use the frozen ContactArray passed in.
    IContactProvider* provider_ {nullptr};
    // 49a P10b diagnostic sink (empty = off) and the radius the contact-patch jacking slope
    // used per corner (NaN until that slope is in use).
    detail::JackingPairProbe jack_probe_ {};
    // 49a P10c diagnostic: contact-patch slope per corner at the last outer step, evaluated
    // only while a probe is installed (NaN otherwise).
    std::array<double, NUM_WHEELS> probe_cp_slope_ {{std::numeric_limits<double>::quiet_NaN(),
                                                     std::numeric_limits<double>::quiet_NaN(),
                                                     std::numeric_limits<double>::quiet_NaN(),
                                                     std::numeric_limits<double>::quiet_NaN()}};
    std::array<double, NUM_WHEELS> jack_radius_ {{std::numeric_limits<double>::quiet_NaN(),
                                                  std::numeric_limits<double>::quiet_NaN(),
                                                  std::numeric_limits<double>::quiet_NaN(),
                                                  std::numeric_limits<double>::quiet_NaN()}};
    // Per-corner L4 hard-joint corner DAE (B2): one model per axle (front/rear) shared by
    // its two corners, each with its own state, fed the corner strut travel. Produces the
    // per-wheel toe/camber applied to the tire. Inactive unless attached AND strut path on.
    mb::SuspensionTopology mb_topo_front_ {}, mb_topo_rear_ {};
    std::unique_ptr<mb::IHardJointDaeModel> mb_dae_front_, mb_dae_rear_;
    std::array<mb::HardJointCornerState, NUM_WHEELS> mb_state_ {};
    bool mb_enabled_front_ {false}, mb_enabled_rear_ {false};
    std::array<double, NUM_WHEELS> gamma_dae_ {};   // per-wheel camber [rad] from the DAE
    std::array<double, NUM_WHEELS> toe_dae_ {};     // per-wheel toe [rad] from the DAE
    // 48c output: rack input last fed to each corner (part-YAML frame), hardpoints in the
    // vehicle design frame, per-axle names / x offset / wheel-centre y gap.
    std::array<double, NUM_WHEELS> rack_dy_ {};
    ExternalBodyLoad ext_load_ {};
    bool ext_load_active_ {false};
    std::array<mb::CornerPoints, NUM_WHEELS> hp_ {};
    std::array<int, NUM_WHEELS> hp_count_ {};
    std::array<std::vector<std::string>, 2> hp_names_;
    std::array<std::string, 2> hp_excluded_;   // non-empty: axle points not exported
    std::array<double, 2> hp_dx_ {{0.0, 0.0}};
    std::array<double, 2> hp_dy_ {{0.0, 0.0}};
    // High-fidelity linkage geometry (when a corner DAE is attached): the real wheel-centre
    // travel path from the hardpoints, so anti-dive/squat and roll-centre migration emerge
    // from geometry instead of a straight body-up strut. w0_ = static path point (body, DAE
    // frame); path_off_ = wheel migration w(z_v)-w(0) in free_3d body axes (y flipped R);
    // path_tan_ = path tangent dw/dz_v (y flipped R). Held once per outer step. valid only
    // for corners whose axle DAE is attached (else the straight body-up strut is used).
    std::array<Vec3, NUM_WHEELS> w0_ {};
    std::array<Vec3, NUM_WHEELS> path_off_ {};
    std::array<Vec3, NUM_WHEELS> path_tan_ {{Vec3::UnitZ(), Vec3::UnitZ(),
                                             Vec3::UnitZ(), Vec3::UnitZ()}};
    std::array<bool, NUM_WHEELS> path_valid_ {{false, false, false, false}};
    // Knuckle pitch rate dtheta/dz_v [rad/m] at the held travel (unsprung reactions).
    std::array<double, NUM_WHEELS> theta_p_ {};
    std::array<bool, NUM_WHEELS> theta_valid_ {{false, false, false, false}};
    // Resolved L5 torque-reaction target per axle (0 front, 1 rear): true = knuckle.
    std::array<bool, 2> drive_unsprung_ {{false, false}};
    std::array<bool, 2> brake_unsprung_ {{true, true}};
    bool targets_checked_ {false};
    CmdL1 cmd_l1_ {};          // latched CmdL1 of the current step
    bool  direct_l1_ {false};  // this step is driven by CmdL1 torques
    // Coil-rate spring via the real eye-to-eye length l(z_v) and motion ratio MR=dl/dz_v
    // (from travel_maps): F_susp = k_coil*(l-l_free)*MR -> progressive + bump/rebound
    // asymmetric. k_coil and l_free are cached at attach so the STATIC load and rate match
    // the wheel-rate model (k_coil = ks/MR0^2), then the rate varies away from static.
    // spring_len_/motion_ratio_/comp_held_ are refreshed once per step; spring force is
    // linearised in comp within the step. Invalid -> wheel-rate fallback (F_preload+ks*comp).
    std::array<bool,   NUM_WHEELS> spring_valid_ {{false, false, false, false}};
    std::array<double, NUM_WHEELS> spring_len_ {};
    std::array<double, NUM_WHEELS> motion_ratio_ {};
    std::array<double, NUM_WHEELS> comp_held_ {};
    std::array<double, NUM_WHEELS> k_coil_ {};
    std::array<double, NUM_WHEELS> l_free_ {};
    std::array<double, NUM_WHEELS> mr0_ {{1.0, 1.0, 1.0, 1.0}};  // static motion ratio
    State state_;
    double ax_prev_ {0.0};
    double ay_prev_ {0.0};
    std::array<Vec3, NUM_WHEELS> tire_F_ {};
    std::array<double, NUM_WHEELS> tire_Fz_ {};
    std::array<double, NUM_WHEELS> slip_ratio_ {};
    std::array<double, NUM_WHEELS> slip_angle_ {};
    std::array<double, NUM_WHEELS> wheel_mu_ {};
    // Per-wheel tire transient + the contact kinematics the tire was last evaluated at,
    // feeding the per-stage (advance_bristle) / per-substep (advance_relaxation) calls.
    std::array<ITireModel::Transient, NUM_WHEELS> transient_ {};
    std::array<ITireModel::ContactInput, NUM_WHEELS> ci_ {};
    std::array<double, NUM_WHEELS> Re_w_ {{0.32, 0.32, 0.32, 0.32}};  // effective rolling radius
    double mz_front_sum_ {0.0};
};

}  // namespace

std::unique_ptr<IVehicleDynamics> create_stunt_dof() {
    return std::make_unique<Free3DDynamics>();
}

bool free_3d_attach_multibody(IVehicleDynamics& dyn,
                              bool front_axle,
                              const mb::SuspensionTopology& topo,
                              bool enable_dynamics) {
    auto* p = dynamic_cast<Free3DDynamics*>(&dyn);
    if (!p) return false;
    p->attach_mb_corner(front_axle, topo, enable_dynamics);
    return true;
}

bool free_3d_mb_dynamics_enabled(const IVehicleDynamics& dyn, int axle) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    if (!p) return false;
    return p->mb_enabled(axle);
}

bool free_3d_attach_contact_provider(IVehicleDynamics& dyn, IContactProvider* provider) {
    auto* p = dynamic_cast<Free3DDynamics*>(&dyn);
    if (!p) return false;
    p->set_contact_provider(provider);
    return true;
}

namespace detail {

bool free_3d_aero_needs_settle(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p != nullptr && p->aero_needs_settle();
}

void free_3d_set_aero_settling(IVehicleDynamics& dyn, bool on) {
    if (auto* p = dynamic_cast<Free3DDynamics*>(&dyn)) p->set_aero_settling(on);
}

void free_3d_set_aero_reference(IVehicleDynamics& dyn, double z, double pitch, double roll) {
    if (auto* p = dynamic_cast<Free3DDynamics*>(&dyn)) p->set_aero_reference(z, pitch, roll);
}

void free_3d_aero_obs_arm(IVehicleDynamics& dyn) {
    if (auto* p = dynamic_cast<Free3DDynamics*>(&dyn)) p->arm_aero_obs();
}

AeroObs free_3d_aero_obs(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p ? p->aero_obs() : AeroObs{};
}

bool free_3d_set_jacking_probe(IVehicleDynamics& dyn, JackingPairProbe probe) {
    auto* p = dynamic_cast<Free3DDynamics*>(&dyn);
    if (!p) return false;
    p->set_jacking_probe(std::move(probe));
    return true;
}
}  // namespace detail

std::array<double, NUM_WHEELS> free_3d_wheel_camber(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p ? p->wheel_camber() : std::array<double, NUM_WHEELS>{};
}

namespace detail {

std::array<double, NUM_WHEELS> free_3d_wheel_engine_inertia_obs(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    if (!p) throw std::invalid_argument("free_3d_wheel_engine_inertia_obs: not the L5 model");
    return p->engine_inertia_obs();
}

std::array<double, NUM_WHEELS> free_3d_wheel_inertia_obs(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    if (!p) throw std::invalid_argument("free_3d_wheel_inertia_obs: not the L5 model");
    return p->wheel_inertia_obs();
}

}  // namespace detail

std::array<double, NUM_WHEELS> free_3d_wheel_toe(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p ? p->wheel_toe() : std::array<double, NUM_WHEELS>{};
}

std::array<bool, NUM_WHEELS> free_3d_wheel_kin_valid(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p ? p->kin_valid() : std::array<bool, NUM_WHEELS>{};
}

std::array<WheelHardpoints, NUM_WHEELS> free_3d_wheel_hardpoints(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p ? p->wheel_hardpoints() : std::array<WheelHardpoints, NUM_WHEELS>{};
}

HardpointLayout free_3d_hardpoint_layout(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p ? p->hardpoint_layout() : HardpointLayout{};
}

std::array<double, NUM_WHEELS> free_3d_rack_dy(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p ? p->rack_dy() : std::array<double, NUM_WHEELS>{};
}

std::array<double, NUM_WHEELS> free_3d_strut_force(const IVehicleDynamics& dyn) {
    if (const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn)) return p->strut_force();
    std::array<double, NUM_WHEELS> f;
    f.fill(std::numeric_limits<double>::quiet_NaN());
    return f;
}

std::array<std::string, 4> free_3d_torque_reaction_targets(const IVehicleDynamics& dyn) {
    const auto* p = dynamic_cast<const Free3DDynamics*>(&dyn);
    return p ? p->reaction_targets() : std::array<std::string, 4>{};
}

}  // namespace vdsim
