// Work order 52b + toe repair (plan B): applied road-wheel steer == knuckle geometry.
//
// Gates fixed before the implementation (PO S0 fix mail 5c1b0727, 2026-11-28):
//   G1  L3, L4, L5 hardpoint front corners, standstill rack sweep (D11-1 procedure: fresh
//       settled reset per command, brake 1, 0.5 s, last tick, ackerman_percent 0):
//       |d_delta - d_psi_K| <= max(5e-4 rad, 0.01 |cmd|), with
//         d_delta = applied road-wheel angle (ISO yaw) minus its cmd-0 value of the same rig,
//         d_psi_K = knuckle rotation yaw from the cmd-0 pose (L5: Kabsch of the exported
//                   knuckle-carried hardpoints; L3/L4: rigid rotation of the independent
//                   static corner model at the travel and rack the axle DAE was given).
//   G2  same sweep, per wheel r1 = d_delta / cmd - 1:
//         |cmd| <= 0.1 -> |r1| <= 0.005, <= 0.2 -> 0.015, <= 0.3 -> 0.035.
//         |cmd| = 0.4 is recorded (printed) without a verdict.
//       L3/L4 run both front paths: the hard-joint axle DAE (fourteen_dof_attach_multibody)
//       and the attached kinematics built from the same YAML (attach_front_kinematics +
//       create_native_kinematics_from_yaml). The kinematics path exports no pose, so its
//       d_psi_K is the rotation-axis yaw of an independent kinematics object at the
//       observed travel and rack (S0 memo 6, L3/L4 substitute).
//   G3  L5 heave kick (D9b procedure: 10 m/s, steer 0, -0.25 m/s heave kick, 2 s): least
//       squares slope of the applied wheel heading change (slip inversion) on the Kabsch
//       knuckle yaw change in [0.95, 1.05] on every corner with >= 3 knuckle points.
//       Trailing-arm rear (one knuckle point) is printed only.
//   H4 guard (PO mail 62a14866, S1b): the attached front kinematics gives the rack ratio
//       k = 1 / (d psi / d rack) only when the probe (travel 0, rack +/- 1e-4 m, central
//       difference) is finite and |d psi / d rack| >= 1.0 rad/m (|k| <= 1 m/rad). Otherwise
//       the front keeps the legacy rack_per_rad path (rack = cmd * rack_per_rad, no mirror,
//       toe s * table toe, inner L2 steers d), the run stays finite and the core warns once
//       per attached kinematics object (log text 'rack ratio not derivable').
// Fixtures: 0 = dw_front_antidive_sample + ta_rear_sedan, 1 = dw_front_sports +
// 5link_rear_sports (the D9-D11 rigs).
#include "vdsim/control.hpp"
#include "vdsim/interfaces.hpp"
#include "vdsim/multibody.hpp"
#include "vdsim/params.hpp"
#include "vdsim/sim_session.hpp"
#include "vdsim/suspension.hpp"
#include "steer_obs_internal.hpp"

#include <Eigen/SVD>
#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <memory>
#include <string>
#include <vector>

#include <unistd.h>

using namespace vdsim;

namespace {

const std::string kSrc = VDSIM_SOURCE_DIR;
const std::string kKin = kSrc + "/configs/parts/susp_kinematics/kin/";
constexpr double kDt = 1e-3;
constexpr double kJudged[] = {0.05, -0.05, 0.1, -0.1, 0.2, -0.2, 0.3, -0.3};
constexpr double kInfo[] = {0.4, -0.4};

/** @brief Front/rear fixture YAML paths. @param fx 0 antidive+TA, 1 sports DW+5link */
std::array<std::string, 2> fixture_paths(int fx) {
    return {fx == 0 ? kSrc + "/tests/fixtures/dw_front_antidive_sample.yaml"
                    : kKin + "dw_front_sports.yaml",
            fx == 0 ? kKin + "ta_rear_sedan.yaml" : kKin + "5link_rear_sports.yaml"};
}

/** @brief D9-D11 rig vehicle (generic sedan, aero off, ackerman 0). */
VehicleParams rig_vehicle() {
    auto vp = VehicleParams::from_yaml(kSrc + "/configs/vehicles/generic_sedan.yaml");
    vp.aero_elements.clear();
    vp.aero_drag_coeff = 0.0;
    vp.aero_lift_front = 0.0;
    vp.aero_lift_rear = 0.0;
    vp.ackerman_percent = 0.0;
    return vp;
}

/** @brief Kabsch yaw of point set b relative to a (same order) [rad], ISO yaw. */
double kabsch_yaw(const std::vector<Vec3>& a, const std::vector<Vec3>& b) {
    Vec3 ca = Vec3::Zero(), cb = Vec3::Zero();
    for (size_t i = 0; i < a.size(); ++i) { ca += a[i]; cb += b[i]; }
    ca /= double(a.size());
    cb /= double(b.size());
    Mat3 H = Mat3::Zero();
    for (size_t i = 0; i < a.size(); ++i) H += (a[i] - ca) * (b[i] - cb).transpose();
    Eigen::JacobiSVD<Mat3> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3 D = Mat3::Identity();
    if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0) D(2, 2) = -1;
    const Mat3 R = svd.matrixV() * D * svd.matrixU().transpose();
    return std::atan2(R(1, 0), R(0, 0));
}

/** @brief G2 band on r1 for a judged command. @param cmd road-wheel command [rad] */
double g2_band(double cmd) {
    const double a = std::abs(cmd);
    return a <= 0.1 + 1e-12 ? 0.005 : a <= 0.2 + 1e-12 ? 0.015 : 0.035;
}

/** @brief G1 bound. @param cmd road-wheel command [rad] */
double g1_bound(double cmd) { return std::max(5e-4, 0.01 * std::abs(cmd)); }

/** @brief Wrap an angle to (-pi, pi]. */
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

/** @brief L5 strut + corner-model session with both axles attached. @param fx fixture */
std::unique_ptr<SimSession> l5_session(int fx, const VehicleParams& vp) {
    SolverParams sp;
    sp.max_substep_dt = 2e-4;
    sp.max_substeps = 64;
    sp.stunt_physics = true;
    sp.l5_spatial_suspension = true;
    SimConfig cfg;
    cfg.nominal_dt = kDt;
    auto tp = TireParams::from_yaml(kSrc + "/configs/parts/tire/generic_pacejka.yaml");
    auto s = std::make_unique<SimSession>(create_stunt_dof(), create_flat_ground(0, 1), vp,
                                          TireSetup(tp), sp, cfg);
    const auto p = fixture_paths(fx);
    EXPECT_TRUE(free_3d_attach_multibody(s->dynamics(), true,
                                         mb::SuspensionTopology::from_yaml(p[0]), true));
    EXPECT_TRUE(free_3d_attach_multibody(s->dynamics(), false,
                                         mb::SuspensionTopology::from_yaml(p[1]), true));
    return s;
}

/** @brief Knuckle-carried exported point indices per axle (D8 rule). */
std::array<std::vector<int>, 2> knuckle_points(const IVehicleDynamics& dyn) {
    const auto lay = free_3d_hardpoint_layout(dyn);
    std::array<std::vector<int>, 2> m;
    for (int a = 0; a < 2; ++a)
        for (size_t j = 0; j < lay.names[a].size(); ++j) {
            const auto& n = lay.names[a][j];
            if (n.find(".knuckle") != std::string::npos || n == "wheel.center")
                m[a].push_back(int(j));
        }
    return m;
}

/** @brief Points of one corner from an output. */
std::vector<Vec3> corner_points(const SimOutput& o, const std::array<std::vector<int>, 2>& m,
                                int i) {
    std::vector<Vec3> v;
    for (int j : m[i < 2 ? 0 : 1]) v.push_back(o.hardpoints[i].p[j]);
    return v;
}

/** @brief One L5 standstill command run: last-tick output. */
SimOutput l5_standstill(int fx, double cmd) {
    const VehicleParams vp = rig_vehicle();
    auto s = l5_session(fx, vp);
    State s0;
    s0.position.z() = vp.cg_height;
    s->reset_settled(s0);
    for (int k = 0; k < 500; ++k) {
        CmdL4 u;
        u.steer_angle_wheel = cmd;
        u.brake = 1.0;
        s->set_input(u);
        s->tick(kDt);
    }
    return s->output();
}

/** @brief Yaw of the rigid rotation from pose a to pose b [rad], left-frame solve. */
double rigid_yaw(const mb::WheelPose& a, const mb::WheelPose& b) {
    const Mat3 R = (b.orientation * a.orientation.inverse()).toRotationMatrix();
    return std::atan2(R(1, 0), R(0, 0));
}

struct L34Run {
    detail::FourteenDofSteerObs obs;
};

/** @brief One L3/L4 standstill command run (D11-1).
 *  @param level "L3" or "L4" @param fx fixture @param cmd road-wheel command [rad]
 *  @param hard_joint true: axle DAE attach, false: native kinematics attach */
L34Run l34_standstill(const std::string& level, int fx, double cmd, bool hard_joint) {
    const VehicleParams vp = rig_vehicle();
    const auto p = fixture_paths(fx);
    SolverParams sp;
    SimConfig cfg;
    cfg.nominal_dt = kDt;
    auto tp = TireParams::from_yaml(kSrc + "/configs/parts/tire/generic_pacejka.yaml");
    SimSession s(level == "L3" ? create_fourteen_dof() : create_fourteen_dof_kinematic(),
                 create_flat_ground(0, 1), vp, TireSetup(tp), sp, cfg);
    if (hard_joint) {
        EXPECT_TRUE(fourteen_dof_attach_multibody(s.dynamics(), true,
                                                  mb::SuspensionTopology::from_yaml(p[0]), true));
        EXPECT_TRUE(fourteen_dof_attach_multibody(s.dynamics(), false,
                                                  mb::SuspensionTopology::from_yaml(p[1]), true));
    } else {
        EXPECT_TRUE(attach_front_kinematics(s.dynamics(), create_native_kinematics_from_yaml(p[0])));
        EXPECT_TRUE(attach_rear_kinematics(s.dynamics(), create_native_kinematics_from_yaml(p[1])));
    }
    State s0;
    s0.position.z() = vp.cg_height;
    s.reset_settled(s0);
    for (int k = 0; k < 500; ++k) {
        CmdL4 u;
        u.steer_angle_wheel = cmd;
        u.brake = 1.0;
        s.set_input(u);
        s.tick(kDt);
    }
    return {detail::fourteen_dof_steer_obs(s.dynamics())};
}

/** @brief Front table without a usable rack ratio: toe = slope * rack (lookup CSV).
 *  @param path CSV path @param slope_toe_per_rack d toe / d rack [rad/m] */
void write_guard_table(const std::string& path, double slope_toe_per_rack) {
    std::ofstream f(path);
    f << "wheel_travel,steer_rack_dy,camber,toe,track_change,caster,valid\n";
    for (double t : {-0.05, 0.0, +0.05})
        for (double r : {-0.005, 0.0, +0.005}) {
            char b[160];
            std::snprintf(b, sizeof b, "%.17g,%.17g,0,%.17g,0,0,1\n", t, r, slope_toe_per_rack * r);
            f << b;
        }
}

/** @brief Kinematics that is finite only at rack 0 (non-finite probe, H4 case N). */
class RackZeroOnly final : public ISuspensionKinematics {
public:
    /** @brief Toe 0 at rack 0, NaN elsewhere. */
    Output compute(double, double rack) const noexcept override {
        Output o;
        o.toe = rack == 0.0 ? 0.0 : std::numeric_limits<double>::quiet_NaN();
        return o;
    }
};

/**
 * @brief Count default-logger occurrences of the guard warning text while fn runs.
 * @param fn work to observe
 * @return number of 'rack ratio not derivable' occurrences
 */
template <typename F>
int count_guard_warning(F&& fn) {
    std::ostringstream os;
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(os);
    auto logger = spdlog::default_logger();
    logger->sinks().push_back(sink);
    fn();
    logger->flush();
    logger->sinks().pop_back();
    const std::string s = os.str();
    const std::string key = "rack ratio not derivable";
    int n = 0;
    for (std::size_t q = s.find(key); q != std::string::npos; q = s.find(key, q + 1)) ++n;
    return n;
}

struct GuardRun {
    detail::FourteenDofSteerObs obs;
    State state;
    int warnings {0};
};

/** @brief L3/L4 standstill run with only a front kinematics attached (H4 guard).
 *  @param level "L3" or "L4" @param kin front kinematics @param cmd command [rad] */
GuardRun guard_standstill(const std::string& level, std::unique_ptr<ISuspensionKinematics> kin,
                          double cmd) {
    const VehicleParams vp = rig_vehicle();
    SolverParams sp;
    SimConfig cfg;
    cfg.nominal_dt = kDt;
    auto tp = TireParams::from_yaml(kSrc + "/configs/parts/tire/generic_pacejka.yaml");
    GuardRun g;
    g.warnings = count_guard_warning([&] {
        SimSession s(level == "L3" ? create_fourteen_dof() : create_fourteen_dof_kinematic(),
                     create_flat_ground(0, 1), vp, TireSetup(tp), sp, cfg);
        EXPECT_TRUE(attach_front_kinematics(s.dynamics(), std::move(kin)));
        State s0;
        s0.position.z() = vp.cg_height;
        s.reset_settled(s0);
        for (int k = 0; k < 500; ++k) {
            CmdL4 u;
            u.steer_angle_wheel = cmd;
            u.brake = 1.0;
            s.set_input(u);
            s.tick(kDt);
        }
        g.obs = detail::fourteen_dof_steer_obs(s.dynamics());
        g.state = s.output().state;
    });
    return g;
}

/** @brief True when the body state of a run is finite. */
bool state_finite(const State& x) {
    return x.position.allFinite() && x.velocity.allFinite() && x.angular_velocity.allFinite()
           && x.orientation.coeffs().allFinite();
}

}  // namespace

TEST(ToeGeometry52b, H4_KinematicsRackRatioGuardKeepsLegacy) {
    const VehicleParams vp = rig_vehicle();
    const std::string dir = std::filesystem::temp_directory_path().string();
    const std::string pid = std::to_string(::getpid());
    for (const std::string level : {"L3", "L4"}) {
        // Case Z (d toe / d rack = 0) and case S (0.1 rad/m, below the 1.0 rad/m threshold):
        // steered 0.05 rad, compared with the cmd-0 run of the same table.
        for (const double slope : {0.0, 0.1}) {
            const std::string tag = level + (slope == 0.0 ? " Z" : " S");
            SCOPED_TRACE(tag);
            const std::string csv = dir + "/vdsim_52b_h4_" + pid + "_" + level
                                    + (slope == 0.0 ? "_z" : "_s") + ".csv";
            write_guard_table(csv, slope);
            const GuardRun r0 = guard_standstill(level, create_lookup_kinematics(csv), 0.0);
            const double cmd = 0.05;
            const GuardRun r = guard_standstill(level, create_lookup_kinematics(csv), cmd);
            std::filesystem::remove(csv);
            ASSERT_TRUE(r.obs.valid);
            EXPECT_FALSE(r.obs.hard_joint);
            EXPECT_TRUE(state_finite(r0.state));
            EXPECT_TRUE(state_finite(r.state));
            EXPECT_EQ(r.obs.rack_left, cmd * vp.rack_per_rad) << "legacy rack = cmd * rack_per_rad";
            for (int i = 0; i < 2; ++i) {
                const double dd = r.obs.applied[i] - r0.obs.applied[i];
                std::printf("H4 %s wheel=%d cmd=%+.2f rack_left=%a d_applied=%a z=%a vx=%a "
                            "wz=%a warn=%d/%d\n", tag.c_str(), i, cmd, r.obs.rack_left, dd,
                            r.state.position.z(), r.state.velocity.x(), r.state.angular_velocity.z(),
                            r0.warnings, r.warnings);
                EXPECT_LE(std::abs(dd - cmd), 1e-3) << "legacy: inner L2 steers the command, wheel " << i;
            }
            EXPECT_EQ(r0.warnings, 1) << "one warning per attached kinematics";
            EXPECT_EQ(r.warnings, 1) << "one warning per attached kinematics";
        }
        // Case N: probe not finite (table finite only at rack 0), steer 0.
        {
            SCOPED_TRACE(level + " N");
            const GuardRun r = guard_standstill(level, std::make_unique<RackZeroOnly>(), 0.0);
            ASSERT_TRUE(r.obs.valid);
            EXPECT_TRUE(state_finite(r.state));
            EXPECT_EQ(r.obs.rack_left, 0.0);
            EXPECT_TRUE(std::isfinite(r.obs.applied[0]) && std::isfinite(r.obs.applied[1]));
            std::printf("H4 %s N z=%a vx=%a wz=%a warn=%d\n", level.c_str(),
                        r.state.position.z(), r.state.velocity.x(), r.state.angular_velocity.z(),
                        r.warnings);
            EXPECT_EQ(r.warnings, 1) << "one warning per attached kinematics";
        }
        // Control V: a usable table (|d toe / d rack| = 3.5 rad/m) warns 0 times.
        {
            SCOPED_TRACE(level + " V");
            const std::string csv = dir + "/vdsim_52b_h4_" + pid + "_" + level + "_v.csv";
            write_guard_table(csv, 3.5);
            const GuardRun r = guard_standstill(level, create_lookup_kinematics(csv), 0.05);
            std::filesystem::remove(csv);
            EXPECT_TRUE(state_finite(r.state));
            std::printf("H4 %s V warn=%d\n", level.c_str(), r.warnings);
            EXPECT_EQ(r.warnings, 0);
        }
    }
}

TEST(ToeGeometry52b, G1G2_L5StandstillRackSweep) {
    for (int fx = 0; fx < 2; ++fx) {
        SCOPED_TRACE(fx);
        const SimOutput o0 = l5_standstill(fx, 0.0);
        const auto layout_rig = l5_session(fx, rig_vehicle());
        const auto m = knuckle_points(layout_rig->dynamics());
        {   // H5 information (not judged): absolute applied yaw vs static solve at cmd 0
            const auto dae0 = mb::create_hard_joint_dae_model(
                mb::SuspensionTopology::from_yaml(fixture_paths(fx)[0]));
            for (int i = 0; i < 2; ++i) {
                const double sgn = i == 0 ? 1.0 : -1.0;
                const double psi0 = -sgn * dae0->pose_at_travel(o0.state.susp_compression[i],
                                                                0.0, Vec3::Zero()).toe_rad;
                std::printf("H5 L5 fx=%d wheel=%d delta0=%+.9e psi0=%+.9e abs_diff=%.3e info\n",
                            fx, i, o0.wheel_toe[i], psi0, std::abs(o0.wheel_toe[i] - psi0));
            }
        }
        for (const bool judged : {true, false}) {
            const double* cmds = judged ? kJudged : kInfo;
            const int n = judged ? 8 : 2;
            for (int c = 0; c < n; ++c) {
                const double cmd = cmds[c];
                const SimOutput o = l5_standstill(fx, cmd);
                for (int i = 0; i < 2; ++i) {
                    const double dd = o.wheel_toe[i] - o0.wheel_toe[i];
                    const double psi = kabsch_yaw(corner_points(o0, m, i), corner_points(o, m, i));
                    const double r1 = dd / cmd - 1.0;
                    std::printf("G1G2 L5 fx=%d wheel=%d cmd=%+.2f d_delta=%+.9e d_psi_K=%+.9e "
                                "g1=%.3e r1=%+.6f %s\n", fx, i, cmd, dd, psi,
                                std::abs(dd - psi), r1, judged ? "judged" : "info");
                    if (!judged) continue;
                    EXPECT_LE(std::abs(dd - psi), g1_bound(cmd)) << "G1 wheel " << i << " cmd " << cmd;
                    EXPECT_LE(std::abs(r1), g2_band(cmd)) << "G2 wheel " << i << " cmd " << cmd;
                }
            }
        }
    }
}

TEST(ToeGeometry52b, G1G2_L3L4StandstillRackSweep) {
    for (const bool hard_joint : {true, false}) {
        for (const std::string level : {"L3", "L4"}) {
            for (int fx = 0; fx < 2; ++fx) {
                const std::string tag = std::string(hard_joint ? "dae" : "kin") + " " + level
                                        + " fx" + std::to_string(fx);
                SCOPED_TRACE(tag);
                const std::string front = fixture_paths(fx)[0];
                const auto dae = mb::create_hard_joint_dae_model(mb::SuspensionTopology::from_yaml(front));
                const auto kin = create_native_kinematics_from_yaml(front);
                // Knuckle yaw [rad, ISO] of corner i (0 FL, 1 FR) at the observed travel and
                // rack; the right corner is the left-frame solve with the mirrored rack.
                auto yaw_pair = [&](const L34Run& a, const L34Run& b, int i) {
                    const double sgn = i == 0 ? 1.0 : -1.0;
                    if (hard_joint) {
                        const mb::WheelPose pa = dae->pose_at_travel(a.obs.travel[i],
                                                                     sgn * a.obs.rack_left, Vec3::Zero());
                        const mb::WheelPose pb = dae->pose_at_travel(b.obs.travel[i],
                                                                     sgn * b.obs.rack_left, Vec3::Zero());
                        return sgn * rigid_yaw(pa, pb);
                    }
                    const double ta = kin->compute(a.obs.travel[i], sgn * a.obs.rack_left).toe;
                    const double tb = kin->compute(b.obs.travel[i], sgn * b.obs.rack_left).toe;
                    return -sgn * (tb - ta);
                };
                const L34Run r0 = l34_standstill(level, fx, 0.0, hard_joint);
                ASSERT_TRUE(r0.obs.valid);
                ASSERT_EQ(r0.obs.hard_joint, hard_joint);
                for (int i = 0; i < 2; ++i) {   // H5 information (not judged)
                    const double sgn = i == 0 ? 1.0 : -1.0;
                    const double psi0 = hard_joint
                        ? -sgn * dae->pose_at_travel(r0.obs.travel[i], 0.0, Vec3::Zero()).toe_rad
                        : -sgn * kin->compute(r0.obs.travel[i], 0.0).toe;
                    std::printf("H5 %s wheel=%d delta0=%+.9e psi0=%+.9e abs_diff=%.3e info\n",
                                tag.c_str(), i, r0.obs.applied[i], psi0,
                                std::abs(r0.obs.applied[i] - psi0));
                }
                for (const bool judged : {true, false}) {
                    const double* cmds = judged ? kJudged : kInfo;
                    const int n = judged ? 8 : 2;
                    for (int c = 0; c < n; ++c) {
                        const double cmd = cmds[c];
                        const L34Run r = l34_standstill(level, fx, cmd, hard_joint);
                        ASSERT_TRUE(r.obs.valid);
                        for (int i = 0; i < 2; ++i) {
                            const double psi = yaw_pair(r0, r, i);
                            const double dd = r.obs.applied[i] - r0.obs.applied[i];
                            const double r1 = dd / cmd - 1.0;
                            std::printf("G1G2 %s wheel=%d cmd=%+.2f rack_left=%+.6f d_delta=%+.9e "
                                        "d_psi_K=%+.9e g1=%.3e r1=%+.6f %s\n", tag.c_str(), i, cmd,
                                        r.obs.rack_left, dd, psi, std::abs(dd - psi), r1,
                                        judged ? "judged" : "info");
                            if (!judged) continue;
                            EXPECT_LE(std::abs(dd - psi), g1_bound(cmd)) << "G1 wheel " << i << " cmd " << cmd;
                            EXPECT_LE(std::abs(r1), g2_band(cmd)) << "G2 wheel " << i << " cmd " << cmd;
                        }
                    }
                }
            }
        }
    }
}

TEST(ToeGeometry52b, G3_L5HeaveBumpToeFollowsKnuckle) {
    for (int fx = 0; fx < 2; ++fx) {
        SCOPED_TRACE(fx);
        const VehicleParams vp = rig_vehicle();
        auto s = l5_session(fx, vp);
        constexpr double kV = 10.0, kT = 2.0, kT0 = 0.05;
        State s0;
        s0.position.z() = vp.cg_height;
        s0.velocity.x() = kV;
        const double w = kV / vp.wheel_radius_nominal;
        s0.wheel_spin = {{w, w, w, w}};
        s->reset_settled(s0);
        for (int k = 0; k < 1000; ++k) {
            CmdL4 u;
            u.throttle = 0.05;
            s->set_input(u);
            s->tick(kDt);
        }
        const auto m = knuckle_points(s->dynamics());
        const SimOutput o0 = s->output();
        auto applied = [](const SimOutput& o, int i) {
            const Mat3 Rm = o.state.orientation.toRotationMatrix();
            const double psi = std::atan2(Rm(1, 0), Rm(0, 0));
            const Vec3& vu = o.state.unsprung_vel[i];
            return wrap(std::atan2(vu.y(), vu.x()) - o.slip_angle[i] - psi);
        };
        std::array<double, NUM_WHEELS> app0 {}, sxy {}, sxx {};
        for (int i = 0; i < NUM_WHEELS; ++i) app0[i] = applied(o0, i);
        State kick = o0.state;
        kick.velocity.z() -= 0.25;
        s->reset(kick);
        for (int k = 0; k < int(kT / kDt); ++k) {
            CmdL4 u;
            u.throttle = 0.05;
            s->set_input(u);
            s->tick(kDt);
            if (k * kDt < kT0) continue;
            const SimOutput o = s->output();
            for (int i = 0; i < NUM_WHEELS; ++i) {
                const auto ref = corner_points(o0, m, i);
                if (ref.size() < 3) continue;
                const double g = kabsch_yaw(ref, corner_points(o, m, i));
                const double y = applied(o, i) - app0[i];
                sxy[i] += y * g;
                sxx[i] += g * g;
            }
        }
        for (int i = 0; i < NUM_WHEELS; ++i) {
            const bool kabsch = corner_points(o0, m, i).size() >= 3;
            const double ratio = kabsch ? sxy[i] / sxx[i] : std::nan("");
            std::printf("G3 fx=%d wheel=%d ratio=%+.6f %s\n", fx, i, ratio,
                        kabsch ? "judged" : "info (one knuckle point)");
            if (!kabsch) continue;
            EXPECT_GE(ratio, 0.95) << "G3 wheel " << i;
            EXPECT_LE(ratio, 1.05) << "G3 wheel " << i;
        }
    }
}
