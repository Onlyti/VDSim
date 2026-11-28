// Plan-B steer geometry (work order 52b + toe repair): the rack ratio of a hardpoint front
// corner comes from its own steering arm, so the road-wheel yaw the tyres use equals the
// knuckle rotation. Internal to the core.
#pragma once

#include "vdsim/params.hpp"

#include <spdlog/spdlog.h>

#include <atomic>
#include <cmath>

namespace vdsim::detail {

/// Rack probe half step [m] (central difference at travel 0).
constexpr double kRackProbeStep = 1e-4;
/// Smallest usable |d psi / d rack| [rad/m] (|k| <= 1 m/rad).
constexpr double kMinRackSensitivity = 1.0;

/// Rack ratio of a hardpoint front corner.
struct RackRatio {
    double k {0.0};           ///< rack per road-wheel rad [m/rad]; rack_per_rad when not derived
    double dpsi_drack {0.0};  ///< probed d psi / d rack of the left corner [rad/m], psi = ISO yaw
    bool derived {false};     ///< true: k from the geometry; false: legacy rack_per_rad front
};

/**
 * @brief Rack ratio from the left-frame toe of a corner at travel 0.
 * @param toe_at callable rack [m] -> left-frame toe [rad] at travel 0
 * @param fallback rack_per_rad kept when the ratio is not derivable [m/rad]
 * @return k = 1 / (d psi / d rack) with psi = -toe when the probe is finite and
 *         |d psi / d rack| >= kMinRackSensitivity, else the fallback with derived false
 */
template <typename F>
RackRatio derive_rack_ratio(F&& toe_at, double fallback) {
    const double tp = toe_at(+kRackProbeStep);
    const double tm = toe_at(-kRackProbeStep);
    RackRatio r;
    r.dpsi_drack = -(tp - tm) / (2.0 * kRackProbeStep);
    r.derived = std::isfinite(tp) && std::isfinite(tm) && std::isfinite(r.dpsi_drack)
                && std::abs(r.dpsi_drack) >= kMinRackSensitivity;
    r.k = r.derived ? 1.0 / r.dpsi_drack : fallback;
    return r;
}

/**
 * @brief Warn that an attached front geometry gives no rack ratio (caller: once per attach).
 * @param where model tag for the log line
 * @param dpsi_drack probed d psi / d rack [rad/m]
 */
inline void warn_rack_ratio_not_derivable(const char* where, double dpsi_drack) {
    spdlog::warn("[vdsim {}] front steer geometry: rack ratio not derivable (|d psi / d rack| = "
                 "{} rad/m, a finite value >= {} is needed); the front keeps the legacy rack "
                 "ratio key path", where, std::abs(dpsi_drack), kMinRackSensitivity);
}

/**
 * @brief Warn once per process that rack_per_rad is ignored on hardpoint front corners.
 * @param rack_per_rad configured value [m/rad]; the default gives no warning
 */
inline void warn_rack_per_rad_ignored_once(double rack_per_rad) {
    static const double kDefault = VehicleParams{}.rack_per_rad;
    static std::atomic<bool> said {false};
    if (rack_per_rad == kDefault || said.exchange(true)) return;
    spdlog::warn("[vdsim] rack_per_rad = {} is ignored on hardpoint front corners: their rack "
                 "ratio comes from the steering arm geometry", rack_per_rad);
}

}  // namespace vdsim::detail
