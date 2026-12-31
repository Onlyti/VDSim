// Read-only steer observation of the L2 model and of the L3 / L4 hard-joint front axle
// (work order 52b + toe repair, gates G1 / G2). Internal to the core and its tests: the
// hooks copy values the dynamics already computed; nothing reads them back.
#pragma once

#include "vdsim/interfaces.hpp"

#include <array>

namespace vdsim::detail {

/// Last L3 / L4 front steer observation (hard-joint axle DAE or attached kinematics).
struct FourteenDofSteerObs {
    bool valid {false};                          ///< a front axle DAE or front kinematics was evaluated
    bool hard_joint {false};                     ///< true: hard-joint axle DAE, false: attached kinematics
    double rack_left {0.0};                      ///< left-frame rack displacement given to the front corner [m]
    std::array<double, 2> travel {};             ///< travel given to the FL / FR corner evaluation [m]
    std::array<double, NUM_WHEELS> applied {};   ///< road-wheel angle the inner L2 tyres use [rad, ISO yaw]
};

/**
 * @brief Road-wheel angle per wheel the L2 tyre loop used in its last derivative.
 * @param dyn L2 model (zeros on any other model)
 * @return steer + toe per wheel [rad, ISO yaw, + = nose left]
 */
std::array<double, NUM_WHEELS> seven_dof_wheel_angle_obs(const IVehicleDynamics& dyn);

/**
 * @brief Last L3 / L4 front hard-joint axle steer observation.
 * @param dyn L3 / L4 model (valid false on any other model or without a front axle DAE)
 * @return rack, travel and applied road-wheel angles of the last step
 */
FourteenDofSteerObs fourteen_dof_steer_obs(const IVehicleDynamics& dyn);

}  // namespace vdsim::detail
