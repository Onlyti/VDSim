// Five-link corner model (work order 52b). Internal to the core: read-only observation
// hooks for the 52b gates F1b (theta round trip) and D4 (driven-pose solve failures).
// Added in the judgment-line commit; calling them never changes the dynamics.
#pragma once

#include "vdsim/multibody.hpp"

namespace vdsim::detail {

/**
 * @brief Driving-angle round trip of the five-link corner model:
 *        theta_from_attach(lower_aft_attach_at(theta)).
 *
 * @param model five-link hard-joint DAE model (create_hard_joint_dae_model on a
 *              five_link part YAML).
 * @param theta driving angle [rad] about the lower_aft chassis axis.
 * @return the angle recovered from the lower_aft knuckle point [rad]; equals theta when
 *         the forward and inverse maps share one sign convention.
 * @throws std::invalid_argument when @p model is not the five-link model.
 */
double five_link_theta_roundtrip(const mb::IHardJointDaeModel& model, double theta);

/**
 * @brief Number of five-link driven-pose solves, process wide, whose link residual stayed
 *        above the acceptance limit after the retry (D4 information item).
 * @return the count since process start.
 */
long five_link_solve_failure_count();

}  // namespace vdsim::detail
