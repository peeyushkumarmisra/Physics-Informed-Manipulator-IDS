/**
 * @file types.hpp
 * What:  Fixed-size vectors for a 7-joint arm (no heap allocation), shared by the controller and
 *        the IDS.
 * Core:  Vec7, Mat7, Mask7
 * Shell: none
 */

#pragma once

#include <Eigen/Core>

#include "iiwa_control_law/params.hpp"

namespace iiwa_control_law {

constexpr int kDof = testbed::robot::dof;

using Vec7 = Eigen::Matrix<double, kDof, 1>;
using Mat7 = Eigen::Matrix<double, kDof, kDof>;
using Mask7 = Eigen::Matrix<bool, kDof, 1>;

}  // namespace iiwa_control_law
