/**
 * @file
 * @brief Type definitions.
 */

#pragma once

#include <Eigen/Core>

namespace smooth::calib {

/// @brief Vector
using VecX = Eigen::VectorXd;
/// @brief Matrix
using MatX = Eigen::MatrixXd;
/// @brief Spline degree
static constexpr int kSplineDeg = 3;

}  // namespace smooth::calib
