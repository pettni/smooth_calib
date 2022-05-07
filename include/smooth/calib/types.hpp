#pragma once

#include <Eigen/Core>

namespace smooth::calib {

using VecX = Eigen::VectorXd;
using MatX = Eigen::MatrixXd;

static constexpr int kSplineDeg = 3;

}  // namespace smooth::calib
