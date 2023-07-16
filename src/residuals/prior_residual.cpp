// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/prior_residual.hpp"

#include <ranges>
#include <variant>

#include "smooth/calib/expr/utils.hpp"
#include "smooth/calib/residuals/detail/prior_residual_impl.hpp"

namespace smooth::calib {

// template class PriorResidual<Eigen::VectorXd>;
template class PriorResidual<Eigen::Vector2d>;
// template class PriorResidual<Eigen::Vector3d>;
// template class PriorResidual<Eigen::Vector4d>;
// template class PriorResidual<double>;

}  // namespace smooth::calib
