// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <Eigen/Dense>
#include <smooth/polynomial/basis.hpp>

#include "smooth/calib/definitions.hpp"

namespace smooth::calib {

static constexpr auto Bt_pre = polynomial_cumulative_basis<PolynomialBasis::Bspline, kSplDeg, double>();

inline static const Eigen::Map<const Eigen::Matrix<double, kSplDeg + 1, kSplDeg + 1, Eigen::RowMajor>> Bt =
  Eigen::Map<const Eigen::Matrix<double, kSplDeg + 1, kSplDeg + 1, Eigen::RowMajor>>(Bt_pre[0].data());

}  // namespace smooth::calib
