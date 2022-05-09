#pragma once

#include <smooth/polynomial/basis.hpp>

namespace smooth::calib {

static constexpr int kSplineDeg =  3;

static constexpr auto cum_basis_pre =
  polynomial_cumulative_basis<PolynomialBasis::Bspline, kSplineDeg, double>();

inline static const Eigen::Map<
  const Eigen::Matrix<double, kSplineDeg + 1, kSplineDeg + 1, Eigen::RowMajor>>
  cum_basis =
    Eigen::Map<const Eigen::Matrix<double, kSplineDeg + 1, kSplineDeg + 1, Eigen::RowMajor>>(
      cum_basis_pre[0].data());

};  // namespace smooth::calib
