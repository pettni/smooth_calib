// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Math utilities.
 */

#pragma once

#include <Eigen/Core>
#include <Eigen/Sparse>

namespace smooth::calib {

/**
 * @brief Fast exponential function.
 *
 * Computes x^e via expansion x * x .. * x
 *
 * @tparam e integer exponent
 * @param x base
 * @return x^e
 */
template<std::size_t e>
auto fpow(auto x) -> decltype(x);

/**
 * @brief Column-wise norm of sparse matrix.
 */
Eigen::VectorXd colwise_norm(const Eigen::SparseMatrix<double> & M);

}  // namespace smooth::calib

#include "detail/utils_impl.hpp"
