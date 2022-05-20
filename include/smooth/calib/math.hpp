// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Math utilities.
 */

#pragma once

#include <Eigen/Core>
#include <Eigen/Sparse>
#include <smooth/se3.hpp>

#include <ranges>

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

/**
 * @brief Compute mean μ and covariance Σ of 3D points.
 *
 * @param ps range of n Vector3d-like points.
 * @return {n, μ, Σ}
 *
 * Usage:
 * @code
 * Eigen::MatrixXd M = Eigen::MatrixXd::Random(100, 3);
 * const auto [n, mu, Sigma] = covariance(M.rowwise());
 *
 * std::vector<Eigen::Vector3d> ps;
 * const auto [mu, Sigma] = covariance(ps);
 * @endcode
 */
std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d> covariance(std::ranges::range auto && ps);

/**
 * @brief Calculate smallest eigenvalue λ = λ_min(Σ) of the covariance matrix Σ for a set of points
 * \p ps, and the derivative dλ/dp w.r.t. each point p in \p ps.
 *
 * @param ps range of Vector3d-like points.
 * @return {λ, {dλ/dp0, ..., dλ/dpk, ...}}
 *
 * @warning Unclear if accurate for covariance matrices with repeated eigenvalues.
 *
 * Usage:
 * @code
 * Eigen::MatrixXd M = Eigen::MatrixXd::Random(100, 3);
 * const auto [l, dldps] = dlambda_dps(M.rowwise());
 * @endcode
 */
std::pair<double, std::vector<Eigen::RowVector3d>> dlambda_dps(std::ranges::range auto && ps);

/**
 * @brief Derivative of X*p w.r.t. X
 */
template<typename T>
Eigen::Matrix<T, 3, 6> dXp_dX(const SE3<T> & X, const Eigen::Vector3<T> & p);

}  // namespace smooth::calib

#include "detail/math_impl.hpp"
