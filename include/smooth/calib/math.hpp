// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Math utilities.
 */

#pragma once

#include <ranges>
#include <span>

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
 * @brief Calculate i:th eigenvalue λ = λ_i(Σ) of the covariance matrix Σ for a set of points
 * \p ps, and the derivative dλ/dp w.r.t. each point p in \p ps.
 *
 * @param ps range of Vector3d-like points.
 * @param i target i:th smallest eigenvalue (i=0 targets smallest eigenvalue).
 * @return {λ, {dλ/dp0, ..., dλ/dpk, ...}}.
 *
 * @warning Unclear if accurate for covariance matrices with repeated eigenvalues.
 *
 * Usage:
 * @code
 * Eigen::MatrixXd M = Eigen::MatrixXd::Random(100, 3);
 * const auto [l, dldps] = dlambda_dps(M.rowwise());
 * @endcode
 */
std::pair<double, std::vector<Eigen::RowVector3d>> dlambda_dps(std::ranges::range auto && ps, const Eigen::Index i = 0);

/**
 * @brief Find rotation that aligns point pairs.
 *
 * Calculates the rotation matrix R that minimizes
 * \f[
 *  \sum_i \left\| w_i (R x_i - y_i) \right\|^2.
 * \f]
 *
 * The rotation is s.t. \f[ y_i \approx R x_i \f].
 *
 * @param xs Eigen-like points in d dimensions.
 * @param ys Eigen-like points in d dimensions, same length as xs.
 * @param ws weigts.
 *
 * @return rotation matrix R
 */
auto rotation_align_points(
  std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys, std::ranges::range auto && ws);

/**
 * @brief As rotation_align_points() but with unit weights.
 */
auto rotation_align_points(std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys);

/**
 * @brief Find pose that aligns point pairs.
 *
 * Calculates the pose (R, t) that minimizes
 * \f[
 *  \sum_i \left\| w_i (R x_i + t - y_i) \right\|^2.
 * \f]
 *
 * The pose is s.t. \f[ y_i \approx R x_i + t \f].
 *
 * @param xs Eigen-like points in d dimensions.
 * @param ys Eigen-like points in d dimensions, same length as xs.
 * @param ws weigts.
 *
 * @return {R, t}
 */
auto pose_align_points(
  std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys, std::ranges::range auto && ws);

/**
 * @brief As pose_align_points() but with unit weights.
 */
auto pose_align_points(std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys);

}  // namespace smooth::calib

#include "detail/math_impl.hpp"
