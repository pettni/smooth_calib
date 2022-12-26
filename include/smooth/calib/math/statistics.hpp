// Copyright (C) 2022 Petter Nilsson. MIT License.

/**
 * @file
 * @brief Math utilities.
 */

#pragma once

#include <ranges>

#include <Eigen/Core>

namespace smooth::calib {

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

/// @brief As above, taking two ranges. Convenience method since there's no std::views::concat
std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d>
covariance(std::ranges::range auto && ps, std::ranges::range auto && ps_extra);

/**
 * @brief Calculate i:th eigenvalue λ = λ_i(Σ) of the covariance matrix Σ for a set of points
 * \p ps, and the derivative dλ/dp w.r.t. each point p in \p ps.
 *
 * @param ps range of Vector3d-like points.
 * @param i target i:th smallest eigenvalue (i=0 targets smallest eigenvalue).
 *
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
 * @brief As above, but only calculate derivatives w.r.t. ps.
 */
std::pair<double, std::vector<Eigen::RowVector3d>>
dlambda_dps(std::ranges::range auto && ps, std::ranges::range auto && ps_extra, const Eigen::Index i = 0);

}  // namespace smooth::calib

#include "detail/statistics_impl.hpp"
