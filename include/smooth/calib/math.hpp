#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <ranges>

namespace smooth::calib {

/**
 * @brief Compute mean μ and covariance Σ for n 3D points ps.
 *
 * @return {n, μ, Σ}
 */
std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d> covariance(std::ranges::range auto && xs);

/**
 * @brief Calculate smallest eigenvalue λ of the covariance matrix for a set of points ps, and the
 * derivative λ/dp w.r.t. each point p in ps.
 *
 * @return {λ, {dλ/dp0, ..., dλ/dpk, ...}}
 *
 * @warning Unclear if accurate for degenerate eigenvalues.
 */
std::pair<double, std::vector<Eigen::RowVector3d>> dlambda_dps(std::ranges::range auto && ps);

}  // namespace smooth::calib

#include "detail/math_impl.hpp"
