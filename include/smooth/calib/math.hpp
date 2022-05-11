#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <ranges>

namespace smooth::calib {

/**
 * @brief Compute mean and covariance for n 3D points ps.
 *
 * @return {n, mu, Σ}
 */
std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d> covariance(std::ranges::range auto && xs);

/**
 * @brief Compute the derivatives of covariance Σ w.r.t. a point.
 *
 * @param p point.
 * @param n number of points included in computation of covariance.
 * @param mu average among points.
 *
 * @return three 3x3 matrices {dΣ/dpx, dΣ/dpy, dΣ/dpz}
 */
std::array<Eigen::Matrix3d, 3>
dSigma_dp(const Eigen::Vector3d & p, std::size_t n, const Eigen::Vector3d & mu);

/**
 * @brief Derivative of smallest eigenvalue λ of symmetric matrix Σ w.r.t. its coefficients.
 *
 * @param Sigma input matrix
 *
 * @return {λ, dλ/dΣ}
 *
 * @warning Sigma must be symmetric
 * @warning Only correct when Σ has distinct eigenvalues. For degenerate cases the eigenvalues
 * may not be differentiable.
 */
std::pair<double, Eigen::Matrix3d> dlambda_dSigma(const Eigen::Matrix3d & Sigma);

/**
 * @brief Calculate smallest eigenvalue λl of the covariance matrix for a set of points, and the
 * derivative of λl w.r.t. each point.
 *
 * @return {λ, {dλ/dp0, ..., dλ/dpn}}
 */
std::pair<double, std::vector<Eigen::RowVector3d>> lambda_min(std::ranges::range auto && ps);

}  // namespace smooth::calib

#include "detail/math_impl.hpp"
