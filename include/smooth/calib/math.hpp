#pragma once

#include <Eigen/Core>

namespace smooth::calib {

/**
 * @brief Compute size, mean, and population covariance of a point range.
 */
std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d>
covariance(const std::ranges::range auto & xs)
{
  std::size_t n      = 0u;
  Eigen::Vector3d mu = Eigen::Vector3d::Zero();
  Eigen::Matrix3d c  = Eigen::Matrix3d::Zero();
  for (const auto & x : xs) {
    ++n;
    const Eigen::Vector3d dx = x.reshaped() - mu;
    mu += (x.reshaped() - mu) / n;
    c += (x.reshaped() - mu) * dx.transpose();
  }

  return {n, mu, c / n};
}

/**
 * @brief Compute the derivatives of covariance w.r.t. a point.
 *
 * @param p point.
 * @param n number of points included in computation of covariance.
 * @param mu average among points.
 *
 * @return {dSigma/dpx, dSigma/dpy, dSigma/dpz} as three 3x3 matrices.
 */
inline std::array<Eigen::Matrix3d, 3>
dSigma_dp(const Eigen::Vector3d & p, std::size_t n, const Eigen::Vector3d & mu)
{
  const Eigen::Vector3d dp = (p - mu) / static_cast<double>(n);

  return {
    Eigen::Matrix3d{
      {2 * dp.x(), dp.y(), dp.z()},
      {dp.y(), 0, 0},
      {dp.z(), 0, 0},
    },
    Eigen::Matrix3d{
      {0, dp.x(), 0},
      {dp.x(), 2 * dp.y(), dp.z()},
      {0, dp.z(), 0},
    },
    Eigen::Matrix3d{
      {0, 0, dp.x()},
      {0, 0, dp.y()},
      {dp.x(), dp.y(), 2 * dp.z()},
    },
  };
}

}  // namespace smooth::calib
