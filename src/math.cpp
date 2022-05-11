#include "smooth/calib/math.hpp"

namespace smooth::calib {

std::array<Eigen::Matrix3d, 3>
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

std::pair<double, Eigen::Matrix3d> dlambda_dSigma(const Eigen::Matrix3d & Sigma)
{
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(Sigma);
  const auto lambda       = solver.eigenvalues().x();
  const Eigen::Vector3d v = solver.eigenvectors().col(0);

  return {lambda, v * v.transpose()};
}

}  // namespace smooth::calib
