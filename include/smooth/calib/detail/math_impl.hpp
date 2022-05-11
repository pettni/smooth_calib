#pragma once

#include "../math.hpp"

namespace smooth::calib {

std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d> covariance(std::ranges::range auto && ps)
{
  std::size_t n      = 0u;
  Eigen::Vector3d mu = Eigen::Vector3d::Zero();
  Eigen::Matrix3d c  = Eigen::Matrix3d::Zero();

  for (const auto & p : ps) {
    ++n;
    const Eigen::Vector3d dx = p.reshaped() - mu;
    mu += dx / n;
    c += (p.reshaped() - mu) * dx.transpose();
  }

  return {n, mu, c / n};
}

std::pair<double, std::vector<Eigen::RowVector3d>> dlambda_dps(std::ranges::range auto && ps)
{
  const auto [n, mu, S] = covariance(ps);

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(S);
  const auto lambda          = solver.eigenvalues().x();
  const Eigen::Vector3d v    = solver.eigenvectors().col(0);
  const Eigen::Matrix3d dldS = v * v.transpose();

  const auto dldp = [n = n, mu = mu, &dldS](const Eigen::Vector3d & p) -> Eigen::RowVector3d {
    const Eigen::Vector3d dp = (p - mu) / static_cast<double>(n);
    return {
      dldS.col(0).cwiseProduct(dp).sum() + dldS.row(0).transpose().cwiseProduct(dp).sum(),
      dldS.col(1).cwiseProduct(dp).sum() + dldS.row(1).transpose().cwiseProduct(dp).sum(),
      dldS.col(2).cwiseProduct(dp).sum() + dldS.row(2).transpose().cwiseProduct(dp).sum(),
    };
  };
  const auto dldps = ps | std::views::transform(dldp);

  return {lambda, std::vector(std::ranges::begin(dldps), std::ranges::end(dldps))};
}

}  // namespace smooth::calib
