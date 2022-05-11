#pragma once

#include "../math.hpp"

namespace smooth::calib {

std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d>
covariance(std::ranges::range auto && ps)
{
  std::size_t n      = 0u;
  Eigen::Vector3d mu = Eigen::Vector3d::Zero();
  Eigen::Matrix3d c  = Eigen::Matrix3d::Zero();
  for (const auto & p : ps) {
    ++n;
    const Eigen::Vector3d dx = p.reshaped() - mu;
    mu += (p.reshaped() - mu) / n;
    c += (p.reshaped() - mu) * dx.transpose();
  }

  return {n, mu, c / n};
}

std::pair<double, std::vector<Eigen::RowVector3d>> lambda_min(std::ranges::range auto && ps)
{
  const auto n_mu_S = covariance(ps);
  const auto l_dldS = dlambda_dSigma(std::get<2>(n_mu_S));

  std::ranges::transform_view rout(ps, [&](const Eigen::Vector3d & p) -> Eigen::RowVector3d {
    const auto [dS_dpx, dS_dpy, dS_dpz] = dSigma_dp(p, std::get<0>(n_mu_S), std::get<1>(n_mu_S));
    return {
      std::get<1>(l_dldS).cwiseProduct(dS_dpx).sum(),
      std::get<1>(l_dldS).cwiseProduct(dS_dpy).sum(),
      std::get<1>(l_dldS).cwiseProduct(dS_dpz).sum(),
    };
  });

  return {std::get<0>(l_dldS), std::vector(std::ranges::begin(rout), std::ranges::end(rout))};
}

}  // namespace smooth::calib
