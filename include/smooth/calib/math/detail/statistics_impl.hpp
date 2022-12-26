// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <cassert>
#include <numeric>

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <smooth/detail/utils.hpp>

#include "../statistics.hpp"

namespace smooth::calib {

std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d> covariance(std::ranges::range auto && ps)
{
  return covariance(std::forward<decltype(ps)>(ps), std::ranges::empty_view<Eigen::Vector3d>{});
}

std::tuple<std::size_t, Eigen::Vector3d, Eigen::Matrix3d>
covariance(std::ranges::range auto && ps, std::ranges::range auto && ps_extra)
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

  for (const auto & p : ps_extra) {
    ++n;
    const Eigen::Vector3d dx = p.reshaped() - mu;
    mu += dx / n;
    c += (p.reshaped() - mu) * dx.transpose();
  }

  return {n, mu, n == 0 ? c : c / n};
}

std::pair<double, std::vector<Eigen::RowVector3d>> dlambda_dps(std::ranges::range auto && ps, const Eigen::Index i)
{
  return dlambda_dps(std::forward<decltype(ps)>(ps), std::ranges::empty_view<Eigen::Vector3d>{}, i);
}

std::pair<double, std::vector<Eigen::RowVector3d>>
dlambda_dps(std::ranges::range auto && ps, std::ranges::range auto && ps_extra, const Eigen::Index i)
{
  const auto [n, mu, S] = covariance(ps, ps_extra);

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(S);
  const Eigen::Matrix3d dldS = saes.eigenvectors().col(i) * saes.eigenvectors().col(i).transpose();

  auto dldp = [n = n, mu = mu, &dldS](const Eigen::Vector3d & p) -> Eigen::RowVector3d {
    return 2 * (p - mu).transpose() * dldS / static_cast<double>(n);
  };
  auto dldps = ps | std::views::transform(dldp);

  if constexpr (std::ranges::borrowed_range<decltype(dldps)>) {
    return {saes.eigenvalues()(i), std::vector(std::ranges::begin(dldps), std::ranges::end(dldps))};
  } else {
    std::vector<Eigen::RowVector3d> ret;
    for (auto && v : dldps) { ret.push_back(std::forward<decltype(v)>(v)); }
    return {saes.eigenvalues()(i), std::move(ret)};
  }
}

}  // namespace smooth::calib
