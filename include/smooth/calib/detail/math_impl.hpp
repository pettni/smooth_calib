// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../math.hpp"

#include <Eigen/Eigenvalues>
#include <smooth/so3.hpp>

namespace smooth::calib {

template<std::size_t e>
auto fpow(auto x) -> decltype(x)
{
  const auto f_helper = [&x]<std::size_t... Idx>(std::index_sequence<Idx...>)->decltype(x)
  {
    return (decltype(x)(1) * ... * (static_cast<void>(Idx), x));
  };
  return f_helper(std::make_index_sequence<e>{});
};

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

  return {n, mu, n == 0 ? c : c / n};
}

std::pair<double, std::vector<Eigen::RowVector3d>> dlambda_dps(std::ranges::range auto && ps)
{
  const auto [n, mu, S] = covariance(ps);

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(S);
  const Eigen::Matrix3d dldS = saes.eigenvectors().col(0) * saes.eigenvectors().col(0).transpose();

  const auto dldp = [n = n, mu = mu, &dldS](const Eigen::Vector3d & p) -> Eigen::RowVector3d {
    return 2 * (p - mu).transpose() * dldS / static_cast<double>(n);
  };
  const auto dldps = ps | std::views::transform(dldp);

  return {saes.eigenvalues().x(), std::vector(std::ranges::begin(dldps), std::ranges::end(dldps))};
}

template<typename T>
Eigen::Matrix<T, 3, 6> dXp_dX(const SE3<T> & X, const Eigen::Vector3<T> & p)
{
  Eigen::Matrix<T, 3, 6> ret;
  ret.template leftCols<3>()  = X.so3().matrix();
  ret.template rightCols<3>() = -ret.template leftCols<3>() * SO3<T>::hat(p);
  return ret;
}

}  // namespace smooth::calib
