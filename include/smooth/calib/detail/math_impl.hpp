// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <cassert>
#include <numeric>

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <smooth/detail/utils.hpp>

#include "../math.hpp"

namespace smooth::calib {

template<std::size_t e>
auto fpow(auto x) -> decltype(x)
{
  const auto f_helper = [&x]<std::size_t... Idx>(std::index_sequence<Idx...>)->decltype(x)
  {
    return (decltype(x)(1) * ... * (static_cast<void>(Idx), x));
  };
  return f_helper(std::make_index_sequence<e>{});
}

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

std::pair<double, std::vector<Eigen::RowVector3d>>
dlambda_dps(std::ranges::range auto && ps, const Eigen::Index i)
{
  const auto [n, mu, S] = covariance(ps);

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(S);
  const Eigen::Matrix3d dldS = saes.eigenvectors().col(i) * saes.eigenvectors().col(i).transpose();

  const auto dldp = [n = n, mu = mu, &dldS](const Eigen::Vector3d & p) -> Eigen::RowVector3d {
    return 2 * (p - mu).transpose() * dldS / static_cast<double>(n);
  };
  const auto dldps = ps | std::views::transform(dldp);

  return {saes.eigenvalues()(i), std::vector(std::ranges::begin(dldps), std::ranges::end(dldps))};
}

auto rotation_align_points(
  std::ranges::sized_range auto && xs,
  std::ranges::sized_range auto && ys,
  std::ranges::range auto && ws)
{
  using Scalar = std::common_type_t<
    typename std::ranges::range_value_t<decltype(xs)>::Scalar,
    typename std::ranges::range_value_t<decltype(xs)>::Scalar>;
  constexpr auto Dx = std::ranges::range_value_t<decltype(xs)>::SizeAtCompileTime;
  constexpr auto Dy = std::ranges::range_value_t<decltype(ys)>::SizeAtCompileTime;

  Eigen::Matrix<Scalar, Dx, Dy> S;
  for (const auto & [i, x, y, w] : utils::zip(std::views::iota(0u), xs, ys, ws)) {
    if (i == 0u) { S.setZero(x.size(), y.size()); }
    S.noalias() += w * x * y.transpose();
  }

  const Eigen::JacobiSVD svd(S, Eigen::ComputeFullU | Eigen::ComputeFullV);

  Eigen::Vector<Scalar, std::min(Dx, Dy)> middle(std::min(S.rows(), S.cols()));
  middle.segment(0, middle.size() - 1).setOnes();
  middle(middle.size() - 1) = (svd.matrixV() * svd.matrixU().transpose()).determinant();

  Eigen::Matrix<Scalar, Dy, Dx> R = svd.matrixV() * middle.asDiagonal() * svd.matrixU().transpose();
  return R;
}

auto rotation_align_points(std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys)
{
  constexpr auto ws = std::views::iota(0) | std::views::transform([](auto) { return 1.; });
  return rotation_align_points(std::forward<decltype(xs)>(xs), std::forward<decltype(ys)>(ys), ws);
}

auto pose_align_points(
  std::ranges::sized_range auto && xs,
  std::ranges::sized_range auto && ys,
  std::ranges::range auto && ws)
{
  using Scalar = std::common_type_t<
    typename std::ranges::range_value_t<decltype(xs)>::Scalar,
    typename std::ranges::range_value_t<decltype(xs)>::Scalar>;
  constexpr auto Dx = std::decay_t<std::ranges::range_value_t<decltype(xs)>>::SizeAtCompileTime;
  constexpr auto Dy = std::decay_t<std::ranges::range_value_t<decltype(ys)>>::SizeAtCompileTime;

  // compute w-weighted averages of xs and ys
  Eigen::Vector<Scalar, Dx> mu_x;
  Eigen::Vector<Scalar, Dy> mu_y;
  Scalar wsum = 0;
  for (const auto & [i, x, y, w] : utils::zip(std::views::iota(0u), xs, ys, ws)) {
    if (i == 0u) {
      mu_x.setZero(x.size());
      mu_y.setZero(y.size());
    }
    wsum += w;
    const Scalar lambda1 = wsum > 0 ? 1. - w / wsum : 1.;
    const Scalar lambda2 = wsum > 0 ? w / wsum : 0.;
    mu_x.noalias()       = lambda1 * mu_x + lambda2 * x;
    mu_y.noalias()       = lambda1 * mu_y + lambda2 * y;
  }

  auto xs_centered = xs | std::views::transform([&mu_x](const auto & x) { return x - mu_x; });
  auto ys_centered = ys | std::views::transform([&mu_y](const auto & y) { return y - mu_y; });

  Eigen::Matrix<Scalar, Dy, Dx> R = rotation_align_points(xs_centered, ys_centered, ws);
  Eigen::Vector<Scalar, Dy> t     = mu_y - R * mu_x;

  return std::make_pair(std::move(R), std::move(t));
}

auto pose_align_points(std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys)
{
  constexpr auto w = std::views::iota(0) | std::views::transform([](auto) { return 1.; });
  return pose_align_points(std::forward<decltype(xs)>(xs), std::forward<decltype(ys)>(ys), w);
}

}  // namespace smooth::calib
