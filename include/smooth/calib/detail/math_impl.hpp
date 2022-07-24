// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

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

auto rotation_align_points(
  std::ranges::sized_range auto && xs,
  std::ranges::sized_range auto && ys,
  std::ranges::range auto && ws)
{
  using std::views::take;

  // figure static and dynamic sizes
  constexpr auto D = std::min(
    std::decay_t<std::ranges::range_value_t<decltype(xs)>>::SizeAtCompileTime,
    std::decay_t<std::ranges::range_value_t<decltype(ys)>>::SizeAtCompileTime);
  const auto d = [&] {
    Eigen::Index ret = std::numeric_limits<Eigen::Index>::max();
    for (auto x : xs | take(1)) { ret = std::min<Eigen::Index>(ret, x.size()); }
    for (auto y : ys | take(1)) { ret = std::min<Eigen::Index>(ret, y.size()); }
    return ret;
  }();

  Eigen::Matrix<double, D, D> S = Eigen::Matrix<double, D, D>::Zero(d, d);
  for (const auto & [x, y, w] : utils::zip(xs, ys, ws)) { S.noalias() += w * x * y.transpose(); }
  const Eigen::JacobiSVD svd(S, Eigen::ComputeFullU | Eigen::ComputeFullV);

  Eigen::Vector<double, D> middle = Eigen::Vector<double, D>::Ones(d);
  middle(d - 1)                   = (svd.matrixV() * svd.matrixU().transpose()).determinant();

  Eigen::Matrix<double, D, D> R = svd.matrixV() * middle.asDiagonal() * svd.matrixU().transpose();
  return R;
}

auto rotation_align_points(std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys)
{
  const auto ones = std::views::iota(0) | std::views::transform([](auto) { return 1.; });
  return rotation_align_points(
    std::forward<decltype(xs)>(xs), std::forward<decltype(ys)>(ys), ones);
}

auto pose_align_points(
  std::ranges::sized_range auto && xs,
  std::ranges::sized_range auto && ys,
  std::ranges::range auto && ws)
{
  using std::views::take;

  // figure static and dynamic sizes
  constexpr auto D = std::min(
    std::decay_t<std::ranges::range_value_t<decltype(xs)>>::SizeAtCompileTime,
    std::decay_t<std::ranges::range_value_t<decltype(ys)>>::SizeAtCompileTime);
  const auto d = [&] {
    Eigen::Index ret = std::numeric_limits<Eigen::Index>::max();
    for (auto x : xs | take(1)) { ret = std::min<Eigen::Index>(ret, x.size()); }
    for (auto y : ys | take(1)) { ret = std::min<Eigen::Index>(ret, y.size()); }
    return ret;
  }();

  // compute w-weighted averages of xs and ys
  Eigen::Vector<double, D> mu_x = Eigen::Vector<double, D>::Zero(d),
                           mu_y = Eigen::Vector<double, D>::Zero(d);
  double wsum                   = 0;
  for (const auto & [x, y, w] : utils::zip(xs, ys, ws)) {
    wsum += w;
    const double lambda = wsum > 0 ? 1. - w / wsum : 1.;
    mu_x.noalias()      = lambda * mu_x + (w / wsum) * x.template head<D>(d);
    mu_y.noalias()      = lambda * mu_y + (w / wsum) * y.template head<D>(d);
  }

  auto xs_centered = xs | std::views::transform([&mu_x](const auto & x) { return x - mu_x; });
  auto ys_centered = ys | std::views::transform([&mu_y](const auto & y) { return y - mu_y; });

  Eigen::Matrix<double, D, D> R = rotation_align_points(xs_centered, ys_centered, ws);
  Eigen::Vector<double, D> t    = mu_y - R * mu_x;

  return std::make_pair(std::move(R), std::move(t));
}

auto pose_align_points(std::ranges::sized_range auto && xs, std::ranges::sized_range auto && ys)
{
  const auto ones = std::views::iota(0) | std::views::transform([](auto) { return 1.; });
  return pose_align_points(std::forward<decltype(xs)>(xs), std::forward<decltype(ys)>(ys), ones);
}

}  // namespace smooth::calib
