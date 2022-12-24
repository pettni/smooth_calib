// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/losses/loss.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "smooth/calib/math/utils.hpp"

namespace smooth::calib {

Loss::Loss(double scaling) : m_k2(fpow<2>(scaling)) {}

Loss::~Loss() = default;

void Loss::set_scaling(double scaling) { m_k2 = fpow<2>(scaling); }

double Loss::operator()(double x) const
{
  x = std::abs(x);

  const auto [l, dl, d2l] = this->eval(x / m_k2);
  return m_k2 * l;
}

std::pair<double, double> Loss::derivatives(double x) const
{
  x = std::abs(x);

  const auto [unused, dl, d2l] = this->eval(x / m_k2);
  return {dl, d2l / m_k2};
}

std::pair<double, double> Loss::alpha(double x) const
{
  x = std::abs(x);

  auto [unused, drho, d2rho] = this->eval(x / m_k2);

  d2rho /= m_k2;

  static constexpr double k_eps = std::numeric_limits<double>::epsilon();

  // if drho = 0 this does not matter..
  if (drho < k_eps) { return {0., 0.}; }

  const double D     = std::max(k_eps, 1. + 2. * x * d2rho / drho);
  const double alpha = 1. - std::sqrt(D);
  return {alpha, std::sqrt(drho)};
}

}  // namespace smooth::calib
