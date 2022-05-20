// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/solver/trust_region.hpp"

#include <Eigen/SparseQR>

namespace smooth::calib {

std::unique_ptr<TrustRegionStrategy> strategy_factory(StrategyType strat)
{
  if (strat == StrategyType::Ceres) {
    return std::make_unique<CeresStrategy>();
  } else if (strat == StrategyType::Disney) {
    return std::make_unique<DisneyStrategy>();
  } else {
    throw std::runtime_error("Invalid strategy");
  }
};

double CeresStrategy::get_delta() const { return m_delta; }

bool CeresStrategy::step_and_update(const double rho)
{
  if (rho > 1e-3) {
    m_delta /= std::max(1. / 3, 1 - fpow<3>(2 * rho - 1));
    m_reduce = 2;
    return true;
  } else {
    m_delta /= m_reduce;
    m_reduce *= 2;
    return false;
  }
}

double DisneyStrategy::get_delta() const { return m_delta; }

bool DisneyStrategy::step_and_update(const double rho)
{
  if (rho > 0) {
    m_delta = 1000;
    return true;
  } else {
    m_delta /= 10;
    return false;
  }
}

Eigen::VectorXd solve_linear_ldlt(
  const Eigen::SparseMatrix<double, Eigen::RowMajor> & J,
  const Eigen::VectorXd & d,
  const Eigen::VectorXd & r,
  const double lambda,
  std::optional<std::reference_wrapper<double>> dphi)
{
  Eigen::SparseMatrix<double> H = J.transpose() * J;
  for (auto i = 0u; i < J.cols(); ++i) { H.coeffRef(i, i) += lambda * d(i) * d(i); }

  Eigen::VectorXd h = -J.transpose() * r;

  Eigen::SimplicialLDLT ldlt(H);
  Eigen::VectorXd x = ldlt.solve(h);

  if (dphi.has_value()) {
    const Eigen::VectorXd Dx  = -d.cwiseProduct(x);
    const Eigen::VectorXd d_q = d.cwiseProduct(Dx);
    const Eigen::VectorXd y   = ldlt.solve(d_q);
    dphi->get()               = -d.cwiseProduct(Dx.normalized()).dot(y);
  }

  return x;
}

std::pair<Eigen::VectorXd, double> solve_trust_region(
  const Eigen::SparseMatrix<double, Eigen::RowMajor> & J,
  const Eigen::VectorXd & d,
  const Eigen::VectorXd & r,
  double Delta)
{
  const double lambda = 1. / Delta;

  const auto dx = solve_linear_ldlt(J, d, r, lambda);

  return {dx, lambda};
}

}  // namespace smooth::calib
