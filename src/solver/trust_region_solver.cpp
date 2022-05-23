// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/solver/trust_region_solver.hpp"

#include <Eigen/SparseCholesky>

namespace smooth::calib {

Eigen::VectorXd solve_linear_ldlt(
  const Eigen::SparseMatrix<double, Eigen::RowMajor> & J,
  const Eigen::VectorXd & d,
  const Eigen::VectorXd & r,
  const double lambda,
  std::optional<std::reference_wrapper<double>> dphi)
{
  Eigen::SparseMatrix<double> H = J.transpose() * J;
  for (auto i = 0u; i < J.cols(); ++i) { H.coeffRef(i, i) += lambda * d(i) * d(i); }

  const Eigen::VectorXd h = -J.transpose() * r;

  const Eigen::SimplicialLDLT ldlt(H);
  const Eigen::VectorXd x = ldlt.solve(h);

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
  const double Delta)
{
  const double lambda = 1. / Delta;

  const auto dx = solve_linear_ldlt(J, d, r, lambda);

  return {dx, lambda};
}

}  // namespace smooth::calib
