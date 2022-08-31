// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

/**
 * @file
 * @brief Trust region algorithms for determining step size in Levenberg Marquardt.
 */

#include <optional>

#include <Eigen/Sparse>

namespace smooth::calib {

/**
 * @brief Solve least-squares problem using LDL' decomposition.
 *
 * The problem is
 * @code
 *     [    J      ] dx  = [ -r ]                            (1)
 *     [ sqrt(λ) D ]       [  0 ]
 * @endcode
 *
 * @param[in] J matrix of size M x N
 * @param[in] d positive vector of size N representing diagonal of D
 * @param[in] r vector of size M
 * @param[in] lambda non-zero number
 * @param[out] dphi optionally calculate derivative ϕ'(λ)
 *
 * ϕ is the norm of the scaled solution as a function of λ:
 * @code
 *  ϕ(λ) = || D dx || = || D (J' J + λ D'D)^{-1} J' r ||
 * @endcode
 *
 * The system (1) is solved via LDLt factorization of the left-hand side of the
 * normal equations
 * @code
 *   (J' J + λ D' D) dx = -J' r.
 * @endcode
 */
Eigen::VectorXd solve_linear_ldlt(
  const Eigen::SparseMatrix<double, Eigen::RowMajor> & J,
  const Eigen::VectorXd & d,
  const Eigen::VectorXd & r,
  const double lambda,
  std::optional<std::reference_wrapper<double>> dphi = {});

/**
 * @brief Approximately solve trust-region step determination problem.
 *
 * The step determination problem is to find the minimizing dx of
 *
 * @code
 *  min 0.5 || J dx  + r ||^2  s.t. || D dx || ≤ Δ          (1)
 * @endcode
 *
 * @param J matrix of size M x N
 * @param d vector of size N representing diagonal of D
 * @param r vector of size M
 * @param Delta trust region size
 *
 * @return {dx, λ} where dx is the (approximate) minimizer of (1) and λ is the corresponding
 * Lagrange multiplier for the inequality constraints.
 *
 * @note The current implementation sets the Lagrange multiplier to λ = 1 / Δ.
 *
 * # Theory
 *
 * It can be shown that (1) is equivalent to
 * @code
 *  min 0.5 ( || J dx + r ||^2 + λ || D dx ||^2 )           (2)
 * @endcode
 *
 * for some λ that satisfies the complimentarity condition
 *    λ (|| D dx || - Δ) = 0.
 *
 * in turn, (2) is equivalent to
 * @code
 *  min || [    J      ] dx  + [ r ] ||^2                   (3)
 *      || [ sqrt(λ) D ]       [ 0 ] ||
 * @endcode
 *
 * which is the least-squares solution to
 *
 * @code
 *  [    J      ] dx  = [ -r ]                              (4)
 *  [ sqrt(λ) D ]       [  0 ]
 * @endcode
 *
 * with normal equations
 *
 * @code
 *  (J' J + λ D' D) dx = - J' r                             (5)
 * @endcode
 */
std::pair<Eigen::VectorXd, double> solve_trust_region(
  const Eigen::SparseMatrix<double, Eigen::RowMajor> & J,
  const Eigen::VectorXd & d,
  const Eigen::VectorXd & r,
  const double Delta);

}  // namespace smooth::calib
