// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <Eigen/Sparse>

#include <memory>
#include <optional>

#include "../math.hpp"

namespace smooth::calib {

class TrustRegionStrategy
{
public:
  virtual ~TrustRegionStrategy() = default;
  /// @brief Get trust region size.
  virtual double get_delta() const = 0;
  /// @brief Update trust region and determine if step is taken.
  virtual bool step_and_update(const double rho) = 0;
};

enum class StrategyType { Ceres, Disney };

std::unique_ptr<TrustRegionStrategy> strategy_factory(StrategyType strat);

/**
 * @brief Trust region strategy used in Ceres.
 *
 * https://github.com/ceres-solver/ceres-solver/blob/master/internal/ceres/levenberg_marquardt_strategy.cc
 */
class CeresStrategy : public TrustRegionStrategy
{
public:
  double get_delta() const override;
  bool step_and_update(const double rho) override;

private:
  double m_delta{10000};
  double m_reduce{2};
};

/**
 * @brief Trust region strategy used in Disney paper.
 */
class DisneyStrategy : public TrustRegionStrategy
{
public:
  double get_delta() const override;

  bool step_and_update(const double rho) override;

private:
  double m_delta{1000};
};

/**
 * @brief Solve least-squares problem.
 *
 *     [    J      ] dx  = [ -r ]
 *     [ sqrt(λ) D ]       [  0 ]
 *
 * @param[in] J matrix of size M x N
 * @param[in] d positive vector of size N representing diagonal of D
 * @param[in] r vector of size M
 * @param[in] lambda non-zero number
 * @param[out] dphi optionally calculate derivative phi'(λ)
 *
 *  ϕ(λ) = \| D dx(λ) \| = \| D (J' J + λ D'D)^{-1} J' r \|
 */
Eigen::VectorXd solve_linear_ldlt(
  const Eigen::SparseMatrix<double, Eigen::RowMajor> & J,
  const Eigen::VectorXd & d,
  const Eigen::VectorXd & r,
  const double lambda,
  std::optional<std::reference_wrapper<double>> dphi = {});

/**
 * @brief Approximately solve trust-region least squares problem.
 *
 * The problem solved is
 *
 *  min 0.5 || J dx  + r ||^2  s.t. || D dx || ≤ Δ          (1)
 *
 * @param J matrix of size M x N
 * @param d vector of size N representing diagonal of D
 * @param r vector of size M
 * @param Delta trust region size
 *
 * @return {dx, λ} where λ is the Lagrange multiplier for the inequality constraints.
 *
 * THEORY
 * ======
 *
 * It can be shown that (1) is equivalent to
 *
 * min 0.5 ( || J dx + r ||^2 + λ || D dx ||^2 )            (2)
 *
 * for some λ that satisfies the complimentarity condition
 *    λ (|| D dx || - Δ) = 0.
 *
 * (2) is in turn equivalent to
 *
 * || [    J      ] dx  + [ r ] ||^2                        (3)
 * || [ sqrt(λ) D ]       [ 0 ] ||
 *
 * which is the least-squares solution to
 *
 * [    J      ] dx  = [ -r ]                               (4)
 * [ sqrt(λ) D ]       [  0 ]
 *
 * with normal equations
 *
 * (J' J + λ D' D) dx = - J' r                              (5)
 */
std::pair<Eigen::VectorXd, double> solve_trust_region(
  const Eigen::SparseMatrix<double, Eigen::RowMajor> & J,
  const Eigen::VectorXd & d,
  const Eigen::VectorXd & r,
  double Delta);

}  // namespace smooth::calib
