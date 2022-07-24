// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <memory>
#include <optional>

#include <Eigen/Sparse>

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

}  // namespace smooth::calib
