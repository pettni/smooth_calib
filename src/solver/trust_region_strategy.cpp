// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/solver/trust_region_strategy.hpp"

#include "smooth/calib/math/utils.hpp"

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

}  // namespace smooth::calib
