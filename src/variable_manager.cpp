// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/variable_manager.hpp"

#include "common.hpp"

namespace smooth::calib {

VariableManager::VariableManager(double kin_dt)
    : m_kin_t0{0}, m_kin_dt{kin_dt}, m_kin_vars{}, m_var_val{}
{}

void VariableManager::update_tlim(double t0, double t1)
{
  // clear old xs variables
  for (auto & var : m_kin_vars) { m_var_val.erase(&var); }
  m_kin_vars.clear();

  t0 -= 0.5;
  t1 += 0.5;

  m_kin_t0 = t0;

  const std::size_t n_knots =
    kSplineDeg + static_cast<std::size_t>((t1 + m_kin_dt - m_kin_t0) / m_kin_dt);

  // add new variables (priors and stdev doesn't matter)
  m_kin_vars.resize(n_knots, Var<SE3d>{SE3d::Identity(), VecXd::Zero(6)});

  for (const auto & x : m_kin_vars) { m_var_val.insert({&x, SE3d::Identity()}); }
}

std::tuple<double, std::vector<const VarBase *>> VariableManager::get_kin(double t_B) const
{
  if (t_B < m_kin_t0) { throw std::runtime_error("Time too small"); }
  if (t_B >= m_kin_t0 + m_kin_dt * static_cast<double>(m_kin_vars.size() - kSplineDeg)) {
    throw std::runtime_error("Time too large");
  }

  const auto istar = static_cast<std::size_t>((t_B - m_kin_t0) / m_kin_dt);
  const double u   = (t_B - m_kin_t0 - static_cast<double>(istar) * m_kin_dt) / m_kin_dt;

  std::vector<const VarBase *> ret(kSplineDeg + 1);
  for (auto i = 0u; i < kSplineDeg + 1; ++i) { ret[i] = &m_kin_vars[istar + i]; }
  return {u, ret};
}

}  // namespace smooth::calib
