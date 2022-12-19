// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/variable_manager.hpp"

#include <ranges>

#include <smooth/spline/cumulative_spline.hpp>
#include <spdlog/spdlog.h>

#include "common.hpp"
#include "smooth/calib/math/utils.hpp"
#include "utils.hpp"

namespace smooth::calib {

VariableManager::VariableManager(const Config & config) : m_config(config), m_kin_t0{0} {}

void VariableManager::create_spline_vars(double t0, double t1, const std::function<SE3d(double)> & motion_prior)
{
  // clear old xs variables
  for (auto & var : m_kin_vars) { m_varindex.erase(&var); }
  m_kin_vars.clear();

  t0 -= m_config.kin_dt;
  t1 += m_config.kin_dt;

  if (!(t0 < t1)) { return; }
  m_kin_t0 = t0;

  const auto n_knots = kSplDeg + static_cast<std::size_t>((t1 + m_config.kin_dt - m_kin_t0) / m_config.kin_dt);

  spdlog::info("Creating {} spline knots on [{}, {}]", n_knots, m_kin_t0, t1);

  // add new variables (priors and stdev value don't matter)
  m_kin_vars.resize(n_knots, Var<SE3d>{SE3d::Identity(), VecXd::Ones(6)});

  if (m_config.fix_initial_translation) { m_kin_vars.front().prior_std().head(3).fill(-1); }
  if (m_config.fix_initial_orientation) { m_kin_vars.front().prior_std().tail(3).fill(-1); }

  // set initial values
  for (auto i = 0u; i < n_knots; ++i) {
    const auto i_u           = static_cast<int64_t>(i) - kSplDeg / 2;
    const double t_i         = m_kin_t0 + m_config.kin_dt * static_cast<double>(i_u);
    const SE3d initial_value = motion_prior(t_i);
    m_varindex.insert({&m_kin_vars[i], VarInfo{.value = initial_value}});
  }

  m_updated_index = false;
}

void VariableManager::set_spline_vars(const std::vector<SE3d> & knots, const double t0)
{
  // clear old xs variables
  for (auto & var : m_kin_vars) { m_varindex.erase(&var); }
  m_kin_vars.clear();

  m_kin_t0 = t0;

  spdlog::info(
    "Copying {} spline knots on [{}, {}]",
    knots.size(),
    m_kin_t0,
    m_kin_t0 + static_cast<double>(knots.size() - 1) * m_config.kin_dt);

  // add new variables (priors and stdev value don't matter)
  m_kin_vars.resize(knots.size(), Var<SE3d>{SE3d::Identity(), VecXd::Ones(6)});

  if (m_config.fix_initial_translation) { m_kin_vars.front().prior_std().head(3).fill(-1); }
  if (m_config.fix_initial_orientation) { m_kin_vars.front().prior_std().tail(3).fill(-1); }

  for (auto i = 0u; i < knots.size(); ++i) { m_varindex.insert({&m_kin_vars[i], VarInfo{.value = knots[i]}}); }

  m_updated_index = false;
}

void VariableManager::insert(const VarBase * var)
{
  if (!m_varindex.contains(var)) { m_varindex.insert({var, VarInfo{.value = var->prior_val_variant()}}); }

  m_updated_index = false;
}

void VariableManager::build_index()
{
  std::size_t nvar  = 0;
  Eigen::Index ndof = 0;

  for (auto & [var, info] : m_varindex) {
    info.I     = idx_of_positives(var->prior_std());
    info.beg   = ndof;
    info.x_pos = nvar;

    ndof += info.I.size();
    ++nvar;
  }

  m_nvars         = nvar;
  m_ndofs         = ndof;
  m_updated_index = true;
}

Eigen::Index VariableManager::n_dofs() const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }
  return m_ndofs;
}

std::size_t VariableManager::var_idx(const VarBase * var) const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }
  return m_varindex.at(var).x_pos;
}

Eigen::Index VariableManager::var_beg(const VarBase * var) const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }
  return m_varindex.at(var).beg;
}

Eigen::VectorXi VariableManager::var_I(const VarBase * var) const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }
  return m_varindex.at(var).I;
}

std::vector<RedVarVariant> VariableManager::get_x0() const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }

  std::vector<RedVarVariant> x0(static_cast<std::size_t>(m_nvars));
  for (const auto & [var, info] : m_varindex) { x0[info.x_pos] = full_to_red(info.value, info.I); }
  return x0;
}

void VariableManager::update_x(const std::vector<RedVarVariant> & x)
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }

  for (auto & [var, info] : m_varindex) { red_to_full(info.value, x[info.x_pos], info.I); }
}

double VariableManager::t_min() const { return m_kin_t0; }

double VariableManager::t_max() const
{
  return m_kin_t0 + m_config.kin_dt * static_cast<double>(m_kin_vars.size() - kSplDeg);
}

std::pair<SE3d, std::vector<const VarBase *>>
VariableManager::P_WB(double t_B, MaybeTangent v_B, MaybeTangent a_B, MaybeTangent j_B) const
{
  auto [u, xs_var] = get_kin(t_B);
  const auto Fvar  = [this](const VarBase * ptr) -> const SE3d & { return get_val<SE3d>(ptr); };

  const auto xs = std::views::transform(xs_var, Fvar);
  SE3d P_WB     = cspline_eval_gs<kSplDeg>(xs, Bt, u, v_B, a_B, j_B);

  if (v_B.has_value()) { *v_B /= m_config.kin_dt; }
  if (a_B.has_value()) { *a_B /= fpow<2>(m_config.kin_dt); }
  if (j_B.has_value()) { *j_B /= fpow<3>(m_config.kin_dt); }

  return {std::move(P_WB), std::move(xs_var)};
}

std::pair<VariableManager::SplineDer, std::vector<const VarBase *>>
VariableManager::dP_WB_dxs(double t_B, MaybeSplineDer dv_B_dxs, MaybeSplineDer da_B_dxs) const
{
  const auto [u, xs_var] = get_kin(t_B);
  const auto Fvar        = [this](const VarBase * ptr) -> const SE3d & { return get_val<SE3d>(ptr); };

  const auto xs                          = std::views::transform(xs_var, Fvar);
  Eigen::Matrix<double, 6, -1> dP_WB_dxs = cspline_eval_dg_dgs<kSplDeg>(xs, Bt, u, dv_B_dxs, da_B_dxs);

  if (dv_B_dxs.has_value()) { *dv_B_dxs /= m_config.kin_dt; }
  if (da_B_dxs.has_value()) { *da_B_dxs /= fpow<2>(m_config.kin_dt); }

  return {std::move(dP_WB_dxs), std::move(xs_var)};
}

bool VariableManager::has_variable(const VarBase * var) const { return m_varindex.contains(var); }

const VarVariant & VariableManager::get_val_variant(const VarBase * var) const { return m_varindex.at(var).value; }

std::size_t VariableManager::n_knots() const { return m_kin_vars.size(); }

const SE3d & VariableManager::knot(std::size_t i) const
{
  if (i >= n_knots()) {
    throw std::invalid_argument(fmt::format("Can't get {}:th knot, there are only {}", i, n_knots()));
  }

  return get_val<SE3d>(&m_kin_vars[i]);
}

SE3d & VariableManager::knot(std::size_t i)
{
  if (i >= n_knots()) {
    throw std::invalid_argument(fmt::format("Can't get {}:th knot, there are only {}", i, n_knots()));
  }

  return get_val<SE3d>(&m_kin_vars[i]);
}

VarVariant & VariableManager::get_val_variant(const VarBase * var) { return m_varindex.at(var).value; }

std::tuple<double, std::vector<const VarBase *>> VariableManager::get_kin(double t_B) const
{
  if (t_B < m_kin_t0) { throw std::runtime_error("Time too small"); }
  if (t_B >= m_kin_t0 + m_config.kin_dt * static_cast<double>(m_kin_vars.size() - kSplDeg)) {
    throw std::runtime_error("Time too large");
  }

  const auto istar = static_cast<std::size_t>((t_B - m_kin_t0) / m_config.kin_dt);
  const double u   = (t_B - m_kin_t0 - static_cast<double>(istar) * m_config.kin_dt) / m_config.kin_dt;

  std::vector<const VarBase *> ret(kSplDeg + 1);
  for (auto i = 0u; i < kSplDeg + 1; ++i) { ret[i] = &m_kin_vars[istar + i]; }
  return {u, ret};
}

}  // namespace smooth::calib
