// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/variable_manager.hpp"

#include <smooth/spline/cumulative_spline.hpp>

#include <ranges>

#include "common.hpp"
#include "utils.hpp"

namespace smooth::calib {

VariableManager::VariableManager(double kin_dt, bool fix_tra0, bool fix_rot0)
    : m_kin_t0{0}, m_kin_dt{kin_dt}, m_fix_tra0(fix_tra0), m_fix_rot0(fix_rot0)
{}

void VariableManager::create_spline_vars(double t0, double t1)
{
  // clear old xs variables
  for (auto & var : m_kin_vars) { m_varindex.erase(&var); }
  m_kin_vars.clear();

  t0 -= 0.5;
  t1 += 0.5;

  if (!(t0 < t1)) { return; }

  m_kin_t0 = t0;

  const std::size_t n_knots =
    kSplDeg + static_cast<std::size_t>((t1 + m_kin_dt - m_kin_t0) / m_kin_dt);

  // add new variables (priors and stdev doesn't matter)
  m_kin_vars.resize(n_knots, Var<SE3d>{SE3d::Identity(), VecXd::Ones(6)});

  if (m_fix_tra0) { m_kin_vars.front().prior_std().head(3).fill(-1); }
  if (m_fix_rot0) { m_kin_vars.front().prior_std().tail(3).fill(-1); }

  for (const auto & x : m_kin_vars) { m_varindex.insert({&x, VarInfo{.value = SE3d::Identity()}}); }

  m_updated_index = false;
}

void VariableManager::insert(const VarBase * var)
{
  if (!m_varindex.contains(var)) {
    m_varindex.insert({var, VarInfo{.value = var->prior_val_variant()}});
  }

  m_updated_index = false;
}

void VariableManager::build_index()
{
  std::size_t nvar  = 0;
  Eigen::Index ndof = 0;

  for (auto & [var, info] : m_varindex) {
    const auto I = idx_of_positives(var->prior_std());
    info.I       = idx_of_positives(var->prior_std());
    info.beg     = ndof;
    info.x_pos   = nvar;

    ndof += I.size();
    ++nvar;
  }

  m_nvars         = nvar;
  m_ndofs         = ndof;
  m_updated_index = true;
}

std::size_t VariableManager::n_vars() const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }
  return m_nvars;
}

Eigen::Index VariableManager::n_dofs() const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }
  return m_ndofs;
}

Eigen::Index VariableManager::var_start(const VarBase * var) const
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

std::pair<SE3d, std::vector<const VarBase *>>
VariableManager::P_WB(double t_B, MaybeTangent v_B, MaybeTangent a_B, MaybeTangent j_B) const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }

  auto [u, xs_var] = get_kin(t_B);
  const auto Fvar  = [this](const VarBase * ptr) -> const SE3d & { return get_val<SE3d>(ptr); };

  const auto xs = std::views::transform(xs_var, Fvar);
  SE3d P_WB     = cspline_eval_gs<kSplDeg>(xs, Bt, u, v_B, a_B, j_B);

  if (v_B.has_value()) { *v_B /= m_kin_dt; }
  if (a_B.has_value()) { *a_B /= (m_kin_dt * m_kin_dt); }
  if (j_B.has_value()) { *j_B /= (m_kin_dt * m_kin_dt * m_kin_dt); }

  return {std::move(P_WB), std::move(xs_var)};
}

std::pair<VariableManager::SplineDer, std::vector<const VarBase *>>
VariableManager::dP_WB_dxs(double t_B, MaybeSplineDer dv_B_dxs, MaybeSplineDer da_B_dxs) const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }

  const auto [u, xs_var] = get_kin(t_B);
  const auto Fvar = [this](const VarBase * ptr) -> const SE3d & { return get_val<SE3d>(ptr); };

  const auto xs = std::views::transform(xs_var, Fvar);
  Eigen::Matrix<double, 6, -1> dP_WB_dxs =
    cspline_eval_dg_dgs<kSplDeg>(xs, Bt, u, dv_B_dxs, da_B_dxs);

  if (dv_B_dxs.has_value()) { *dv_B_dxs /= m_kin_dt; }
  if (da_B_dxs.has_value()) { *da_B_dxs /= (m_kin_dt * m_kin_dt); }

  return {std::move(dP_WB_dxs), std::move(xs_var)};
}

const VarVariant & VariableManager::get_val_variant(const VarBase * var) const
{
  return m_varindex.at(var).value;
}

VarVariant & VariableManager::get_val_variant(const VarBase * var)
{
  return m_varindex.at(var).value;
}

std::tuple<double, std::vector<const VarBase *>> VariableManager::get_kin(double t_B) const
{
  if (t_B < m_kin_t0) { throw std::runtime_error("Time too small"); }
  if (t_B >= m_kin_t0 + m_kin_dt * static_cast<double>(m_kin_vars.size() - kSplDeg)) {
    throw std::runtime_error("Time too large");
  }

  const auto istar = static_cast<std::size_t>((t_B - m_kin_t0) / m_kin_dt);
  const double u   = (t_B - m_kin_t0 - static_cast<double>(istar) * m_kin_dt) / m_kin_dt;

  std::vector<const VarBase *> ret(kSplDeg + 1);
  for (auto i = 0u; i < kSplDeg + 1; ++i) { ret[i] = &m_kin_vars[istar + i]; }
  return {u, ret};
}

}  // namespace smooth::calib
