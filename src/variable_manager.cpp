// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/variable_manager.hpp"

#include "common.hpp"
#include "smooth/calib/math/utils.hpp"
#include "utils.hpp"

namespace smooth::calib {

VariableManager::VariableManager() = default;

void VariableManager::insert(const VarBase * var)
{
  if (!m_varvalues.contains(var)) { m_varvalues.insert({var, var->prior_val_variant()}); }

  m_updated_index = false;
}

void VariableManager::build_index()
{
  std::size_t nvar  = 0;
  Eigen::Index ndof = 0;

  m_varindex.clear();

  for (const auto & [var, val] : m_varvalues) {
    VarInfo info{
      .I     = idx_of_positives(var->prior_std()),
      .beg   = ndof,
      .x_pos = nvar,
    };
    m_varindex[var] = info;

    ndof += info.I.size();
    ++nvar;
  }

  m_nvars         = nvar;
  m_ndofs         = ndof;
  m_updated_index = true;
}

Eigen::Index VariableManager::n_dofs() const
{
  if (!m_updated_index) { throw std::runtime_error("n_dofs(): build_index() not called"); }
  return m_ndofs;
}

std::size_t VariableManager::var_idx(const VarBase * var) const
{
  if (!m_updated_index) { throw std::runtime_error("var_idx(): build_index() not called"); }
  return m_varindex.at(var).x_pos;
}

Eigen::Index VariableManager::var_beg(const VarBase * var) const
{
  if (!m_updated_index) { throw std::runtime_error("var_beg(): build_index() not called"); }
  return m_varindex.at(var).beg;
}

Eigen::VectorXi VariableManager::var_I(const VarBase * var) const
{
  if (!m_updated_index) { throw std::runtime_error("var_I(): build_index() not called"); }
  return m_varindex.at(var).I;
}

std::vector<RedVarVariant> VariableManager::get_x0() const
{
  if (!m_updated_index) { throw std::runtime_error("get_x0() build_index() not called"); }

  std::vector<RedVarVariant> x0(static_cast<std::size_t>(m_nvars));
  for (const auto & [var, info] : m_varindex) {
    const auto & val  = m_varvalues.at(var);
    x0.at(info.x_pos) = full_to_red(val, info.I);
  }
  return x0;
}

void VariableManager::update_x(const std::vector<RedVarVariant> & x)
{
  if (!m_updated_index) { throw std::runtime_error("update_x() build_index() not called"); }

  for (auto & [var, info] : m_varindex) {
    auto & val = m_varvalues.at(var);
    red_to_full(val, x.at(info.x_pos), info.I);
  }
}

bool VariableManager::has_variable(const VarBase * var) const { return m_varindex.contains(var); }

const VarVariant & VariableManager::get_val_variant(const VarBase * var) const { return m_varvalues.at(var); }

VarVariant & VariableManager::get_val_variant(const VarBase * var) { return m_varvalues.at(var); }

const std::unordered_map<const VarBase *, VarVariant> & VariableManager::get_var_values() const { return m_varvalues; }

}  // namespace smooth::calib
