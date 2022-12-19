// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/calibrator.hpp"

#include <ranges>

#include <smooth/manifolds/variant.hpp>
#include <spdlog/spdlog.h>

#include "utils.hpp"

namespace smooth::calib {

Calibrator::Calibrator(
  const std::vector<std::shared_ptr<const Residual>> & residuals,
  const std::function<SE3d(double)> & motion_prior,
  const Config & config)
    : m_residuals(residuals), m_vm(config.variable_manager)
{
  // create spline vars
  const auto get_tmin = [](const auto & x) { return x->t_lim().first; };
  const auto get_tmax = [](const auto & x) { return x->t_lim().second; };

  const auto tmin = std::ranges::min(std::views::transform(m_residuals, get_tmin));
  const auto tmax = std::ranges::max(std::views::transform(m_residuals, get_tmax));

  m_vm.create_spline_vars(tmin, tmax, motion_prior);

  // manage regular vars
  m_nres = 0;
  for (const auto & residual : m_residuals) {
    for (const auto & var : residual->variables()) { m_vm.insert(var); }
    m_nres += residual->n_y();
  }

  // prepare variable manager
  m_vm.build_index();
}

Calibrator::Calibrator(
  const std::vector<std::shared_ptr<Residual>> & residuals,
  const std::function<SE3d(double)> & motion_prior,
  const Config & config)
    : Calibrator(to_const_vector(residuals), motion_prior, config)
{}

Calibrator::~Calibrator() = default;

std::vector<RedVarVariant> Calibrator::get_x0() const { return m_vm.get_x0(); }

VecXd Calibrator::operator()(const std::vector<RedVarVariant> & x)
{
  m_vm.update_x(x);

  VecXd r = VecXd::Zero(m_nres);

  for (Eigen::Index row = 0; const auto & residual : m_residuals) {
    const auto ny      = residual->n_y();
    r.segment(row, ny) = residual->r_comp(m_vm);
    row += ny;
  }

  return r;
}

Eigen::SparseMatrix<double, Eigen::RowMajor> Calibrator::jacobian(const std::vector<RedVarVariant> & x)
{
  m_vm.update_x(x);

  Eigen::SparseMatrix<double, Eigen::RowMajor> J(m_nres, m_vm.n_dofs());

  for (Eigen::Index row = 0; const auto & residual : m_residuals) {
    const auto ny = residual->n_y();
    for (const auto & block : residual->Jblocks_comp(m_vm)) {
      const auto var_beg = m_vm.var_beg(block.var);
      const auto I       = m_vm.var_I(block.var);
      block_add(J, row + block.row0, var_beg, block.J(Eigen::all, I));
    }
    row += ny;
  }

  return J;
}

double Calibrator::loss(const std::vector<RedVarVariant> & x)
{
  m_vm.update_x(x);

  double ret = 0;

  for (const auto & residual : m_residuals) { ret += residual->loss(m_vm); }

  return ret;
}

VarVariant Calibrator::get_var_value(const VarBase * var, const std::vector<RedVarVariant> & x) const
{
  VarVariant ret = var->prior_val_variant();
  red_to_full(ret, x[m_vm.var_idx(var)], m_vm.var_I(var));
  return ret;
}

const VariableManager & Calibrator::vm() const { return m_vm; }

VariableManager & Calibrator::vm() { return m_vm; }

}  // namespace smooth::calib
