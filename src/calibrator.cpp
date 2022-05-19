// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/calibrator.hpp"

#include <smooth/manifold_variant.hpp>

#include <ranges>

#include "utils.hpp"

namespace smooth::calib {

struct Calibrator::Impl
{
  struct VarInfo
  {
    /// @brief Active dof's
    Eigen::VectorXi I{};
    /// @brief Start index in tangent space
    Eigen::Index beg{0};
    /// @brief Index in x
    std::size_t x_pos;
  };

  Eigen::Index n_res;
  Eigen::Index dof_var;
  Eigen::Index n_var;

  std::unordered_map<const VarBase *, VarInfo> var_info;
};

Calibrator::Calibrator(const std::vector<std::shared_ptr<const Residual>> & residuals)
    : m_residuals(residuals), m_vm(0.5), m_impl(std::make_unique<Impl>())
{
  /// CREATE SPLINE VARIABLES

  // find min and max
  const auto get_tmin = [](const auto & x) { return x->t_lim().first; };
  const auto get_tmax = [](const auto & x) { return x->t_lim().second; };
  const auto tmin     = std::ranges::min(std::views::transform(m_residuals, get_tmin));
  const auto tmax     = std::ranges::max(std::views::transform(m_residuals, get_tmax));

  m_vm.update_tlim(tmin, tmax);  // creates spline variables in variable manager

  /// ADD REGULAR VARIABLES TO MANAGER

  for (const auto & residual : m_residuals) {
    for (const auto & var : residual->variables()) { m_vm.insert(var); }
  }

  /// CREATE VARINFO FOR VARIABLES

  std::size_t n_var    = 0;
  Eigen::Index beg_var = 0;

  for (const VarBase * var : m_vm.all_vars()) {
    const auto I = idx_of_positives(var->prior_std());

    m_impl->var_info.insert({var, {.I = I, .beg = beg_var, .x_pos = n_var}});

    beg_var += I.size();
    ++n_var;
  }

  /// TOTAL NUMBER OF RESIDUALS AND VARIABLES DOF

  const auto accumulator = [](auto sum, const auto & r) { return sum + r->n_y(); };
  m_impl->n_res          = std::accumulate(m_residuals.begin(), m_residuals.end(), 0, accumulator);
  m_impl->n_var          = static_cast<Eigen::Index>(n_var);
  m_impl->dof_var        = beg_var;
}

Calibrator::~Calibrator() = default;

std::vector<RedVarVariant> Calibrator::get_x0() const
{
  std::vector<RedVarVariant> x0(static_cast<std::size_t>(m_impl->n_var));

  for (auto & [var, info] : m_impl->var_info) {
    const auto & full_val = m_vm.get_val_variant(var);
    x0[info.x_pos]        = full_to_red(full_val, info.I);
  }

  return x0;
}

VecXd Calibrator::operator()(const std::vector<RedVarVariant> & x)
{
  update_variables(x);

  VecXd r = VecXd::Zero(m_impl->n_res);

  for (Eigen::Index row = 0; const auto & residual : m_residuals) {
    const auto ny      = residual->n_y();
    r.segment(row, ny) = (*residual)(m_vm);
    row += ny;
  }

  return r;
}

Eigen::SparseMatrix<double, Eigen::RowMajor>
Calibrator::jacobian(const std::vector<RedVarVariant> & x)
{
  update_variables(x);

  Eigen::SparseMatrix<double, Eigen::RowMajor> J(m_impl->n_res, m_impl->dof_var);

  for (Eigen::Index row = 0; const auto & residual : m_residuals) {
    const auto ny = residual->n_y();
    for (const auto & block : residual->Jblocks(m_vm)) {
      const auto vinf = m_impl->var_info.at(block.var);
      block_add(J, row + block.row0, vinf.beg, block.J(Eigen::all, vinf.I));
    }
    row += ny;
  }

  return J;
}

void Calibrator::update_variables(const std::vector<RedVarVariant> & x)
{
  for (auto & [var, info] : m_impl->var_info) {
    auto & full_val = m_vm.get_val_variant(var);
    red_to_full(full_val, x[info.x_pos], info.I);
  }
}

}  // namespace smooth::calib
