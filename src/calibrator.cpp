// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/calibrator.hpp"

#include <ranges>

#include <smooth/manifolds/variant.hpp>
#include <spdlog/spdlog.h>

#include "smooth/calib/residuals/kinematic_residual.hpp"
#include "utils.hpp"

namespace smooth::calib {

std::shared_ptr<SplineVar<SE3d, 3>> create_and_set_trajectory_var(
  const std::vector<std::shared_ptr<Residual>> & residuals,
  double dt,
  const std::function<SE3d(double)> & motion_prior,
  bool fix_initial_translation,
  bool fix_initial_orientation)
{
  const auto get_tmin = [](const auto & x) {
    auto maybe_kin_res = std::dynamic_pointer_cast<const KinematicResidual>(x);
    if (maybe_kin_res) { return maybe_kin_res->t_lim().first; }
    return std::numeric_limits<double>::max();
  };
  const auto get_tmax = [](const auto & x) {
    auto maybe_kin_res = std::dynamic_pointer_cast<const KinematicResidual>(x);
    if (maybe_kin_res) { return maybe_kin_res->t_lim().second; }
    return std::numeric_limits<double>::lowest();
  };

  const auto tmin = std::ranges::min(std::views::transform(residuals, get_tmin));
  const auto tmax = std::ranges::max(std::views::transform(residuals, get_tmax));

  const double tmin_marg = tmin - dt;
  const double tmax_marg = tmax + dt;

  if (tmin_marg >= tmax_marg) { return nullptr; }

  auto trajectory            = std::make_shared<SplineVar<SE3d, 3>>(tmin_marg, tmax_marg, dt);
  const auto trajectory_tlim = trajectory->tlim();
  spdlog::info(
    "Created SplineVar on [{}, {}) with {} knots to cover interval [{}, {}]",
    trajectory_tlim.first,
    trajectory_tlim.second,
    trajectory->n_knots(),
    tmin,
    tmax);

  trajectory->initialize(motion_prior);

  if (fix_initial_translation) { trajectory->knots().front().prior_std().head(3).fill(-1); }
  if (fix_initial_orientation) { trajectory->knots().front().prior_std().tail(3).fill(-1); }

  for (auto & residual : residuals) {
    auto maybe_kin_res = std::dynamic_pointer_cast<KinematicResidual>(residual);
    if (maybe_kin_res) { maybe_kin_res->set_trajectory(trajectory); }
  }

  return trajectory;
}

Calibrator::Calibrator(const std::vector<std::shared_ptr<const Residual>> & residuals, const Config &)
    : m_residuals(residuals), m_vm{}
{
  m_nres = 0;
  for (const auto & residual : m_residuals) {
    for (const auto & var : residual->variables()) { m_vm.insert(var); }
    m_nres += residual->n_y();
  }

  m_vm.build_index();
}

Calibrator::Calibrator(const std::vector<std::shared_ptr<Residual>> & residuals, const Config & config)
    : Calibrator(to_const_vector(residuals), config)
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
  red_to_full(ret, x.at(m_vm.var_idx(var)), m_vm.var_I(var));
  return ret;
}

const VariableManager & Calibrator::vm() const { return m_vm; }

VariableManager & Calibrator::vm() { return m_vm; }

}  // namespace smooth::calib
