// Copyright (C) 2022 Petter Nilsson. MIT License.

#include "smooth/calib/residuals/prior_residual.hpp"

#include <smooth/manifold.hpp>

#include <variant>

namespace smooth::calib {

PriorResidual::PriorResidual(std::shared_ptr<const VarBase> var) : m_var(std::move(var))
{
  m_sqrt_inf = m_var->prior_std().cwiseInverse().asDiagonal();
}

std::size_t PriorResidual::n_y() const { return static_cast<std::size_t>(m_var->dof()); }

std::vector<const VarBase *> PriorResidual::variables() const { return {m_var.get()}; }

Eigen::VectorXd PriorResidual::operator()(const VariableManager & vm) const
{
  const VarVariant & value_variant = vm.get_val_variant(m_var.get());
  const VarVariant & prior_variant = m_var->prior_val_variant();

  const auto visitor = [&]<LieGroup G>(const G & val) -> Eigen::VectorXd {
    return m_sqrt_inf * smooth::rminus<G>(val, std::get<G>(prior_variant));
  };

  return std::visit(visitor, value_variant);
}

std::vector<PriorResidual::JacobianBlock> PriorResidual::Jblocks(const VariableManager & vm) const
{
  const VarVariant & value_variant = vm.get_val_variant(m_var.get());
  const VarVariant & prior_variant = m_var->prior_val_variant();

  const auto visitor = [&]<LieGroup G>(const G & val) -> Eigen::MatrixXd {
    Tangent<G> e    = smooth::rminus<G>(val, std::get<G>(prior_variant));
    TangentMap<G> c = dr_expinv<G>(e);
    return m_sqrt_inf * c;
  };

  return {
    JacobianBlock{
      .var = m_var.get(),
      .J   = std::visit(visitor, value_variant),
    },
  };
}

}  // namespace smooth::calib
