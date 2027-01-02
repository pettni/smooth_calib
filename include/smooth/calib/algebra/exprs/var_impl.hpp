// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <smooth/manifolds/submanifold.hpp>

#include "var.hpp"
#include "var_base_impl.hpp"

namespace smooth::calib {

template<LieGroup X>
Var<X>::Var(const Var<X>::Config & cfg, const ExprBase::FactoryArg &)
    : m_prior_val(cfg.prior_val), m_prior_std(cfg.prior_std)
{}

template<LieGroup X>
std::shared_ptr<Var<X>> Var<X>::Create(const X & prior_val, const Eigen::VectorXd & prior_std)
{
  return std::shared_ptr<Var<X>>(new Var(prior_val, prior_std));
}

template<LieGroup X>
std::shared_ptr<Var<X>> Var<X>::Create(const X & prior_val)
{
  return std::shared_ptr<Var<X>>(new Var(prior_val, Eigen::VectorXd::Constant(smooth::dof(prior_val), 1)));
}

template<LieGroup X>
std::shared_ptr<Var<X>> Var<X>::CreateFixed(const X & prior_val)
{
  return std::shared_ptr<Var<X>>(new Var(prior_val, Eigen::VectorXd::Constant(smooth::dof(prior_val), -1)));
}

template<LieGroup X>
const X & Var<X>::prior_val() const
{
  return m_prior_val;
}

template<LieGroup X>
X & Var<X>::prior_val()
{
  return m_prior_val;
}

template<LieGroup X>
Eigen::Index Var<X>::dof() const
{
  return ::smooth::dof(m_prior_val);
}

template<LieGroup X>
void Var<X>::eval_impl(X &, MaybeRef<Der>, const ValueMap &, MaybeRef<const DerivativeMap>) const
{
  throw std::runtime_error("Can not evaluate Var");
}

template<LieGroup X>
std::any Var<X>::prior_val_any() const
{
  return m_prior_val;
};

template<LieGroup X>
const Eigen::VectorXd & Var<X>::prior_std() const
{
  return m_prior_std;
}

template<LieGroup X>
Eigen::VectorXd & Var<X>::prior_std()
{
  return m_prior_std;
}

template<LieGroup X>
AnyManifold Var<X>::prior_val_any_manifold() const
{
  return AnyManifold(m_prior_val);
}

template<LieGroup X>
AnyManifold Var<X>::constrained_initial(const Eigen::VectorXi & fixed_dims) const
{
  return AnyManifold(SubManifold<X>(m_prior_val, fixed_dims));
}

template<LieGroup X>
AnyManifold Var<X>::constrained_value(const AnyManifold & point, PartialExprDerivative * seed) const
{
  const auto & constrained = point.get<SubManifold<X>>();
  if (seed) { *seed = constrained.dr_m(); }
  return AnyManifold(constrained.m());
}

template<LieGroup X>
Var<X>::Var(const X & prior_val, const Eigen::VectorXd & prior_std) : m_prior_val(prior_val), m_prior_std(prior_std)
{
  if (::smooth::dof(m_prior_val) != prior_std.size()) {
    throw std::runtime_error("Invalid variable dimension: dof(val) != dof(std)");
  }
}

}  // namespace smooth::calib
