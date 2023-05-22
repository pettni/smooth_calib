// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <smooth/concepts/lie_group.hpp>

#include "expr.hpp"

namespace smooth::calib {

template<LieGroup X>
class Var;

class VarBase
{
public:
  /**
   * @brief Destructor.
   */
  virtual ~VarBase() = default;

  /**
   * @brief Get variable prior value.
   */
  template<typename X>
  const X & prior_val() const
  {
    return static_cast<const Var<X> *>(this)->prior_val();
  }

  /**
   * @brief Get variable prior value (mutable).
   */
  template<typename X>
  X & prior_val()
  {
    return static_cast<Var<X> *>(this)->prior_val();
  }

  /**
   * @brief Get variable prior value (any).
   */
  virtual std::any prior_val_any() const = 0;

  /**
   * @brief Get variable prior standard deviation.
   */
  virtual const Eigen::VectorXd & prior_std() const = 0;

  /**
   * @brief Get variable prior standard deviation (mutable).
   */
  virtual Eigen::VectorXd & prior_std() = 0;

protected:
  VarBase() = default;
};

template<LieGroup X>
class Var final : public Expr<X>, public VarBase
{
public:
  /**
   * @brief Create a variable.
   *
   * @param prior_val variable prior value.
   * @param prior_std variable prior standard deviation.
   *
   * A negative standard deviation entry means that the corresponding degree of freedom will not be
   * optimized.
   */
  static std::shared_ptr<Var> Create(const X & prior_val, const Eigen::VectorXd & prior_std)
  {
    return std::shared_ptr<Var<X>>(new Var(prior_val, prior_std));
  }

  /**
   * @brief Create a variable with standard deviation equal to [1, ..., 1].
   *
   * @param prior_val variable prior value.
   */
  static std::shared_ptr<Var> Create(const X & prior_val = Identity<X>())
  {
    return std::shared_ptr<Var<X>>(new Var(prior_val, Eigen::VectorXd::Constant(smooth::dof(prior_val), 1)));
  }

  /**
   * @brief Create a fixed variable (standard deviation = -1 for all dof's).
   */
  static std::shared_ptr<Var> CreateFixed(const X & prior_val)
  {
    return std::shared_ptr<Var<X>>(new Var(prior_val, Eigen::VectorXd::Constant(smooth::dof(prior_val), -1)));
  }

  /**
   * @brief Get variable prior value.
   */
  const X & prior_val() const { return m_prior_val; }

  /**
   * @brief Get variable prior value (mutable).
   */
  X & prior_val() { return m_prior_val; }

  std::any prior_val_any() const override { return m_prior_val; };

  /// Expr overrides
  Eigen::Index dof() const override { return ::smooth::dof(m_prior_val); }
  ExprType type() const override { return ExprType::VARIABLE; }
  void eval_impl(X &, MaybeRef<Der>, const ValueMap &, MaybeRef<const DerivativeMap>) const override {}

  /// VarBase overrides
  const Eigen::VectorXd & prior_std() const override { return m_prior_std; }
  Eigen::VectorXd & prior_std() override { return m_prior_std; }

private:
  Var(const X & prior_val = Default<X>(), const Eigen::VectorXd & prior_std = Tangent<X>())
      : m_prior_val(prior_val), m_prior_std(prior_std)
  {
    if (::smooth::dof(m_prior_val) != prior_std.size()) {
      throw std::runtime_error("Invalid variable dimension: dof(val) != dof(std)");
    }
  }

  X m_prior_val;
  Eigen::VectorXd m_prior_std;
};

}  // namespace smooth::calib
