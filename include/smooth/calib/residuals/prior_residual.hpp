// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <memory>

#include "residual.hpp"

namespace smooth::calib {

// forward-declaration
template<LieGroup X>
class Var;

template<LieGroup X>
class PriorResidual : public Residual
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Name of expression or variable.
      (std::string, expr),
      /// @brief Prior value.
      (std::optional<X>, prior),
      /// @biref Prior standard deviation.
      (std::optional<Tangent<X>>, std));
  };
  /**
   * @brief Create a prior residual \f$ r(e) = sqrt_inf * (e - prior) \f$ for an expression.
   *
   * TODO: Allow for two expressions in here.
   *
   * @param expr expression to create prior residual for.
   * @param prior prior value.
   * @param sqrt_inf square root information.
   */
  PriorResidual(std::shared_ptr<const Expr<X>> expr, const X & prior, const Eigen::MatrixXd & sqrt_inf);

  /**
   * @brief Create residuals from config.
   *
   * @note Only works for variables.
   */
  static std::vector<std::unique_ptr<Residual>> Create(const Config & config, const Residual::FactoryArg & args);

  /**
   * @brief Create a prior residual \f r(e) = sqrt_inf * (e - prior) \f for a variable.
   *
   * @param var variable to create prior residual for.
   */
  PriorResidual(std::shared_ptr<const Var<X>> var);

  // Overrides
  Eigen::Index dof() const override;

protected:
  void eval_impl(Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das)
    const override;

private:
  std::shared_ptr<const ExprBase> m_expr;
  X m_prior;
  Eigen::MatrixXd m_sqrt_inf;
};

}  // namespace smooth::calib
