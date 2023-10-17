#pragma once

#include "expr.hpp"

namespace smooth::calib {

struct ProductExprConfig
{
  /// @brief Left-hand side expression.
  std::string lhs{};
  /// @brief Right-hand side expression.
  std::string rhs{};
};

/**
 * @brief Expression that is constant.
 *
 * TODO: fix factory
 */
template<LieGroup X>
class ProductExpr : public Expr<X>
{
public:
  /// @brief Constructor.
  ProductExpr(std::shared_ptr<const Expr<X>> lhs, std::shared_ptr<const Expr<X>> rhs);

  /// @brief Constructor from config
  ProductExpr(const ProductExprConfig & config, const ExprBase::FactoryArg & args);

  /// @brief Construct expression.
  static std::shared_ptr<ProductExpr<X>> Create(std::shared_ptr<const Expr<X>> lhs, std::shared_ptr<const Expr<X>> rhs);

  /// Overrides
  Eigen::Index dof() const override;

protected:
  void eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap &, MaybeRef<const DerivativeMap>) const override;

public:
  /// Constant value
  std::shared_ptr<const Expr<X>> m_lhs, m_rhs;
};

}  // namespace smooth::calib
