#pragma once

#include "../expr.hpp"

namespace smooth::calib {

/**
 * @brief Create expression from a function f: ys... -> (x, dx/dys...) and a list of static dependencies.
 */
template<LieGroup X, typename ArgTuple>
  requires(Dof<X> > 0)
class FunctionalExpr : public Expr<X>
{
public:
  /**
   * @brief Create expression from a function f: ys... -> (x, dx/dys...) and a list of static dependencies.
   */
  static std::shared_ptr<FunctionalExpr<X, ArgTuple>> Create(auto && f, auto &&... deps);

protected:
  void
  eval_impl(X & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das) const override;

private:
  FunctionalExpr(auto && f, auto &&... deps)
    requires(std::convertible_to<std::decay_t<decltype(deps)>, std::shared_ptr<const ExprBase>> && ...);

  static constexpr auto NArgs = std::tuple_size_v<ArgTuple>;
  mutable std::array<Eigen::MatrixXd, NArgs> m_dx_dys;  // working memory
  std::function<void(X &, const ArgTuple &, MaybeRef<std::array<Eigen::MatrixXd, NArgs>>)> m_f;
  std::vector<std::shared_ptr<const ExprBase>> m_deps;
};

}  // namespace smooth::calib

#include "detail/functional_impl.hpp"
