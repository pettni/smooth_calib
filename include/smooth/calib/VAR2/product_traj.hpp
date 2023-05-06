#pragma once

#include "expr.hpp"

namespace smooth::calib {

/**
 * @brief A Lie group Product between Trajectories.
 */
template<LieGroup X>
class ProductTraj : public Traj<X>
{
public:
  /**
   * @brief Construct from expression.
   */
  ProductTraj(std::shared_ptr<const Traj<X>> lhs, std::shared_ptr<const Traj<X>> rhs)
      : m_lhs(std::move(lhs)), m_rhs(std::move(rhs))
  {}

  /// Overrides
  std::pair<double, double> tlim() const override
  {
    const auto [t0min, t0max] = m_lhs->tlim();
    const auto [t1min, t1max] = m_rhs->tlim();
    return {std::max(t0min, t1min), std::min(t0max, t1max)};
  };
  std::shared_ptr<const Expr<X>> x(double t) const override
  {
    // x = x1 * x2
    auto f = [](X & x, std::tuple<const X &, const X &> ys, MaybeRef<std::array<Eigen::MatrixXd, 2>> dx_dys) {
      const auto & x1 = std::get<0>(ys);
      const auto & x2 = std::get<1>(ys);

      x = composition(x1, x2);
      if (dx_dys.has_value()) {
        dx_dys->get()[0].noalias() = Ad(inverse(x2));   // dx/dx1
        dx_dys->get()[1].setIdentity(dof(x), dof(x2));  // dx/dx2
      }
    };

    std::shared_ptr<const ExprBase> x1expr = m_lhs->x(t);
    std::shared_ptr<const ExprBase> x2expr = m_rhs->x(t);

    return std::make_shared<FunctionalExpr<X, std::tuple<X, X>>>(std::move(f), std::move(x1expr), std::move(x2expr));
  };

  std::shared_ptr<const Expr<Tangent<X>>> v(double t) const override
  {
    // v = v2 + Ad(inv(x2)) * v1
    auto f = [](
               Tangent<X> & v,
               std::tuple<const Tangent<X> &, const X &, const Tangent<X> &> ys,
               MaybeRef<std::array<Eigen::MatrixXd, 3>> dv_dys) {
      const auto & v1 = std::get<0>(ys);
      const auto & x2 = std::get<1>(ys);
      const auto & v2 = std::get<2>(ys);

      const TangentMap<X> Ad_x2_inv = Ad(inverse(x2));

      v.noalias() = v2;
      v.noalias() += Ad_x2_inv * v1;

      if (dv_dys.has_value()) {
        dv_dys->get()[0].noalias() = Ad_x2_inv;              // dv/dv1
        dv_dys->get()[1].noalias() = ad<X>(Ad_x2_inv * v1);  // dv/dx2
        dv_dys->get()[2].setIdentity(dof(v), dof(v2));       // dv/dv2
      }
    };

    std::shared_ptr<const ExprBase> v1expr = m_lhs->v(t);

    std::shared_ptr<const ExprBase> x2expr = m_rhs->x(t);
    std::shared_ptr<const ExprBase> v2expr = m_rhs->v(t);

    return std::make_shared<FunctionalExpr<Tangent<X>, std::tuple<Tangent<X>, X, Tangent<X>>>>(
      std::move(f), std::move(v1expr), std::move(x2expr), std::move(v2expr));
  };

  std::shared_ptr<const Expr<Tangent<X>>> a(double t) const override
  {
    // a = a2 + Ad(inv(x2)) * a1 + ad(Ad(inv(x2)) * v1) * v2
    auto f = [](
               Tangent<X> & a,
               std::tuple<const Tangent<X> &, const Tangent<X> &, const X &, const Tangent<X> &, const Tangent<X> &> ys,
               MaybeRef<std::array<Eigen::MatrixXd, 5>> da_dys) {
      const auto & v1 = std::get<0>(ys);
      const auto & a1 = std::get<1>(ys);
      const auto & x2 = std::get<2>(ys);
      const auto & v2 = std::get<3>(ys);
      const auto & a2 = std::get<4>(ys);

      const TangentMap<X> Ad_x2_inv       = Ad(inverse(x2));
      const TangentMap<X> ad_Ad_x2_inv_v1 = ad<X>(Ad_x2_inv * v1);

      a.noalias() = a2;
      a.noalias() += Ad_x2_inv * a1;
      a.noalias() += ad_Ad_x2_inv_v1 * v2;

      if (da_dys.has_value()) {
        da_dys->get()[0].noalias() = -Ad_x2_inv * ad<X>(Ad(x2) * v2);                      // da/dv1
        da_dys->get()[1].noalias() = Ad_x2_inv;                                            // da/da1
        da_dys->get()[2].noalias() = ad<X>(Ad_x2_inv * a1) - ad<X>(v2) * ad_Ad_x2_inv_v1;  // da/dx2
        da_dys->get()[3].noalias() = ad_Ad_x2_inv_v1;                                      // da/dv2
        da_dys->get()[4].setIdentity(dof(a), dof(a2));                                     // da/da2
      }
    };

    std::shared_ptr<const ExprBase> v1expr = m_lhs->v(t);
    std::shared_ptr<const ExprBase> a1expr = m_lhs->a(t);

    std::shared_ptr<const ExprBase> x2expr = m_rhs->x(t);
    std::shared_ptr<const ExprBase> v2expr = m_rhs->v(t);
    std::shared_ptr<const ExprBase> a2expr = m_rhs->a(t);

    return std::make_shared<FunctionalExpr<Tangent<X>, std::tuple<Tangent<X>, Tangent<X>, X, Tangent<X>, Tangent<X>>>>(
      std::move(f), std::move(v1expr), std::move(a1expr), std::move(x2expr), std::move(v2expr), std::move(a2expr));
  };

  std::shared_ptr<const Expr<Tangent<X>>> j(double t) const override
  {
    auto f = [](
               Tangent<X> & j,
               std::tuple<
                 const Tangent<X> &,
                 const Tangent<X> &,
                 const Tangent<X> &,
                 const X &,
                 const Tangent<X> &,
                 const Tangent<X> &,
                 const Tangent<X> &> ys,
               MaybeRef<std::array<Eigen::MatrixXd, 7>> dv_dys) {
      const auto & v1 = std::get<0>(ys);
      const auto & a1 = std::get<1>(ys);
      const auto & j1 = std::get<2>(ys);
      const auto & x2 = std::get<3>(ys);
      const auto & v2 = std::get<4>(ys);
      const auto & a2 = std::get<5>(ys);
      const auto & j2 = std::get<6>(ys);

      const TangentMap<X> Ad_x2_inv       = Ad(inverse(x2));
      const TangentMap<X> ad_Ad_x2_inv_v1 = ad<X>(Ad_x2_inv * v1);

      j.noalias() = j2;
      j.noalias() += Ad_x2_inv * j1;
      j.noalias() += 2 * ad<X>(Ad_x2_inv * a1) * v2;
      j.noalias() += ad_Ad_x2_inv_v1 * a2;
      j.noalias() -= ad<X>(v2) * ad_Ad_x2_inv_v1 * v2;

      if (dv_dys.has_value()) { throw std::runtime_error("Derivative of product jerk not implemented"); }
    };

    std::shared_ptr<const ExprBase> v1expr = m_lhs->v(t);
    std::shared_ptr<const ExprBase> a1expr = m_lhs->a(t);
    std::shared_ptr<const ExprBase> j1expr = m_lhs->j(t);

    std::shared_ptr<const ExprBase> x2expr = m_rhs->x(t);
    std::shared_ptr<const ExprBase> v2expr = m_rhs->v(t);
    std::shared_ptr<const ExprBase> a2expr = m_rhs->a(t);
    std::shared_ptr<const ExprBase> j2expr = m_rhs->j(t);

    return std::make_shared<FunctionalExpr<
      Tangent<X>,
      std::tuple<Tangent<X>, Tangent<X>, Tangent<X>, X, Tangent<X>, Tangent<X>, Tangent<X>>>>(
      std::move(f),
      std::move(v1expr),
      std::move(a1expr),
      std::move(j1expr),
      std::move(x2expr),
      std::move(v2expr),
      std::move(a2expr),
      std::move(j2expr));
  };

private:
  std::shared_ptr<const Traj<X>> m_lhs, m_rhs;
};

}  // namespace smooth::calib
