// Copyright (C) 2023 Petter Nilsson. MIT License.

#pragma once

#include <fmt/format.h>

#include "product.hpp"
#include "smooth/calib/algebra/exprs/functional_impl.hpp"

namespace smooth::calib {

template<LieGroup X>
ProductTraj<X>::ProductTraj(const ProductTrajConfig & cfg, const TrajBase::FactoryArg & args)
{
  auto lhs_ptr = args.trajs.at(cfg.lhs);
  auto rhs_ptr = args.trajs.at(cfg.rhs);

  auto typed_lhs_ptr = std::dynamic_pointer_cast<const Traj<X>>(lhs_ptr);
  auto typed_rhs_ptr = std::dynamic_pointer_cast<const Traj<X>>(rhs_ptr);

  if (typed_lhs_ptr == nullptr) {
    throw std::runtime_error(fmt::format("Wrong type of trajectory '{}', expected Traj<X>", cfg.lhs));
  }
  if (typed_rhs_ptr == nullptr) {
    throw std::runtime_error(fmt::format("Wrong type of trajectory '{}', expected Traj<X>", cfg.rhs));
  }

  lhs_ = typed_lhs_ptr;
  rhs_ = typed_rhs_ptr;
  if (cfg.name.has_value()) { this->set_name(cfg.name.value()); }
}

template<LieGroup X>
ProductTraj<X>::ProductTraj(std::shared_ptr<const Traj<X>> lhs, std::shared_ptr<const Traj<X>> rhs)
    : lhs_(std::move(lhs)), rhs_(std::move(rhs))
{
  this->set_name(fmt::format("({} x {})", lhs_->name(), rhs_->name()));
}

template<LieGroup X>
std::shared_ptr<ProductTraj<X>>
ProductTraj<X>::Create(std::shared_ptr<const Traj<X>> lhs, std::shared_ptr<const Traj<X>> rhs)
{
  return std::shared_ptr<ProductTraj<X>>(new ProductTraj<X>(std::move(lhs), std::move(rhs)));
}

template<LieGroup X>
Eigen::Index ProductTraj<X>::dof() const
{
  if (lhs_->dof() != rhs_->dof()) {
    throw std::runtime_error(fmt::format("ProductTraj: lhs.dof() [{}] != rhs.dof() [{}]", lhs_->dof(), rhs_->dof()));
  }
  return lhs_->dof();
}

template<LieGroup X>
std::pair<double, double> ProductTraj<X>::tlim() const
{
  const auto [t0min, t0max] = lhs_->tlim();
  const auto [t1min, t1max] = rhs_->tlim();
  return {std::max(t0min, t1min), std::min(t0max, t1max)};
}

template<LieGroup X>
std::shared_ptr<const Expr<X>> ProductTraj<X>::x_impl(std::shared_ptr<const Expr<double>> texpr) const
{
  using Ys = std::tuple<
    const X &,  // x1
    const X &   // x2
    >;

  // Keep the time cache key alive even when both factors ignore time.
  // x = x1 * x2
  auto f = [texpr](X & x, Ys ys, MaybeRef<std::array<Eigen::MatrixXd, 2>> dx_dys) {
    const auto & x1 = std::get<0>(ys);
    const auto & x2 = std::get<1>(ys);

    x = composition(x1, x2);

    if (dx_dys.has_value()) {
      dx_dys->get()[0].noalias() = Ad(inverse(x2));                       // dx/dx1
      dx_dys->get()[1].setIdentity(::smooth::dof(x), ::smooth::dof(x2));  // dx/dx2
    }
  };

  std::shared_ptr<const ExprBase> x1expr = lhs_->x(texpr);
  std::shared_ptr<const ExprBase> x2expr = rhs_->x(texpr);

  const std::string name = fmt::format("{}:x@{}", this->name(), texpr->name());

  auto ret = FunctionalExpr<X, std::tuple<X, X>>::Create(std::move(f), std::move(x1expr), std::move(x2expr));
  ret->set_name(name);
  return ret;
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ProductTraj<X>::v_impl(std::shared_ptr<const Expr<double>> texpr) const
{
  using Ys = std::tuple<
    const Tangent<X> &,  // v1
    const X &,           // x2
    const Tangent<X> &   // v2
    >;

  // v = v2 + Ad(inv(x2)) * v1
  auto f = [texpr](Tangent<X> & v, Ys ys, MaybeRef<std::array<Eigen::MatrixXd, 3>> dv_dys) {
    const auto & v1 = std::get<0>(ys);
    const auto & x2 = std::get<1>(ys);
    const auto & v2 = std::get<2>(ys);

    const TangentMap<X> Ad_x2_inv       = Ad(inverse(x2));
    const TangentMap<X> ad_Ad_x2_inv_v1 = ad<X>(Ad_x2_inv * v1);

    v.noalias() = v2;
    v.noalias() += Ad_x2_inv * v1;

    if (dv_dys.has_value()) {
      dv_dys->get()[0].noalias() = Ad_x2_inv;                             // dv/dv1
      dv_dys->get()[1].noalias() = ad_Ad_x2_inv_v1;                       // dv/dx2
      dv_dys->get()[2].setIdentity(::smooth::dof(v), ::smooth::dof(v2));  // dv/dv2
    }
  };

  std::shared_ptr<const ExprBase> v1expr = lhs_->v(texpr);

  std::shared_ptr<const ExprBase> x2expr = rhs_->x(texpr);
  std::shared_ptr<const ExprBase> v2expr = rhs_->v(texpr);

  const std::string name = fmt::format("{}:v@{}", this->name(), texpr->name());

  auto ret = FunctionalExpr<Tangent<X>, std::tuple<Tangent<X>, X, Tangent<X>>>::Create(
    std::move(f), std::move(v1expr), std::move(x2expr), std::move(v2expr));
  ret->set_name(name);
  return ret;
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ProductTraj<X>::a_impl(std::shared_ptr<const Expr<double>> texpr) const
{
  using Ys = std::tuple<
    const Tangent<X> &,  // v1
    const Tangent<X> &,  // a1
    const X &,           // x2
    const Tangent<X> &,  // v2
    const Tangent<X> &   // a2
    >;

  // a = a2 + Ad(inv(x2)) * a1 + ad(Ad(inv(x2)) * v1) * v2
  auto f = [texpr](Tangent<X> & a, Ys ys, MaybeRef<std::array<Eigen::MatrixXd, 5>> da_dys) {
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
      da_dys->get()[4].setIdentity(::smooth::dof(a), ::smooth::dof(a2));                 // da/da2
    }
  };

  std::shared_ptr<const ExprBase> v1expr = lhs_->v(texpr);
  std::shared_ptr<const ExprBase> a1expr = lhs_->a(texpr);

  std::shared_ptr<const ExprBase> x2expr = rhs_->x(texpr);
  std::shared_ptr<const ExprBase> v2expr = rhs_->v(texpr);
  std::shared_ptr<const ExprBase> a2expr = rhs_->a(texpr);

  const std::string name = fmt::format("{}:a@{}", this->name(), texpr->name());

  auto ret = FunctionalExpr<Tangent<X>, std::tuple<Tangent<X>, Tangent<X>, X, Tangent<X>, Tangent<X>>>::Create(
    std::move(f), std::move(v1expr), std::move(a1expr), std::move(x2expr), std::move(v2expr), std::move(a2expr));
  ret->set_name(name);
  return ret;
}

template<LieGroup X>
std::shared_ptr<const Expr<Tangent<X>>> ProductTraj<X>::j_impl(std::shared_ptr<const Expr<double>> texpr) const
{
  using Ys = std::tuple<
    const Tangent<X> &,  // v1
    const Tangent<X> &,  // a1
    const Tangent<X> &,  // j1
    const X &,           // x2
    const Tangent<X> &,  // v2
    const Tangent<X> &,  // a2
    const Tangent<X> &   // j2
    >;

  auto f = [texpr](Tangent<X> & j, Ys ys, MaybeRef<std::array<Eigen::MatrixXd, 7>> dv_dys) {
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

  std::shared_ptr<const ExprBase> v1expr = lhs_->v(texpr);
  std::shared_ptr<const ExprBase> a1expr = lhs_->a(texpr);
  std::shared_ptr<const ExprBase> j1expr = lhs_->j(texpr);

  std::shared_ptr<const ExprBase> x2expr = rhs_->x(texpr);
  std::shared_ptr<const ExprBase> v2expr = rhs_->v(texpr);
  std::shared_ptr<const ExprBase> a2expr = rhs_->a(texpr);
  std::shared_ptr<const ExprBase> j2expr = rhs_->j(texpr);

  const std::string name = fmt::format("{}:j@{}", this->name(), texpr->name());

  auto ret =
    FunctionalExpr<Tangent<X>, std::tuple<Tangent<X>, Tangent<X>, Tangent<X>, X, Tangent<X>, Tangent<X>, Tangent<X>>>::
      Create(
        std::move(f),
        std::move(v1expr),
        std::move(a1expr),
        std::move(j1expr),
        std::move(x2expr),
        std::move(v2expr),
        std::move(a2expr),
        std::move(j2expr));
  ret->set_name(name);
  return ret;
}

}  // namespace smooth::calib
