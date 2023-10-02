// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/detail/utils.hpp>
#include <smooth/diff.hpp>
#include <smooth/manifolds/vector.hpp>
#include <smooth/so3.hpp>

#include "smooth/calib/algebra/exprs/var.hpp"
#include "smooth/calib/algebra/trajs/product.hpp"
#include "smooth/calib/algebra/trajs/spline_impl.hpp"
#include "smooth/calib/algebra/traversal.hpp"

using namespace smooth;
using namespace smooth::calib;

TEST(Product, Tlim)
{
  using X = Eigen::Vector2d;

  auto spl1 = SplineTraj<X, 3>::CreateFromInterval(1, 4.99, 0.5);  // end at 5
  auto spl2 = SplineTraj<X, 3>::CreateFromInterval(3, 6.99, 0.5);  // end at 7

  auto prod = ProductTraj<X>::Create(spl1, spl2);

  ASSERT_DOUBLE_EQ(spl1->tlim().first, 1.);
  ASSERT_DOUBLE_EQ(spl1->tlim().second, 5.);

  ASSERT_DOUBLE_EQ(spl2->tlim().first, 3.);
  ASSERT_DOUBLE_EQ(spl2->tlim().second, 7.);

  ASSERT_DOUBLE_EQ(prod->tlim().first, 3.);
  ASSERT_DOUBLE_EQ(prod->tlim().second, 5.);
}

class SplineProductTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::srand(5);

    // random elements
    std::generate_n(std::back_inserter(knots), 8, [] { return SO3d::Random(); });

    // variables with priors from 'knots'
    std::transform(
      knots.begin(), knots.end(), std::back_inserter(knot_vars), [](const auto & x) { return Var<SO3d>::Create(x); });

    std::vector<std::shared_ptr<const Expr<SO3d>>> knot_vars_lhs, knot_vars_rhs;

    std::ranges::copy(knot_vars | std::views::take(4), std::back_inserter(knot_vars_lhs));
    std::ranges::copy(knot_vars | std::views::drop(4), std::back_inserter(knot_vars_rhs));

    lhs  = SplineTraj<SO3d, 3>::CreateFromExpr(0, dt, std::move(knot_vars_lhs));
    rhs  = SplineTraj<SO3d, 3>::CreateFromExpr(0, dt, std::move(knot_vars_rhs));
    traj = ProductTraj<SO3d>::Create(lhs, rhs);

    t_expr = Var<double>::Create(t);
  }

  /// Get a no-derivatives evaluator for an expression with underlying variables in 'knot_vars'
  template<LieGroup X>
  auto get_evaluator(std::shared_ptr<const Expr<X>> expr)
  {
    return [this, expr = expr](double t_var, const std::vector<SO3d> & xs_var) -> X {
      ValueMap ys;
      ys.insert({t_expr.get(), t_var});
      for (auto i = 0u; i < 8; ++i) { ys.insert({knot_vars[i].get(), xs_var[i]}); }
      return evaluate(*expr, ys);
    };
  }

  // parameters
  double dt = 0.5;

  // values
  double t = 0.25;
  std::vector<SO3d> knots;

  // variables
  std::shared_ptr<const Expr<double>> t_expr;
  std::vector<std::shared_ptr<const Expr<SO3d>>> knot_vars;

  // trajectories
  std::shared_ptr<Traj<SO3d>> lhs;
  std::shared_ptr<Traj<SO3d>> rhs;
  std::shared_ptr<Traj<SO3d>> traj;
};

TEST_F(SplineProductTest, X)
{
  const auto [x0, dx0_das] = evaluate_der(*lhs->x(t_expr));
  const auto [x1, dx1_das] = evaluate_der(*rhs->x(t_expr));
  const auto [y, dy_das]   = evaluate_der(*traj->x(t_expr));

  ASSERT_TRUE(y.isApprox(x0 * x1));
}

TEST_F(SplineProductTest, XDer)
{
  auto x_expr   = traj->x(t_expr);
  auto vel_expr = traj->v(t_expr);

  auto f_x   = get_evaluator(x_expr);
  auto f_vel = get_evaluator(vel_expr);

  // numerical derivative
  const auto [x_n, dx_das_n] = diff::dr<1, diff::Type::Numerical>(f_x, wrt(t, knots));

  // analytic derivative
  const auto [x, dx_das] = evaluate_der(*x_expr);

  // check value
  ASSERT_TRUE(x.isApprox(x_n));

  // check derivative w.r.t. t
  const auto dx_dt = dx_das.at(dynamic_cast<const VarBase *>(t_expr.get()));
  ASSERT_TRUE(dx_dt.mat().isApprox(dx_das_n.block(0, 0, 3, 1), 1e-5));  // equal to numerical derivative
  ASSERT_TRUE(dx_dt.mat().isApprox(f_vel(t, knots)));                   // equal to velocity

  // check derivative w.r.t. knots
  for (auto i = 0u; i < 8; ++i) {
    const auto dx_dai   = dx_das.at(dynamic_cast<const VarBase *>(knot_vars[i].get()));
    const auto dx_dai_n = dx_das_n.block(0, 1 + 3 * i, 3, 3);
    ASSERT_TRUE(dx_dai.mat().isApprox(dx_dai_n, 1e-5));
  }
}

TEST_F(SplineProductTest, VDer)
{
  auto vel_expr = traj->v(t_expr);
  auto acc_expr = traj->a(t_expr);

  auto f_vel = get_evaluator(vel_expr);
  auto f_acc = get_evaluator(acc_expr);

  // numerical derivative
  const auto [vel_n, dvel_das_n] = diff::dr<1, diff::Type::Numerical>(f_vel, wrt(t, knots));

  // analytic derivative
  const auto [vel, dvel_das] = evaluate_der(*vel_expr);

  // check value
  ASSERT_TRUE(vel.isApprox(vel_n));

  // check derivative w.r.t. t
  const auto dvel_dt = dvel_das.at(dynamic_cast<const VarBase *>(t_expr.get()));
  ASSERT_TRUE(dvel_dt.mat().isApprox(dvel_das_n.block(0, 0, 3, 1), 1e-5));  // equal to numerical derivative
  ASSERT_TRUE(dvel_dt.mat().isApprox(f_acc(t, knots)));                     // equal to acceleration

  // check derivative w.r.t. knots
  for (auto i = 0u; i < 8; ++i) {
    const auto dvel_dai   = dvel_das.at(dynamic_cast<const VarBase *>(knot_vars[i].get()));
    const auto dvel_dai_n = dvel_das_n.block(0, 1 + 3 * i, 3, 3);
    ASSERT_TRUE(dvel_dai.mat().isApprox(dvel_dai_n, 1e-5));
  }
}

TEST_F(SplineProductTest, ADer)
{
  auto acc_expr = traj->a(t_expr);
  auto jer_expr = traj->j(t_expr);

  auto f_acc = get_evaluator(acc_expr);
  auto f_jer = get_evaluator(jer_expr);

  // numerical derivative
  const auto [acc_n, dacc_das_n] = diff::dr<1, diff::Type::Numerical>(f_acc, wrt(t, knots));

  // analytic derivative
  const auto [acc, dacc_das] = evaluate_der(*acc_expr);

  // check value
  ASSERT_TRUE(acc.isApprox(acc_n));

  // check derivative w.r.t. t
  const auto dacc_dt = dacc_das.at(dynamic_cast<const VarBase *>(t_expr.get()));
  ASSERT_TRUE(dacc_dt.mat().isApprox(dacc_das_n.block(0, 0, 3, 1), 1e-5));  // equal to numerical derivative
  ASSERT_TRUE(dacc_dt.mat().isApprox(f_jer(t, knots)));                     // equal to jerk

  // check derivative w.r.t. knots
  for (auto i = 0u; i < 8; ++i) {
    const auto dacc_dai   = dacc_das.at(dynamic_cast<const VarBase *>(knot_vars[i].get()));
    const auto dacc_dai_n = dacc_das_n.block(0, 1 + 3 * i, 3, 3);
    ASSERT_TRUE(dacc_dai.mat().isApprox(dacc_dai_n, 1e-5));
  }
}
