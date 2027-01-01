// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>

#include "smooth/calib/algebra/exprs/constant_impl.hpp"
#include "smooth/calib/algebra/trajs/constant.hpp"
#include "smooth/calib/algebra/trajs/product.hpp"
#include "smooth/calib/algebra/trajs/spline_impl.hpp"
#include "smooth/calib/algebra/traversal.hpp"

using namespace smooth::calib;

TEST(Traj, ZeroTraj)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  ValueMap vals;

  auto expr = ConstantExpr<X>::Create(x);
  auto traj = ConstantTraj<X>::CreateFromExpr(expr);

  auto expr2 = traj->x_const(1.);
  auto val   = (*expr2)(vals);
  ASSERT_TRUE(val.isApprox(x));
}

TEST(Traj, ProdTraj)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  auto expr1 = ConstantExpr<X>::Create(X{2, 3});
  expr1->set_name("expr1");
  auto expr2 = ConstantExpr<X>::Create(X{3, 2});
  expr2->set_name("expr2");

  auto traj1 = ConstantTraj<X>::CreateFromExpr(expr1);
  auto traj2 = ConstantTraj<X>::CreateFromExpr(expr2);

  auto ptraj = ProductTraj<X>::Create(traj1, traj2);

  auto texpr = ConstantExpr<double>::Create(1.);
  texpr->set_name("t=1");

  auto x_at_1 = ptraj->x(texpr);
  auto v_at_1 = ptraj->v(texpr);

  auto constant_time = ptraj->x_const(1.);
  for (int i = 2; i < 200; ++i) { ptraj->x_const(i); }
  EXPECT_EQ(constant_time, ptraj->x_const(1.));

  auto xres = evaluate(*x_at_1);
  auto vres = evaluate(*v_at_1);

  ASSERT_TRUE(xres.isApprox(X{5, 5}));
  ASSERT_TRUE(vres.isApprox(X{0, 0}));
}

TEST(Traj, SplineTraj)
{
  auto traj = SplineTraj<smooth::SO3d, 3>::CreateFromInterval(0, 5, 0.5);

  ASSERT_TRUE(true);
}
