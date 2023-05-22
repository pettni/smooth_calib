// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/VAR2/trajs/constant.hpp>
#include <smooth/calib/VAR2/trajs/product.hpp>
#include <smooth/calib/VAR2/trajs/spline.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>

#include "smooth/calib/VAR2/traversal.hpp"

using namespace smooth::calib;

TEST(VarTraj, ZeroTraj)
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

TEST(VarTraj, ProdTraj)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  auto expr1 = ConstantExpr<X>::Create(X{2, 3});
  expr1->set_name("expr1");
  auto expr2 = ConstantExpr<X>::Create(X{3, 2});
  expr2->set_name("expr2");

  auto traj1 = ConstantTraj<X>::CreateFromExpr(expr1);
  auto traj2 = ConstantTraj<X>::CreateFromExpr(expr2);

  auto ptraj = std::make_shared<ProductTraj<X>>(traj1, traj2);

  auto texpr = ConstantExpr<double>::Create(1.);
  texpr->set_name("t=1");

  auto x_at_1 = ptraj->x(texpr);
  auto v_at_1 = ptraj->v(texpr);

  ValueMap ys;
  auto xres = recursive_evaluate(ys, {}, x_at_1);
  auto vres = recursive_evaluate(ys, {}, v_at_1);

  ASSERT_TRUE(xres.isApprox(X{5, 5}));
  ASSERT_TRUE(vres.isApprox(X{0, 0}));
}

TEST(VarTraj, SplineTraj)
{
  auto traj = SplineTraj<smooth::SO3d, 3>::CreateFromInterval(0, 5, 0.5);

  ASSERT_TRUE(true);
}
