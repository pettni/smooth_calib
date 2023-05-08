// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/VAR2/expr.hpp>
#include <smooth/calib/VAR2/product_traj.hpp>
#include <smooth/calib/VAR2/spline_traj.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>

#include "smooth/calib/VAR2/traversal.hpp"

using namespace smooth::calib;

TEST(Expr, ZeroExpr)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  ValueMap vals;

  auto expr = std::make_shared<ConstantExpr<X>>(x);
  auto val  = (*expr)(vals);
  ASSERT_TRUE(val.isApprox(x));
}

TEST(Expr, FuncExpr)
{
  using Y1 = Eigen::Vector2d;
  using Y2 = Eigen::Vector3d;
  using X  = double;

  auto f = [](X & x, std::tuple<const Y1 &, const Y2 &> ys, MaybeRef<std::array<Eigen::MatrixXd, 2>> dx_dys) {
    x = std::get<0>(ys).sum() + std::get<1>(ys).sum();

    if (dx_dys.has_value()) {
      dx_dys->get()[0].setOnes(1, 2);
      dx_dys->get()[1].setOnes(1, 3);
    }
  };

  std::shared_ptr<const ExprBase> y1_expr = std::make_shared<ConstantExpr<Y1>>(Y1{1, 2});
  std::shared_ptr<const ExprBase> y2_expr = std::make_shared<ConstantExpr<Y2>>(Y2{3, 4, 5});

  auto x_expr = std::make_shared<FunctionalExpr<X, std::tuple<Y1, Y2>>>(f, y1_expr, y2_expr);

  ValueMap vals;
  DerivativeMap ders;
  ders[y1_expr.get()] = Der{};
  ders[y2_expr.get()] = Der{};

  static_assert(std::is_same_v<decltype((*x_expr)(vals)), double>);

  vals[y1_expr.get()] = Y1{1, 2};
  vals[y2_expr.get()] = Y2{3, 4, 5};

  const auto [x0, dx0] = (*x_expr)(vals, ders);
  ASSERT_DOUBLE_EQ(x0, 15);
  ASSERT_TRUE(dx0.empty());

  vals[y1_expr.get()]  = Y1{11, 12};
  vals[y2_expr.get()]  = Y2{3, 4, 5};
  const auto [x1, dx1] = (*x_expr)(vals, ders);
  ASSERT_DOUBLE_EQ(x1, 35);
  ASSERT_TRUE(dx1.empty());
}

TEST(Expr, ZeroTraj)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  ValueMap vals;

  auto expr = std::make_shared<ConstantExpr<X>>(x);
  auto traj = std::make_shared<ConstantTraj<X>>(expr);

  auto expr2 = traj->x_const(1.);
  auto val   = (*expr2)(vals);
  ASSERT_TRUE(val.isApprox(x));
}

TEST(Traj, ProdTraj)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  auto expr1 = std::make_shared<ConstantExpr<X>>(X{2, 3});
  expr1->set_name("expr1");
  auto expr2 = std::make_shared<ConstantExpr<X>>(X{3, 2});
  expr2->set_name("expr2");

  auto traj1 = std::make_shared<ConstantTraj<X>>(expr1);
  auto traj2 = std::make_shared<ConstantTraj<X>>(expr2);

  auto ptraj = std::make_shared<ProductTraj<X>>(traj1, traj2);

  auto texpr = std::make_shared<ConstantExpr<double>>(1.);
  texpr->set_name("t=1");

  auto x_at_1 = ptraj->x(texpr);
  auto v_at_1 = ptraj->v(texpr);

  auto xres = recursive_evaluate(x_at_1);
  auto vres = recursive_evaluate(v_at_1);

  ASSERT_TRUE(xres.isApprox(X{5, 5}));
  ASSERT_TRUE(vres.isApprox(X{0, 0}));
}

TEST(Traj, SplineTraj)
{
  auto traj = SplineTraj<smooth::SO3d, 3>::CreateFromInterval(0, 5, 0.5);

  ASSERT_TRUE(true);
}

TEST(Expr, Evaluate)
{
  using X = double;

  auto f_add = [](X & x, std::tuple<const X &, const X &> ys, MaybeRef<std::array<Eigen::MatrixXd, 2>> dx_dys) {
    x = std::get<0>(ys) + std::get<1>(ys);

    if (dx_dys.has_value()) {
      dx_dys->get()[0].setOnes(1, 1);
      dx_dys->get()[1].setOnes(1, 1);
    }
  };

  // build a tree
  std::shared_ptr<const ExprBase> a1 = std::make_shared<ConstantExpr<X>>(1.);
  std::shared_ptr<const ExprBase> a2 = std::make_shared<ConstantExpr<X>>(1.);
  std::shared_ptr<const ExprBase> a3 = std::make_shared<ConstantExpr<X>>(1.);
  std::shared_ptr<const ExprBase> a4 = std::make_shared<ConstantExpr<X>>(1.);

  // second layer
  auto b1 = std::make_shared<FunctionalExpr<X, std::tuple<X, X>>>(f_add, a1, a2);
  auto b2 = std::make_shared<FunctionalExpr<X, std::tuple<X, X>>>(f_add, a3, a4);

  // final layer
  auto c1 = std::make_shared<FunctionalExpr<X, std::tuple<X, X>>>(f_add, b1, b2);

  auto ys = recursive_evaluate(c1.get());

  ASSERT_TRUE(ys.contains(c1.get()));
  ASSERT_TRUE(ys.contains(b1.get()));
  ASSERT_TRUE(ys.contains(b2.get()));
  ASSERT_TRUE(ys.contains(a1.get()));
  ASSERT_TRUE(ys.contains(a2.get()));
  ASSERT_TRUE(ys.contains(a3.get()));
  ASSERT_TRUE(ys.contains(a4.get()));

  ASSERT_DOUBLE_EQ(std::any_cast<X>(ys[a1.get()]), 1.);
  ASSERT_DOUBLE_EQ(std::any_cast<X>(ys[a2.get()]), 1.);
  ASSERT_DOUBLE_EQ(std::any_cast<X>(ys[a3.get()]), 1.);
  ASSERT_DOUBLE_EQ(std::any_cast<X>(ys[a4.get()]), 1.);

  ASSERT_DOUBLE_EQ(std::any_cast<X>(ys[b1.get()]), 2.);
  ASSERT_DOUBLE_EQ(std::any_cast<X>(ys[b2.get()]), 2.);

  ASSERT_DOUBLE_EQ(std::any_cast<X>(ys[c1.get()]), 4.);
}
