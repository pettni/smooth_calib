// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/VAR2/expr.hpp>
#include <smooth/calib/VAR2/product_traj.hpp>
#include <smooth/calib/VAR2/spline_traj.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>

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

  auto expr2 = traj->x(1.);
  auto val   = (*expr2)(vals);
  ASSERT_TRUE(val.isApprox(x));
}

TEST(Traj, ProdTraj)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  auto expr1 = std::make_shared<ConstantExpr<X>>(x);
  auto expr2 = std::make_shared<ConstantExpr<X>>(x);

  std::shared_ptr<const Traj<X>> traj1 = std::make_shared<ConstantTraj<X>>(expr1);
  std::shared_ptr<const Traj<X>> traj2 = std::make_shared<ConstantTraj<X>>(expr2);

  auto ptraj = std::make_shared<ProductTraj<X>>(traj1, traj2);

  auto x_at_1 = ptraj->x(1.);
  auto v_at_1 = ptraj->v(1.);

  ValueMap vals;
  vals[expr1.get()] = X{2, 3};
  vals[expr2.get()] = X{3, 2};

  ASSERT_TRUE((*x_at_1)(vals).isApprox(X{5, 5}));
}

TEST(Traj, SplineTraj)
{
  auto traj = SplineTraj<smooth::SO3d, 3>::CreateFromInterval(0, 5, 0.5);

  ASSERT_TRUE(true);
}
