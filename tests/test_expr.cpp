// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/VAR2/exprs/constant.hpp>
#include <smooth/calib/VAR2/exprs/functional.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>

#include "smooth/calib/VAR2/traversal.hpp"

using namespace smooth::calib;

TEST(Expr, ZeroExpr)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  ValueMap vals;

  auto expr = ConstantExpr<X>::Create(x);
  ASSERT_EQ(expr->type(), ExprType::FIXED);

  auto val = (*expr)(vals);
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

  std::shared_ptr<const ExprBase> y1_expr = ConstantExpr<Y1>::Create(Y1{1, 2});
  std::shared_ptr<const ExprBase> y2_expr = ConstantExpr<Y2>::Create(Y2{3, 4, 5});

  auto x_expr = FunctionalExpr<X, std::tuple<Y1, Y2>>::Create(f, y1_expr, y2_expr);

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

class ExprTreeTest : public ::testing::Test
{
protected:
  void SetUp() override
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
    auto a1 = ConstantExpr<X>::Create(1.);
    auto a2 = ConstantExpr<X>::Create(1.);
    auto a3 = ConstantExpr<X>::Create(1.);
    auto a4 = ConstantExpr<X>::Create(1.);

    // second layer
    auto b1 = FunctionalExpr<X, std::tuple<X, X>>::Create(f_add, a1, a2);
    auto b2 = FunctionalExpr<X, std::tuple<X, X>>::Create(f_add, a3, a4);

    // final layer
    expr = FunctionalExpr<X, std::tuple<X, X>>::Create(f_add, b1, b2);
  }

  std::shared_ptr<const ExprBase> expr;
};

TEST_F(ExprTreeTest, Type) { ASSERT_EQ(expr->type(), ExprType::FIXED); }

TEST_F(ExprTreeTest, CollectVars)
{
  auto vars = collect_variables(expr.get());
  ASSERT_TRUE(vars.empty());
}

TEST_F(ExprTreeTest, RecursiveEval)
{
  ValueMap ys;
  recursive_evaluate(ys, {}, expr.get());

  ASSERT_TRUE(ys.contains(expr.get()));
  ASSERT_DOUBLE_EQ(std::any_cast<double>(ys[expr.get()]), 4.);
}
