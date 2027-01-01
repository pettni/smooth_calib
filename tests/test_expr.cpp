// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <ranges>

#include <gtest/gtest.h>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>

#include "smooth/calib/algebra/exprs/constant.hpp"
#include "smooth/calib/algebra/exprs/functional_impl.hpp"
#include "smooth/calib/algebra/exprs/product.hpp"
#include "smooth/calib/algebra/traversal.hpp"

using namespace smooth::calib;

TEST(Expr, ZeroExpr)
{
  using X = Eigen::Vector2d;
  X x{1, 2};

  ValueMap vals;

  auto expr = ConstantExpr<X>::Create(x);
  auto val  = (*expr)(vals);
  ASSERT_TRUE(val.isApprox(x));
}

TEST(Expr, ProductWithIdentity)
{
  using X = Eigen::Vector2d;
  const X x{1., 2.};
  const auto value    = ConstantExpr<X>::Create(x);
  const auto identity = gIdentityExpr<X>();
  const auto product  = ProductExpr<X>::Create(value, identity);

  ValueMap vals;
  vals.emplace(value.get(), (*value)(vals));
  vals.emplace(identity.get(), (*identity)(vals));
  EXPECT_TRUE((*product)(vals).isApprox(x));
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
  ders.of(y1_expr.get()).set_zero();
  ders.of(y2_expr.get()).set_zero();

  static_assert(std::is_same_v<decltype((*x_expr)(vals)), double>);

  vals.emplace(y1_expr.get(), Y1{1, 2});
  vals.emplace(y2_expr.get(), Y2{3, 4, 5});

  const auto [x0, dx0] = (*x_expr)(vals, ders);
  ASSERT_DOUBLE_EQ(x0, 15);
  ASSERT_TRUE(dx0.empty());

  vals.at(y1_expr.get()).get<Y1>() = Y1{11, 12};
  vals.at(y2_expr.get()).get<Y2>() = Y2{3, 4, 5};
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
    a1->set_name("a1");
    auto a2 = ConstantExpr<X>::Create(1.);
    a2->set_name("a2");
    auto a3 = ConstantExpr<X>::Create(1.);
    a3->set_name("a3");
    auto a4 = ConstantExpr<X>::Create(1.);
    a4->set_name("a4");

    // second layer
    auto b1 = FunctionalExpr<X, std::tuple<X, X>>::Create(f_add, a1, a2);
    b1->set_name("b1");
    auto b2 = FunctionalExpr<X, std::tuple<X, X>>::Create(f_add, a3, a4);
    b2->set_name("b2");

    // final layer
    expr = FunctionalExpr<X, std::tuple<X, X>>::Create(f_add, b1, b2);
    expr->set_name("expr");
  }

  std::shared_ptr<const ExprBase> expr;
};

TEST_F(ExprTreeTest, CollectVars)
{
  auto vars = collect_variables(std::ranges::single_view{expr.get()});
  ASSERT_TRUE(vars.empty());
}

TEST_F(ExprTreeTest, RecursiveEval)
{
  ValueMap ys;
  evaluate(*expr, ys);
  ASSERT_TRUE(ys.contains(expr.get()));
  ASSERT_DOUBLE_EQ(ys[expr.get()].get<double>(), 4.);
}

TEST_F(ExprTreeTest, Graph)
{
  const auto graph = render_graph(std::ranges::single_view{expr.get()});
  ASSERT_GE(graph.size(), 0);
}
