// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/VAR2/exprs/constant.hpp>
#include <smooth/calib/VAR2/exprs/functional.hpp>
#include <smooth/calib/VAR2/traversal.hpp>
#include <smooth/calib/VAR2/var.hpp>
#include <smooth/lie_groups.hpp>

using namespace smooth::calib;

class TreeAddTest : public ::testing::Test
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
    auto b1 = std::make_shared<FunctionalExpr<X, std::tuple<X, X>>>(f_add, a1, a2);
    auto b2 = std::make_shared<FunctionalExpr<X, std::tuple<X, X>>>(f_add, a3, a4);

    // final layer
    expr = std::make_shared<FunctionalExpr<X, std::tuple<X, X>>>(f_add, b1, b2);
  }

  std::shared_ptr<const ExprBase> expr;
};

TEST_F(TreeAddTest, Type) { ASSERT_EQ(expr->type(), ExprType::FIXED); }

TEST_F(TreeAddTest, CollectVars)
{
  auto vars = collect_variables(expr.get());
  ASSERT_TRUE(vars.empty());
}

TEST_F(TreeAddTest, RecursiveEval)
{
  ValueMap ys;
  recursive_evaluate(ys, {}, expr.get());

  ASSERT_TRUE(ys.contains(expr.get()));
  ASSERT_DOUBLE_EQ(std::any_cast<double>(ys[expr.get()]), 4.);
}
