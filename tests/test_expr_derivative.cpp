// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>

#include "smooth/calib/algebra/exprs/constant_impl.hpp"
#include "smooth/calib/algebra/exprs/derivative.hpp"
#include "smooth/calib/algebra/exprs/var.hpp"

using namespace smooth::calib;

TEST(PartialExprDerivative, RowAdd)
{
  std::srand(5);

  for (bool sparse : {false, true}) {
    PartialExprDerivative pder(10, 8, sparse);
    ASSERT_EQ(pder.is_sparse(), sparse);
    pder.set_zero();

    Eigen::VectorXd r3 = Eigen::VectorXd::Random(8);
    Eigen::VectorXd r7 = Eigen::VectorXd::Random(8);

    pder.add_to_row(3, r3);
    pder.add_to_row(7, r3);
    pder.add_to_row(7, r7);

    Eigen::MatrixXd pder_gt = Eigen::MatrixXd::Zero(10, 8);
    pder_gt.row(3)          = r3;
    pder_gt.row(7)          = r3 + r7;

    ASSERT_TRUE(Eigen::MatrixXd(pder).isApprox(pder_gt));

    pder.set_zero();
    ASSERT_TRUE(Eigen::MatrixXd(pder).isApprox(Eigen::MatrixXd::Zero(10, 8)));
  }
}

TEST(PartialExprDerivative, Assign)
{
  PartialExprDerivative pder(10, 8, true);

  Eigen::MatrixXd val = Eigen::MatrixXd::Random(10, 8);

  pder = val;
  ASSERT_FALSE(pder.is_sparse());
  ASSERT_TRUE(Eigen::MatrixXd(pder).isApprox(val));

  pder += 2 * val;
  ASSERT_TRUE(Eigen::MatrixXd(pder).isApprox(3 * val));
}

TEST(ExprDerivative, Insert)
{
  ExprDerivative dx_das(6);

  ASSERT_TRUE(dx_das.empty());

  auto var1 = Var<Eigen::Vector2d>::Create();
  auto var2 = Var<Eigen::Vector3d>::Create();

  dx_das.wrt(var1.get(), false) = Eigen::MatrixXd::Random(6, 2);
  dx_das.wrt(var2.get(), true).add_to_row(2, Eigen::VectorXd::Random(3));

  ASSERT_EQ(dx_das.size(), 2);

  ASSERT_FALSE(dx_das.wrt(var1.get()).is_sparse());
  ASSERT_TRUE(dx_das.wrt(var2.get()).is_sparse());

  // set to zero without deallocation
  dx_das.set_zero(false);

  ASSERT_TRUE(Eigen::MatrixXd(dx_das.wrt(var1.get())).isApprox(Eigen::MatrixXd::Zero(6, 2)));
  ASSERT_TRUE(Eigen::MatrixXd(dx_das.wrt(var2.get())).isApprox(Eigen::MatrixXd::Zero(6, 3)));

  ASSERT_EQ(dx_das.size(), 2);
  ASSERT_EQ(dx_das.wrt(var1.get()).nnz_rows(), 6);
  ASSERT_EQ(dx_das.wrt(var2.get()).nnz_rows(), 1);

  // set to zero with deallocation
  dx_das.set_zero(true);

  ASSERT_TRUE(Eigen::MatrixXd(dx_das.wrt(var1.get())).isApprox(Eigen::MatrixXd::Zero(6, 2)));
  ASSERT_TRUE(Eigen::MatrixXd(dx_das.wrt(var2.get())).isApprox(Eigen::MatrixXd::Zero(6, 3)));

  ASSERT_EQ(dx_das.size(), 2);
  ASSERT_EQ(dx_das.wrt(var1.get()).nnz_rows(), 6);
  ASSERT_EQ(dx_das.wrt(var2.get()).nnz_rows(), 0);

  // remove all partial derivatives
  dx_das.clear();

  ASSERT_EQ(dx_das.size(), 0);
}

TEST(ExprDerivativeMap, ChainRule)
{
  auto var1  = Var<Eigen::Vector2d>::Create();
  auto expr1 = ConstantExpr<Eigen::Vector3d>::Create(Eigen::Vector3d::Zero());

  Eigen::MatrixXd dexpr1_dvar1  = Eigen::MatrixXd::Random(3, 2);
  Eigen::MatrixXd dexpr2_dexpr1 = Eigen::MatrixXd::Random(4, 3);

  ExprDerivativeMap map{};

  map.of(expr1.get()).wrt(var1.get()) = dexpr1_dvar1;

  ExprDerivative dexpr2(4);
  map.add_with_chain_rule(dexpr2, expr1.get(), dexpr2_dexpr1);

  ASSERT_TRUE(Eigen::MatrixXd{dexpr2.wrt(var1.get())}.isApprox(dexpr2_dexpr1 * dexpr1_dvar1));
}

TEST(ExprDerivativeMap, ChainRuleRow)
{
  auto var1  = Var<Eigen::Vector2d>::Create();
  auto expr1 = ConstantExpr<Eigen::Vector3d>::Create(Eigen::Vector3d::Zero());
  auto expr2 = ConstantExpr<Eigen::Vector4d>::Create(Eigen::Vector4d::Zero());

  Eigen::MatrixXd dexpr1_dvar1  = Eigen::MatrixXd::Random(3, 2);
  Eigen::VectorXd dexpr2_dexpr1 = Eigen::VectorXd::Random(3);

  ExprDerivativeMap map{};

  map.of(expr1.get()).wrt(var1.get()) = dexpr1_dvar1;

  ExprDerivative dexpr2(4);
  map.add_with_chain_rule_row(dexpr2, expr1.get(), 1, dexpr2_dexpr1);
  map.add_with_chain_rule_row(dexpr2, expr1.get(), 3, dexpr2_dexpr1);

  Eigen::MatrixXd dexpr2_dvar1_full = Eigen::MatrixXd::Zero(4, 2);
  dexpr2_dvar1_full.row(1)          = dexpr2_dexpr1.transpose() * dexpr1_dvar1;
  dexpr2_dvar1_full.row(3)          = dexpr2_dexpr1.transpose() * dexpr1_dvar1;

  ASSERT_TRUE(Eigen::MatrixXd{dexpr2.wrt(var1.get())}.isApprox(dexpr2_dvar1_full));
}

TEST(ExprDerivativeMap, ChainRuleRowWithFixedCoordinate)
{
  auto var = Var<Eigen::Vector3d>::Create();
  ExprDerivativeMap map;
  Eigen::MatrixXd seed(3, 2);
  seed << 1., 0., 0., 0., 0., 1.;
  map.of(var.get()).wrt(var.get()) = seed;

  ExprDerivative derivative(2);
  map.add_with_chain_rule_row(derivative, var.get(), 1, Eigen::Vector3d{2., 3., 4.});

  const auto & block = derivative.at(var.get());
  ASSERT_EQ(block.cols(), 2);
  Eigen::Matrix2d expected;
  expected << 0., 0., 2., 4.;
  EXPECT_TRUE(block.mat().isApprox(expected));
}
