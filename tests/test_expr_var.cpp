// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/VAR2/var.hpp>
#include <smooth/lie_groups.hpp>

using namespace smooth::calib;

TEST(ExprVar, Create)
{
  using X = Eigen::Vector2d;
  X prior_val{1, 2};

  auto var = Var<X>::Create(prior_val, Eigen::VectorXd{{1, 1}});

  ASSERT_EQ(var->type(), ExprType::VARIABLE);

  VarBase * baseptr        = var.get();
  const VarBase * cbaseptr = var.get();

  ASSERT_TRUE(baseptr->prior_val<X>().isApprox(prior_val));
  ASSERT_TRUE(cbaseptr->prior_val<X>().isApprox(prior_val));
}
