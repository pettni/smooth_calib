// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/lie_groups.hpp>

#include "smooth/calib/algebra/exprs/var.hpp"

using namespace smooth::calib;

TEST(ExprVar, Create)
{
  using X = Eigen::Vector2d;
  X prior_val{1, 2};

  auto var = Var<X>::Create(prior_val, Eigen::VectorXd{{1, 1}});

  VarBase * baseptr        = var.get();
  const VarBase * cbaseptr = var.get();

  ASSERT_TRUE(baseptr->prior_val<X>().isApprox(prior_val));
  ASSERT_TRUE(cbaseptr->prior_val<X>().isApprox(prior_val));
}
