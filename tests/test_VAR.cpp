// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/VAR/var_base.hpp>

using namespace smooth::calib;

TEST(VAR, EvalVarThrows)
{
  VarManager vm{};
  Var<Eigen::Vector2d> var;
  ASSERT_THROW(var(vm, 0., 0, 0), std::runtime_error);
}

TEST(VAR, EvalProduct)
{
  std::srand(5);

  VarManager vm{};

  Eigen::Vector2d val1 = Eigen::Vector2d::Random();
  Eigen::Vector2d val2 = Eigen::Vector2d::Random();

  const auto var1 = std::make_shared<Var<Eigen::Vector2d>>();
  const auto var2 = std::make_shared<Var<Eigen::Vector2d>>();
  const auto var3 = std::make_shared<Product<Eigen::Vector2d>>(var1, var2);

  vm.add_value(val1, *var1);
  vm.add_value(val2, *var2);

  auto val3 = var3->operator()(vm, 0., 0, 0);

  ASSERT_TRUE(val3.x.isApprox(val1 + val2));
}
