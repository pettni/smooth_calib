// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/expr/var.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>

using namespace smooth;
using namespace smooth::calib;

namespace {

TEST(Residual2, Prior)
{
  using X = Eigen::Vector2d;
  X prior_val{1, 2};

  auto var = Var<X>::Create(prior_val, Eigen::VectorXd{{1, 0.5}});

  PriorResidual<X> prior(var);

  ValueMap ys;
  ys[var.get()] = Eigen::Vector2d{2, 1};

  const auto val = prior(ys);
  std::cout << val << std::endl;
  ASSERT_TRUE(val.isApprox(Eigen::Vector2d{1, -2}));
}

}  // namespace
