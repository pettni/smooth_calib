// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/spline_var.hpp>

using namespace smooth;
using namespace smooth::calib;

TEST(SplineVar, Create)
{
  SplineVar<Vec2d, 3> test3(1, 10, 2);
  ASSERT_EQ(test3.t_min(), 1);
  ASSERT_EQ(test3.t_max(), 11);

  SplineVar<Vec2d, 5> test5(1, 10, 2);
  ASSERT_EQ(test5.t_min(), 1);
  ASSERT_EQ(test5.t_max(), 11);
}

TEST(SplineVar, InitializeEval)
{
  SplineVar<Vec2d, 3> splvar(1, 10, 2);
  splvar.initialize([](double) -> Vec2d { return Vec2d{1, 2}; });
  ASSERT_TRUE(splvar.atomic_vars()[0].prior_val().isApprox(Vec2d{1, 2}, 1e-10));

  std::vector<Vec2d> xs(splvar.n_knots(), Vec2d{3, 4});

  for (double t = splvar.t_min(); t < splvar.t_max(); t += 0.1) {
    Vec2d v, a, j;
    Vec2d x = splvar(xs, t, v, a, j);
    ASSERT_TRUE(x.isApprox(Vec2d{3, 4}, 1e-10));
    ASSERT_TRUE(v.isApprox(Vec2d{0, 0}, 1e-10));
    ASSERT_TRUE(a.isApprox(Vec2d{0, 0}, 1e-10));
    ASSERT_TRUE(j.isApprox(Vec2d{0, 0}, 1e-10));
  }
}
