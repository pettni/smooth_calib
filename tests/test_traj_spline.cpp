// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <cmath>

#include <gtest/gtest.h>
#include <smooth/diff.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>
#include <smooth/spline/bspline.hpp>

#include "smooth/calib/algebra/trajs/spline_impl.hpp"
#include "smooth/calib/algebra/traversal.hpp"

using namespace smooth::calib;

TEST(TrajSpline, LastRepresentableTime)
{
  constexpr std::size_t K = 3;
  const auto spline       = SplineTraj<smooth::SO3d, K>::CreateFromKnots(0., 0.1, K + 17);
  const auto [tmin, tmax] = spline->tlim();
  const double t          = std::nextafter(tmax, tmin);
  const auto time         = Var<double>::Create(t);
  const auto pose         = spline->x(time);

  ValueMap values;
  values.emplace(time.get(), t);
  const auto deps = pose->dynamic_deps(values);
  ASSERT_EQ(deps.size(), K + 1);
  for (std::size_t i = 0; i <= K; ++i) { EXPECT_EQ(deps[i], spline->knots()[16 + i].get()); }
  EXPECT_TRUE(evaluate(*pose).isApprox(smooth::SO3d::Identity()));
  EXPECT_THROW(evaluate(*spline->x_const(tmax)), std::invalid_argument);
}

TEST(TrajSpline, Val)
{
  // create spline and evaluate at t=1
  auto my_spline   = SplineTraj<smooth::SO3d, 5>::CreateFromInterval(0, 5, 0.5);
  auto my_spline_x = my_spline->x_const(1.);

  // check number of deps
  ASSERT_EQ(my_spline_x->dynamic_deps_all().size(), 5 * 2 + 6);
  ASSERT_EQ(my_spline_x->static_deps().size(), 1);

  // check deps are not nullptr
  for (auto x : my_spline_x->dynamic_deps_all()) { ASSERT_NE(x, nullptr); }
  for (auto x : my_spline_x->static_deps()) { ASSERT_NE(x, nullptr); }

  // set values of variables and evaluate
  auto x_eval = evaluate(*my_spline_x);

  ASSERT_TRUE(x_eval.isApprox(smooth::SO3d::Identity()));
}

TEST(TrajSpline, Vel)
{
  // create spline and evaluate at t=1
  auto my_spline   = SplineTraj<smooth::SO3d, 5>::CreateFromInterval(0, 5, 0.5);
  auto my_spline_v = my_spline->v_const(1.);

  // check number of deps
  ASSERT_EQ(my_spline_v->dynamic_deps_all().size(), 5 * 2 + 6);
  ASSERT_EQ(my_spline_v->static_deps().size(), 1);

  // check deps are not nullptr
  for (auto x : my_spline_v->dynamic_deps_all()) { ASSERT_NE(x, nullptr); }
  for (auto x : my_spline_v->static_deps()) { ASSERT_NE(x, nullptr); }

  // set values of variables and evaluate
  auto v_eval = evaluate(*my_spline_v);

  ASSERT_TRUE(v_eval.isApprox(Eigen::VectorXd::Zero(3)));
}

class TrajSplineKnot : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::srand(5);
    // random elements
    std::generate_n(std::back_inserter(knots), 6, [] { return smooth::SO3d::Random(); });

    // variables with priors from 'knots'
    std::transform(knots.begin(), knots.end(), std::back_inserter(knot_vars), [](const auto & x) {
      return Var<smooth::SO3d>::Create(x);
    });
    expr = SplineTraj<smooth::SO3d, 3>::CreateFromExpr(0, dt, knot_vars);
  }

  double dt = 0.5;

  std::vector<smooth::SO3d> knots;
  std::vector<std::shared_ptr<const Expr<smooth::SO3d>>> knot_vars;

  std::shared_ptr<Traj<smooth::SO3d>> expr;
};

TEST_F(TrajSplineKnot, DerVal)
{
  const double t_eval = 0.75;
  auto t_expr         = Var<double>::Create(t_eval);

  // expression for 'x'
  auto spline_x          = expr->x(t_expr);
  const auto [x, dx_das] = evaluate_der(*spline_x);

  // evaluate a regular spline at the same control points
  auto f_eval = [dt = dt, t_eval = t_eval](const auto & xs) -> smooth::SO3d {
    return smooth::BSpline<3, smooth::SO3d>(0, dt, xs)(t_eval);
  };
  auto [x_n, dx_das_n] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_eval, smooth::wrt(knots));

  // check that time derivative is equal to velocity
  smooth::BSpline<3, smooth::SO3d> spl(0, dt, knots);
  Eigen::Vector3d vel, acc, jer;
  spl(t_eval, vel, acc);
  auto dx_dt = dx_das.at(t_expr.get());
  ASSERT_TRUE(dx_dt.mat().isApprox(vel));

  // check that value and derivatives agree
  ASSERT_TRUE(x.isApprox(x_n));
  for (auto i = 0u; i < 6; ++i) {
    auto * varptr           = dynamic_cast<const VarBase *>(knot_vars[i].get());
    Eigen::MatrixXd dx_da_n = dx_das_n.middleCols<3>(3 * i);
    if (dx_das.contains(varptr)) {
      ASSERT_TRUE(Eigen::MatrixXd(dx_das.at(varptr)).isApprox(dx_da_n, 1e-5));
    } else {
      ASSERT_LE(dx_da_n.cwiseAbs().maxCoeff(), 1e-5);
    }
  }
}

TEST_F(TrajSplineKnot, TimeDerivatives)
{
  constexpr double t = 0.75, h = 1e-6;
  const auto time               = Var<double>::Create(t);
  const auto [velocity, dv]     = evaluate_der(*expr->v(time));
  const auto [acceleration, da] = evaluate_der(*expr->a(time));

  const smooth::BSpline<3, smooth::SO3d> reference(0., dt, knots);
  Eigen::Vector3d vm, vp, am, ap;
  reference(t - h, vm, am);
  reference(t + h, vp, ap);
  EXPECT_TRUE(velocity.isApprox(evaluate(*expr->v_const(t))));
  EXPECT_TRUE(acceleration.isApprox(evaluate(*expr->a_const(t))));
  EXPECT_TRUE(dv.at(time.get()).mat().isApprox((vp - vm) / (2 * h), 1e-6));
  EXPECT_TRUE(da.at(time.get()).mat().isApprox((ap - am) / (2 * h), 1e-6));
  EXPECT_TRUE(evaluate(*expr->j_const(t)).isApprox((ap - am) / (2 * h), 1e-6));
}

TEST_F(TrajSplineKnot, DerAcc)
{
  double t_eval = 0.75;

  // expression for 'acc'
  auto spline_acc          = expr->a_const(t_eval);
  const auto [acc, da_das] = evaluate_der(*spline_acc);

  // evaluate a regular spline at the same control points
  auto f_eval = [dt = dt, t_eval = t_eval](const auto & xs) -> smooth::Tangent<smooth::SO3d> {
    smooth::Tangent<smooth::SO3d> v, a;
    smooth::BSpline<3, smooth::SO3d>(0, dt, xs)(t_eval, v, a);
    return a;
  };
  auto [acc_n, dacc_das_n] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_eval, smooth::wrt(knots));

  // check that value and derivatives agree
  ASSERT_TRUE(acc.isApprox(acc_n));
  for (auto i = 0u; i < 6; ++i) {
    auto * varptr             = dynamic_cast<const VarBase *>(knot_vars[i].get());
    Eigen::MatrixXd dacc_da_n = dacc_das_n.middleCols<3>(3 * i);
    if (da_das.contains(varptr)) {
      ASSERT_TRUE(da_das.at(varptr).mat().isApprox(dacc_da_n, 1e-5));
    } else {
      ASSERT_LE(dacc_da_n.cwiseAbs().maxCoeff(), 1e-5);
    }
  }
}

TEST(TrajSpline, ExpressionLifetime)
{
  auto spline = SplineTraj<smooth::SO3d, 5>::CreateFromInterval(0, 5, 0.5);
  std::weak_ptr<Traj<smooth::SO3d>> owner = spline;
  auto pose = spline->x_const(1.);
  EXPECT_EQ(pose, spline->x_const(1.));
  spline.reset();
  EXPECT_TRUE(evaluate(*pose).isApprox(smooth::SO3d::Identity()));
  pose.reset();
  EXPECT_TRUE(owner.expired());
}

TEST(TrajSpline, ReleaseUnusedExpressions)
{
  auto spline = SplineTraj<smooth::SO3d, 5>::CreateFromInterval(0, 5, 0.5);
  std::weak_ptr<const Expr<double>> time;
  {
    auto t = Var<double>::Create(1.);
    time = t;
    auto v = spline->v(t);
    EXPECT_EQ(v, spline->v(t));
    spline->a(t);
    spline->j(t);
  }
  EXPECT_TRUE(time.expired());
}
