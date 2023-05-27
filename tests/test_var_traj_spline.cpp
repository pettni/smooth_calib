// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/VAR2/trajs/spline.hpp>
#include <smooth/diff.hpp>
#include <smooth/lie_groups.hpp>
#include <smooth/so3.hpp>
#include <smooth/spline/bspline.hpp>

#include "smooth/calib/VAR2/traversal.hpp"

using namespace smooth::calib;

TEST(VarTrajSpline, Val)
{
  // create spline and evaluate at t=1
  auto my_spline   = SplineTraj<smooth::SO3d, 5>::CreateFromInterval(0, 5, 0.5);
  auto my_spline_x = my_spline->x_const(1.);

  // check type
  ASSERT_EQ(my_spline_x->type(), ExprType::DERIVED);

  // check number of deps
  ASSERT_EQ(my_spline_x->dynamic_deps_all().size(), 5 * 2 + 6);
  ASSERT_EQ(my_spline_x->static_deps().size(), 1);

  // check deps are not nullptr
  for (auto x : my_spline_x->dynamic_deps_all()) { ASSERT_NE(x, nullptr); }
  for (auto x : my_spline_x->static_deps()) { ASSERT_NE(x, nullptr); }

  // set values of variables and evaluate
  auto vars          = collect_variables(my_spline_x.get());
  auto [ys, dys_das] = initialize_variables(vars);
  auto x_eval        = recursive_evaluate(ys, {}, my_spline_x);

  ASSERT_TRUE(x_eval.isApprox(smooth::SO3d::Identity()));
}

TEST(VarTrajSpline, Vel)
{
  // create spline and evaluate at t=1
  auto my_spline   = SplineTraj<smooth::SO3d, 5>::CreateFromInterval(0, 5, 0.5);
  auto my_spline_v = my_spline->v_const(1.);

  // check type
  ASSERT_EQ(my_spline_v->type(), ExprType::DERIVED);

  // check number of deps
  ASSERT_EQ(my_spline_v->dynamic_deps_all().size(), 5 * 2 + 6);
  ASSERT_EQ(my_spline_v->static_deps().size(), 1);

  // check deps are not nullptr
  for (auto x : my_spline_v->dynamic_deps_all()) { ASSERT_NE(x, nullptr); }
  for (auto x : my_spline_v->static_deps()) { ASSERT_NE(x, nullptr); }

  // set values of variables and evaluate
  auto vars          = collect_variables(my_spline_v.get());
  auto [ys, dys_das] = initialize_variables(vars);
  auto v_eval        = recursive_evaluate(ys, {}, my_spline_v);

  ASSERT_TRUE(v_eval.isApprox(Eigen::VectorXd::Zero(3)));
}

class VarTrajSplineKnot : public ::testing::Test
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
    spline_expr = SplineTraj<smooth::SO3d, 3>::CreateFromExpr(0, dt, knot_vars);
  }

  double dt = 0.5;

  std::vector<smooth::SO3d> knots;
  std::vector<std::shared_ptr<const Expr<smooth::SO3d>>> knot_vars;

  std::shared_ptr<SplineTraj<smooth::SO3d, 3>> spline_expr;
};

TEST_F(VarTrajSplineKnot, DerVal)
{
  const double t_eval = 0.75;
  auto t_expr         = Var<double>::Create(t_eval);

  // expression for 'x'
  auto spline_x = spline_expr->x(t_expr);

  // evaluate expression and its derivatives
  auto vars          = collect_variables(spline_x.get());
  auto [ys, dys_das] = initialize_variables(vars);
  recursive_evaluate(ys, dys_das, spline_x);

  auto x_eval = std::any_cast<smooth::SO3d>(ys.at(spline_x.get()));
  auto dx_das = dys_das.at(spline_x.get());

  // evaluate a regular spline at the same control points
  auto f_eval = [dt = dt, t_eval = t_eval](const auto & xs) -> smooth::SO3d {
    return smooth::BSpline<3, smooth::SO3d>(0, dt, xs)(t_eval);
  };
  auto [x_n, dx_das_n] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_eval, smooth::wrt(knots));

  // check that time derivative is equal to velocity
  smooth::BSpline<3, smooth::SO3d> spl(0, dt, knots);
  Eigen::Vector3d vel, acc, jer;
  spl(t_eval, vel, acc);
  auto dx_dt = dx_das[t_expr.get()];
  ASSERT_TRUE(dx_dt.isApprox(vel));

  // check that value and derivatives agree
  ASSERT_TRUE(x_eval.isApprox(x_n));
  for (auto i = 0u; i < 6; ++i) {
    auto * varptr           = dynamic_cast<const VarBase *>(knot_vars[i].get());
    Eigen::MatrixXd dx_da_n = dx_das_n.middleCols<3>(3 * i);
    if (dx_das.contains(varptr)) {
      ASSERT_TRUE(dx_das[varptr].isApprox(dx_da_n, 1e-5));
    } else {
      ASSERT_LE(dx_da_n.cwiseAbs().maxCoeff(), 1e-5);
    }
  }
}

TEST_F(VarTrajSplineKnot, DerAcc)
{
  double t_eval = 0.75;

  // expression for 'acc'
  auto spline_acc = spline_expr->a_const(t_eval);

  // evaluate expression and its derivatives
  auto vars          = collect_variables(spline_acc.get());
  auto [ys, dys_das] = initialize_variables(vars);
  recursive_evaluate(ys, dys_das, spline_acc);

  auto acc    = std::any_cast<smooth::Tangent<smooth::SO3d>>(ys.at(spline_acc.get()));
  auto da_das = dys_das.at(spline_acc.get());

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
      ASSERT_TRUE(da_das[varptr].isApprox(dacc_da_n, 1e-5));
    } else {
      ASSERT_LE(dacc_da_n.cwiseAbs().maxCoeff(), 1e-5);
    }
  }
}
