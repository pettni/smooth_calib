// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <fmt/ostream.h>
#include <gtest/gtest.h>
#include <smooth/bundle.hpp>
#include <smooth/calib/expr/trajs/constant.hpp>
#include <smooth/calib/expr/var.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/calib/residuals/rate.hpp>
#include <smooth/diff.hpp>

#include "smooth/calib/expr/trajs/spline.hpp"
#include "smooth/calib/expr/traversal.hpp"

using namespace smooth;
using namespace smooth::calib;

namespace {

ValueMap seed_map(const std::vector<const ExprBase *> & vars, const auto & tpl)
{
  ValueMap map;
  utils::static_for<std::tuple_size_v<std::decay_t<decltype(tpl)>>>([&](auto i) { map[vars[i]] = std::get<i>(tpl); });
  return map;
}

template<LieGroup... Ys>
auto get_evaluator(const Residual & res, const std::vector<const ExprBase *> & vars)
{
  return [expr_ptr = dynamic_cast<const ExprBase *>(&res), vars = vars](const Ys &... ys) -> Eigen::VectorXd {
    auto tpl     = std::forward_as_tuple(ys...);
    ValueMap map = seed_map(vars, tpl);
    recursive_evaluate(map, std::nullopt, std::views::single(expr_ptr));
    return std::any_cast<Eigen::VectorXd>(map.at(expr_ptr));
  };
}

// Hack to get small random doubles (to not get times that are out of bounds)
template<LieGroup X>
X get_random()
{
  if constexpr (std::is_same_v<X, double>) {
    return 0.1 + 0.001 * smooth::Random<X>();
  } else {
    return smooth::Random<X>();
  }
}

template<LieGroup... Ys>
void check_residual_derivatives(const Residual & res, const std::vector<const ExprBase *> & vars)
{
  // create random values
  std::tuple values(get_random<Ys>()...);

  // evaluate analytical
  ValueMap ys                    = seed_map(vars, values);
  const auto [val_a, dval_dys_a] = evaluate_der(res, ys);

  // evaluate numerical derivatives here
  auto evaluator                 = get_evaluator<Ys...>(res, vars);
  const auto [val_n, dval_dys_n] = diff::dr<1, diff::Type::Numerical>(evaluator, values);

  ASSERT_TRUE(val_a.isApprox(val_n));

  for (auto i = 0u, beg = 0u; i < vars.size(); ++i) {
    const Eigen::MatrixXd dval_dyi_a = dval_dys_a.at(dynamic_cast<const VarBase *>(vars[i]));
    const Eigen::MatrixXd dval_dyi_n = dval_dys_n.middleCols(beg, vars[i]->dof());
    beg += static_cast<unsigned int>(vars[i]->dof());
    ASSERT_TRUE(dval_dyi_a.isApprox(dval_dyi_n, 1e-5));
  }
}

TEST(Residual2, Rate)
{
  auto t_WS_var              = Var<double>::Create(0.1);
  auto bias_var              = Var<Vec3d>::Create(0.01 * Vec3d::Random());
  auto scaling_var           = Var<Vec3d>::Create(0.01 * Vec3d::Random());
  auto cross_sensitivity_var = Var<Vec6d>::Create(0.01 * Vec6d::Random());

  std::vector<std::shared_ptr<const Expr<SE3d>>> knot_vars;
  std::generate_n(std::back_inserter(knot_vars), 4, []() { return Var<SE3d>::Create(SE3d::Random()); });
  auto spline = SplineTraj<SE3d, 3>::CreateFromExpr(0, 0.5, knot_vars);

  std::shared_ptr<Gyro> gyro = std::make_shared<Gyro>();
  gyro->t_WS_                = ConstantTraj<double>::CreateFromExpr(t_WS_var);
  gyro->P_WS_                = spline;
  gyro->bias_                = ConstantTraj<Vec3d>::CreateFromExpr(bias_var);
  gyro->scaling_             = ConstantTraj<Vec3d>::CreateFromExpr(scaling_var);
  gyro->cross_sensitivity_   = ConstantTraj<Vec6d>::CreateFromExpr(cross_sensitivity_var);

  RateResidual rres(gyro, 0.1, {1, 2, 3});

  std::vector<const ExprBase *> vars;
  vars.push_back(t_WS_var.get());
  vars.push_back(bias_var.get());
  vars.push_back(scaling_var.get());
  vars.push_back(cross_sensitivity_var.get());
  vars.push_back(knot_vars[0].get());
  vars.push_back(knot_vars[1].get());
  vars.push_back(knot_vars[2].get());
  vars.push_back(knot_vars[3].get());

  check_residual_derivatives<double, Vec3d, Vec3d, Vec6d, SE3d, SE3d, SE3d, SE3d>(rres, vars);
}

TEST(Residual2, Prior)
{
  using X = Eigen::Vector2d;

  X prior_val{1, 2};
  auto var = Var<X>::Create(prior_val, Eigen::VectorXd{{1, 0.5}});

  PriorResidual<X> prior(var);

  // check derivative
  std::vector<const ExprBase *> vars;
  vars.push_back(var.get());
  check_residual_derivatives<X>(prior, vars);

  // verify value
  ValueMap ys;
  ys[var.get()]  = Eigen::Vector2d{2, 1};
  const auto val = prior(ys);
  ASSERT_TRUE(val.isApprox(Eigen::Vector2d{1, -2}));
}

}  // namespace
