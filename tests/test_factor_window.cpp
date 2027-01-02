// Copyright (C) 2027 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/algebra/exprs/product.hpp>
#include <smooth/calib/factor_window.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>

using namespace smooth;
using namespace smooth::calib;

namespace {
using ScalarVar = std::shared_ptr<Var<double>>;
FactorGroup observe(const ScalarVar & x, double measurement)
{ return {{std::make_shared<PriorResidual<double>>(x, measurement, MatXd::Identity(1, 1))}, {x}}; }
double read_value(const FactorWindow & window, const ScalarVar & x)
{ return window.values().at(x.get()).get<double>(); }
}  // namespace

TEST(FactorWindow, AccumulateOnce)
{
  auto x = Var<double>::Create(1.);
  for (std::size_t limit : {0u, 1u, 3u}) {
    FactorWindow window(limit);
    for (std::size_t i = 1; i <= 12; ++i) {
      double n          = static_cast<double>(i);
      const double norm = window.append(observe(x, n));
      EXPECT_NEAR(read_value(window, x), (n + 1) / 2., 1e-6);
      EXPECT_NEAR(norm * norm + window.constant_squared_norm(), n * (n * n - 1) / 12., 1e-7);
      EXPECT_EQ(window.size(), limit ? std::min(i, limit) : i);
    }
  }
  EXPECT_EQ(x->prior_val(), 1.);
}

TEST(FactorWindow, ReleaseRetiredGraphAndPreserveSharedInformation)
{
  FactorWindow window(1);
  auto y = Var<double>::Create();
  std::weak_ptr<Var<double>> old;
  std::weak_ptr<const Residual> retired;
  {
    auto x       = Var<double>::Create();
    old          = x;
    auto sum     = ProductExpr<double>::Create(x, y);
    auto factors = observe(x, 1.);
    retired      = factors.factors.front();
    factors.factors.push_back(std::make_shared<PriorResidual<double>>(sum, 5., MatXd::Identity(1, 1)));
    factors.variables.push_back(y);
    window.append(std::move(factors));
  }
  EXPECT_FALSE(old.expired());
  window.append(observe(y, 1.));
  EXPECT_TRUE(old.expired());
  EXPECT_TRUE(retired.expired());
  // Eliminating x leaves (y-4)^2 / 2. The new term contributes (y-1)^2.
  EXPECT_NEAR(read_value(window, y), 2., 1e-6);
  EXPECT_EQ(window.values().size(), 1u);
}

TEST(FactorWindow, PersistentCalibrationAcrossGaps)
{
  auto calibration = Var<double>::Create();
  FactorWindow window(1, {calibration});
  window.append(observe(calibration, 2.));
  for (int i = 0; i < 8; ++i) {
    auto transient = Var<double>::Create();
    window.append(observe(transient, -1.));
    EXPECT_NEAR(read_value(window, calibration), 2., 1e-6);
    EXPECT_EQ(window.values().size(), 2u);
  }
  window.append(observe(calibration, 6.));
  EXPECT_NEAR(read_value(window, calibration), 4., 1e-6);
}

TEST(FactorWindow, FailureDoesNotAdvanceHistory)
{
  FactorWindow window(1);
  auto x     = Var<double>::Create(0.);
  auto first = observe(x, 1.);
  window.append(first);
  EXPECT_THROW(window.append(first), std::invalid_argument);
  auto bad = observe(x, 3.);
  bad.variables.clear();
  EXPECT_THROW(window.append(bad), std::invalid_argument);
  x->prior_std()[0] = -1.;
  EXPECT_THROW(window.append(observe(x, 3.)), std::logic_error);
  x->prior_std()[0] = 1.;
  EXPECT_THROW(window.append(observe(x, std::numeric_limits<double>::quiet_NaN())), std::runtime_error);
  EXPECT_EQ(window.size(), 1u);
  EXPECT_NEAR(read_value(window, x), 1., 1e-6);
  window.append(observe(x, 3.));
  EXPECT_NEAR(read_value(window, x), 2., 1e-6);
}

TEST(FactorWindow, FixedOnly)
{
  auto x = Var<double>::CreateFixed(2.);
  FactorWindow window(1);
  auto group = observe(x, 5.);
  group.variables.clear();
  EXPECT_DOUBLE_EQ(window.append(group), 3.);
  EXPECT_DOUBLE_EQ(window.append(observe(x, 1.)), 1.);
  EXPECT_DOUBLE_EQ(window.constant_squared_norm(), 9.);
}

TEST(FactorWindow, PreserveUnconstrainedPersistentEstimateWithoutAddingInformation)
{
  auto calibration = Var<double>::Create(), transient = Var<double>::Create();
  FactorWindow window(1, {calibration});
  auto sum = ProductExpr<double>::Create(transient, calibration);
  window.append({{std::make_shared<PriorResidual<double>>(sum, 4., MatXd::Identity(1, 1))}, {transient, calibration}});
  const double previous = read_value(window, calibration);
  EXPECT_GT(previous, 0.);
  window.append(observe(Var<double>::Create(), -2.));
  EXPECT_DOUBLE_EQ(read_value(window, calibration), previous);
  window.append(observe(calibration, 6.));
  EXPECT_NEAR(read_value(window, calibration), 6., 1e-7);
}

TEST(FactorWindow, RejectOverflowBeforeAdvancing)
{
  auto x = Var<double>::CreateFixed(0.);
  FactorWindow window(1);
  window.append(observe(x, 1e154));
  window.append(observe(x, 1e154));
  EXPECT_THROW(window.append(observe(x, 0.)), std::overflow_error);
  EXPECT_EQ(window.size(), 1u);
  EXPECT_TRUE(std::isfinite(window.constant_squared_norm()));
}

TEST(ProblemState, RemapsSharedVariablesAndChecksLayout)
{
  auto a = Var<double>::Create(), b = Var<double>::Create(), c = Var<double>::Create(3.);
  using Factors = std::vector<std::shared_ptr<const Residual>>;
  Problem p(Factors{observe(a, 0.).factors.front(), observe(b, 0.).factors.front()});
  auto x = p.x0();
  for (std::size_t i = 0; i < x.size(); ++i) {
    x[i] = smooth::rplus(x[i], VecXd::Constant(1, &p.variable(i) == b.get() ? 2. : 1.));
  }
  const auto state = p.snapshot(x);
  Problem q(Factors{observe(b, 0.).factors.front(), observe(c, 0.).factors.front()});
  auto start        = q.x0(state);
  const auto values = q.value_map(start);
  EXPECT_EQ(values.at(b.get()).get<double>(), 2.);
  EXPECT_EQ(values.at(c.get()).get<double>(), 3.);
  EXPECT_FALSE(values.contains(a.get()));
  x.pop_back();
  EXPECT_THROW(p.snapshot(x), std::invalid_argument);
  b->prior_std()[0] = -1.;
  Problem changed(observe(b, 0.).factors);
  EXPECT_THROW(changed.x0(state), std::logic_error);
}

TEST(FactorWindow, DisconnectedEvictionKeepsNonlinearPriorAtOriginalAnchor)
{
  auto pose              = Var<SE3d>::Create(SE3d::Identity());
  const auto measurement = [&](const SE3d & target) {
    return FactorGroup{{std::make_shared<PriorResidual<SE3d>>(pose, target, Mat6d::Identity())}, {pose}};
  };
  FactorWindow growing, recent(2, {pose});
  for (auto * window : {&growing, &recent}) {
    window->append(measurement(SE3d::Identity()));
    window->append(observe(Var<double>::Create(), 0.));
    // The identity prior is exact at its original anchor. The second pose
    // moves the estimate before the disconnected scalar leaves.
    window->append(measurement(SE3d(SO3d::rot_x(.8), Vec3d{.5, .2, 0.})));
    window->append(measurement(SE3d(SO3d::rot_y(.7), Vec3d{0., .4, -.1})));
  }
  const auto & a = growing.values().at(pose.get()).get<SE3d>();
  const auto & b = recent.values().at(pose.get()).get<SE3d>();
  EXPECT_LT((a.inverse() * b).log().norm(), 1e-6);
}
