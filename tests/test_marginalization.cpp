// Copyright (C) 2027 Petter Nilsson. MIT License.

#include <numbers>

#include <gtest/gtest.h>
#include <smooth/calib/factor_window.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>
#include <smooth/manifolds/vector.hpp>

using namespace smooth;
using namespace smooth::calib;

namespace {
using ScalarVar = std::shared_ptr<Var<double>>;
using Factors   = std::vector<std::shared_ptr<Residual>>;

class Linear final : public Residual
{
public:
  Linear(std::vector<ScalarVar> vars, MatXd A, VecXd b) : m_vars(std::move(vars)), m_A(std::move(A)), m_b(std::move(b))
  {
    for (const auto & v : m_vars) register_static_dep(v);
  }
  Eigen::Index dof() const override { return m_b.size(); }
  void eval_impl(VecXd & r, MaybeRef<Der> dr, const ValueMap & ys, MaybeRef<const DerivativeMap> ds) const override
  {
    r = m_b;
    if (dr) dr->get().set_zero();
    Eigen::Index j = 0;
    for (const auto & v : m_vars) {
      r += m_A.col(j) * ys.at(v.get()).get<double>();
      if (dr) ds->get().add_with_chain_rule(dr->get(), v.get(), m_A.col(j));
      ++j;
    }
  }

private:
  std::vector<ScalarVar> m_vars;
  MatXd m_A;
  VecXd m_b;
};
}  // namespace

TEST(Marginalization, JointEnergyAndOwnership)
{
  auto x = Var<double>::Create(0.5), y = Var<double>::Create(-1.);
  std::weak_ptr<Var<double>> expired;
  Marginalization result;
  {
    auto z  = Var<double>::Create(1.);
    expired = z;
    MatXd A(4, 3);
    A << 1, 2, 3, 0, 1, 2, 0, 0, 1, 0, 0, 0;
    Problem p(Factors{std::make_shared<Linear>(std::vector<ScalarVar>{z, x, y}, A, Vec4d{1, 2, -3, 4})});
    auto at = p.snapshot(smooth::rplus(p.x0(), Vec3d::Constant(0.7)));
    result  = marginalize(p, at, {y, x});
  }
  EXPECT_TRUE(expired.expired());
  ASSERT_TRUE(result.prior);
  EXPECT_EQ(result.eliminated_rank, 1);
  EXPECT_EQ(result.prior->dof(), 2);
  EXPECT_NEAR(result.constant_squared_norm, 16., 1e-10);
  Problem live(Factors{result.prior});
  for (double s : {-1., 0., 1.}) {
    x->prior_val()        = s;
    y->prior_val()        = s + 1.;
    const double expected = std::pow(s + 2 * (s + 1.) + 2., 2) + std::pow(s + 1. - 3., 2);
    EXPECT_NEAR(live(live.x0()).squaredNorm(), expected, 1e-10);
  }
}

TEST(Marginalization, GaugeCannotBecomeInformationOnNextEviction)
{
  auto z = Var<double>::Create(), x = Var<double>::Create(), y = Var<double>::Create();
  Mat3d A;
  A << 1, 1, 0, 2, 2, 1, 3, 3, 0;
  Problem graph(Factors{std::make_shared<Linear>(std::vector<ScalarVar>{z, x, y}, A, Vec3d::Zero())});
  auto result = marginalize(graph, graph.snapshot(graph.x0()), {x, y});
  ASSERT_TRUE(result.prior);
  Problem next(Factors{result.prior});
  auto second = marginalize(next, next.snapshot(next.x0()), {y});
  ASSERT_TRUE(second.prior);
  EXPECT_EQ(second.eliminated_rank, 0);
  y->prior_val() = 1.;
  Problem end(Factors{second.prior});
  EXPECT_NEAR(end(end.x0()).squaredNorm(), 5. / 7., 1e-12);
}

TEST(Marginalization, RankDeficientAndEmptyBoundaries)
{
  auto z = Var<double>::Create(), x = Var<double>::Create(), y = Var<double>::Create();
  MatXd A(3, 3);
  A << 1, 2, 1, 2, 4, 2, 3, 6, 3;
  Problem p(Factors{std::make_shared<Linear>(std::vector<ScalarVar>{z, x, y}, A, Vec3d{2., -1., 0.})});
  auto at = p.snapshot(p.x0());
  for (auto keep : std::vector<std::vector<RetainedVariable>>{{y}, {}}) {
    const auto result = marginalize(p, at, keep);
    EXPECT_EQ(result.eliminated_rank, 1);
    EXPECT_FALSE(result.prior);
    EXPECT_NEAR(result.constant_squared_norm, 5., 1e-12);
  }
  EXPECT_THROW(marginalize(p, at, {x, x}), std::invalid_argument);
  EXPECT_THROW(marginalize(p, at, {Var<double>::Create()}), std::invalid_argument);
  EXPECT_THROW(marginalize(p, at, {x}, 0.), std::invalid_argument);
  EXPECT_THROW(marginalize(p, {}, {}), std::out_of_range);
}

TEST(Marginalization, PartialPoseAwayFromAnchor)
{
  const auto pose  = Var<SE3d>::Create(SE3d::Identity(), Vec6d{1., -1., 1., 1., 1., -1.});
  const auto fixed = Var<Vec3d>::CreateFixed(Vec3d::Ones());
  Problem p(
    Factors{
      std::make_shared<PriorResidual<SE3d>>(pose, SE3d::Identity(), Mat6d::Identity()),
      std::make_shared<PriorResidual<Vec3d>>(fixed, Vec3d::Zero(), Mat3d::Identity())});
  const auto at     = smooth::rplus(p.x0(), Vec4d{.25, -.2, .1, .3});
  const auto result = marginalize(p, p.snapshot(at), {fixed, pose});
  ASSERT_TRUE(result.prior);
  EXPECT_EQ(result.prior->dof(), 4);
  Problem live(Factors{result.prior});
  const auto snapshot = p.snapshot(at);
  const auto restored = live.x0(snapshot);
  const auto [r0, J0] = p.value_and_jacobian(at);
  const auto [r1, J1] = live.value_and_jacobian(restored);
  const MatXd full = J0, compressed = J1;
  EXPECT_TRUE((compressed.transpose() * compressed).isApprox(full.transpose() * full, 1e-10));
  EXPECT_TRUE((compressed.transpose() * r1).isApprox(full.transpose() * r0, 1e-10));
  const Vec4d step2{.1, -.3, .4, -.2};
  const auto resumed   = live.value_map(smooth::rplus(restored, step2));
  const auto continued = p.value_map(smooth::rplus(at, step2));
  EXPECT_TRUE(resumed.at(pose.get()).get<SE3d>().isApprox(continued.at(pose.get()).get<SE3d>()));
  const auto x  = smooth::rplus(live.x0(), Vec4d{-.1, .4, .1, -.5});
  const MatXd J = live.jacobian(x);
  ASSERT_EQ(J.cols(), 4);
  for (int j = 0; j < 4; ++j) {
    const Vec4d step = 1e-6 * Vec4d::Unit(j);
    const VecXd a = live(smooth::rplus(x, step)), b = live(smooth::rplus(x, -step));
    EXPECT_TRUE(J.col(j).isApprox((a - b) / 2e-6, 1e-7));
  }
  pose->prior_std()[1] = 1.;
  EXPECT_THROW(live(x), std::logic_error);
  EXPECT_THROW(marginalize(p, p.snapshot(at), {pose}), std::logic_error);
}

TEST(Marginalization, PreserveIndependentDirectionsAcrossUnits)
{
  auto x = Var<double>::Create(), y = Var<double>::Create(), z = Var<double>::Create();
  Mat3d A;
  A << 1e-12, 1e12, 0., 0., 1e12, 0., 0., 0., 1e-12;
  Problem p(Factors{std::make_shared<Linear>(std::vector<ScalarVar>{x, y, z}, A, Vec3d::Zero())});
  auto result = marginalize(p, p.snapshot(p.x0()), {z, y});
  ASSERT_TRUE(result.prior);
  EXPECT_EQ(result.prior->dof(), 2);
  EXPECT_EQ(result.eliminated_rank, 1);
  y->prior_val() = 2e-12;
  z->prior_val() = 3e12;
  Problem end(Factors{result.prior});
  EXPECT_NEAR(end(end.x0()).squaredNorm(), 13., 1e-10);
}

TEST(Marginalization, RejectColumnNormOverflow)
{
  auto x = Var<double>::Create();
  Problem p(
    Factors{std::make_shared<Linear>(std::vector<ScalarVar>{x}, MatXd::Constant(2, 1, 1.6e308), Vec2d::Zero())});
  EXPECT_THROW(marginalize(p, p.snapshot(p.x0()), {x}), std::overflow_error);
}

TEST(Marginalization, LatestLinearEstimateMatchesKalmanFilter)
{
  // Random walk with a known input. Each group carries one transition
  // (standard deviation 0.5) and one observation (standard deviation 1).
  FactorWindow growing, recent(4), one_step(1);
  auto previous = Var<double>::Create();
  auto initial  = std::make_shared<PriorResidual<double>>(previous, 0., MatXd::Identity(1, 1));
  double mean = 0., variance = 1.;
  for (auto * window : {&growing, &recent, &one_step}) { window->append({{initial}, {previous}}); }
  for (int i = 1; i <= 30; ++i) {
    const double u = 0.2 * std::cos(i), measurement = std::sin(.5 * i);
    const double predicted = variance + .25;
    const double gain      = predicted / (predicted + 1.);
    mean += u;
    mean += gain * (measurement - mean);
    variance     = (1. - gain) * predicted;
    auto current = Var<double>::Create();
    Mat2d A;
    A << -2., 2., 0., 1.;
    auto link = std::make_shared<Linear>(std::vector<ScalarVar>{previous, current}, A, Vec2d{-2. * u, -measurement});
    for (auto * window : {&growing, &recent, &one_step}) {
      window->append({{link}, {previous, current}});
      EXPECT_NEAR(window->values().at(current.get()).get<double>(), mean, 1e-6);
    }
    EXPECT_EQ(one_step.values().size(), 2u);
    previous = current;
  }
}

TEST(Marginalization, PreserveUnwrappedCoordinatesAndRejectSingularLift)
{
  const auto pose = Var<SO3d>::Create(SO3d::Identity(), Vec3d{1., 1., -1.});
  Problem p(Factors{std::make_shared<PriorResidual<SO3d>>(pose, SO3d::Identity(), Mat3d::Identity())});
  const auto turn     = smooth::rplus(p.x0(), Vec2d{2. * std::numbers::pi, 0.});
  const auto state    = p.snapshot(turn);
  const auto restored = p.x0(state);
  EXPECT_TRUE(smooth::rminus(restored, turn).isZero(1e-12));
  EXPECT_THROW(marginalize(p, state, {pose}), std::domain_error);
}
