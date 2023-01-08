// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/bundle.hpp>
#include <smooth/calib/variables/kinematic/constant_var.hpp>
#include <smooth/calib/variables/kinematic/instantaneous_se3_var.hpp>
#include <smooth/calib/variables/kinematic/product_var.hpp>
#include <smooth/calib/variables/kinematic/spline_var.hpp>
#include <smooth/diff.hpp>

using namespace smooth;
using namespace smooth::calib;

template<int Order, LieGroup... Xs>
auto get_evaluator(const std::shared_ptr<KinematicVar<SE3d>> & kvar)
{
  using Bt = Bundle<Xs...>;

  return [kvar = kvar](double t, const Bt & xs) {
    const auto atomic_vars = kvar->underlying_vars(t);
    std::unordered_map<const VarBase *, VarVariant> vmv;
    utils::static_for<sizeof...(Xs)>([&](auto i) {
      using Bti           = typename Bt::template PartType<i>;
      vmv[atomic_vars[i]] = Bti(xs.template part<i>());
    });
    return std::get<Order>(kvar->operator()<3>(vmv, t));
  };
}

template<LieGroup... Xs>
auto get_diff_evaluator(const std::shared_ptr<KinematicVar<SE3d>> & kvar)
{
  using Bt = Bundle<Xs...>;

  return [kvar = kvar](double t, const Bt & xs) {
    const auto atomic_vars = kvar->underlying_vars(t);
    std::unordered_map<const VarBase *, VarVariant> vmv;
    utils::static_for<sizeof...(Xs)>([&](auto i) {
      using Bti           = typename Bt::template PartType<i>;
      vmv[atomic_vars[i]] = Bti(xs.template part<i>());
    });
    return kvar->dx_dxs<2>(vmv, t);
  };
}

template<LieGroup... Xs>
void run_dt_test(const std::shared_ptr<KinematicVar<SE3d>> & kvar)
{
  constexpr auto DT = diff::Type::Numerical;

  const auto f_eval0 = get_evaluator<0, Xs...>(kvar);
  const auto f_eval1 = get_evaluator<1, Xs...>(kvar);
  const auto f_eval2 = get_evaluator<2, Xs...>(kvar);
  const auto f_eval3 = get_evaluator<3, Xs...>(kvar);

  const auto [tmin, tmax] = kvar->tlim();

  auto total = 0u;
  for (double t = tmin; t <= tmax && total < 100; t += 0.1) {
    for (auto i = 0u; i < 5; ++i) {
      const Bundle<Xs...> xs = Bundle<Xs...>::Random();

      const auto [u0, f0_diff_n] = diff::dr<1, DT>(f_eval0, wrt(t, xs), std::index_sequence<0>{});
      const auto [u1, f1_diff_n] = diff::dr<1, DT>(f_eval1, wrt(t, xs), std::index_sequence<0>{});
      const auto [u2, f2_diff_n] = diff::dr<1, DT>(f_eval2, wrt(t, xs), std::index_sequence<0>{});

      const auto v = f_eval1(t, xs);
      const auto a = f_eval2(t, xs);
      const auto j = f_eval3(t, xs);

      ASSERT_TRUE(f0_diff_n.isApprox(v, 1e-5) || (f0_diff_n.maxCoeff() < 1e-7 && v.maxCoeff() < 1e-7));
      ASSERT_TRUE(f1_diff_n.isApprox(a, 1e-5) || (f1_diff_n.maxCoeff() < 1e-7 && a.maxCoeff() < 1e-7));
      ASSERT_TRUE(f2_diff_n.isApprox(j, 1e-5) || (f2_diff_n.maxCoeff() < 1e-7 && j.maxCoeff() < 1e-7));

      ++total;
    }
  }
}

template<LieGroup... Xs>
void run_dxs_test(const std::shared_ptr<KinematicVar<SE3d>> & kvar)
{
  constexpr auto DT = diff::Type::Numerical;

  const auto f_eval0     = get_evaluator<0, Xs...>(kvar);
  const auto f_eval1     = get_evaluator<1, Xs...>(kvar);
  const auto f_eval2     = get_evaluator<2, Xs...>(kvar);
  const auto f_diff_eval = get_diff_evaluator<Xs...>(kvar);

  const auto [tmin, tmax] = kvar->tlim();

  auto total = 0u;
  for (double t = tmin; t <= tmax && total < 100; t += 0.1) {
    for (auto i = 0u; i < 5; ++i) {
      const Bundle<Xs...> xs = Bundle<Xs...>::Random();

      const auto [u0, f0_diff_n] = diff::dr<1, DT>(f_eval0, wrt(t, xs), std::index_sequence<1>{});
      const auto [u1, f1_diff_n] = diff::dr<1, DT>(f_eval1, wrt(t, xs), std::index_sequence<1>{});
      const auto [u2, f2_diff_n] = diff::dr<1, DT>(f_eval2, wrt(t, xs), std::index_sequence<1>{});

      const auto [f0_diff_a, f1_diff_a, f2_diff_a] = f_diff_eval(t, xs);

      ASSERT_TRUE(f0_diff_n.isApprox(f0_diff_a, 1e-5));
      ASSERT_TRUE(f1_diff_n.isApprox(f1_diff_a, 1e-5));
      ASSERT_TRUE(f2_diff_n.isApprox(f2_diff_a, 1e-5));

      ++total;
    }
  }
}

TEST(KinematicVar, Constant)
{
  std::srand(5);

  auto kvar = std::make_shared<ConstantVar<SE3d>>();
  run_dt_test<SE3d>(kvar);
  run_dxs_test<SE3d>(kvar);
}

TEST(KinematicVar, InstantaneousSE3)
{
  std::srand(5);

  auto kvar = std::make_shared<InstantaneousSE3Var>(5.);
  run_dxs_test<SE_3_3d, Vec3d, Vec3d>(kvar);
}

TEST(KinematicVar, Spline)
{
  std::srand(5);

  auto kvar = SplineVar<SE3d, 5>::CreateWithKnots(2, 0.5, 8);
  run_dt_test<SE3d, SE3d, SE3d, SE3d, SE3d, SE3d>(kvar);
  run_dxs_test<SE3d, SE3d, SE3d, SE3d, SE3d, SE3d>(kvar);
}

TEST(KinematicVar, ProductSplineSpline)
{
  std::srand(5);

  auto kvar1 = SplineVar<SE3d, 3>::CreateWithKnots(2, 0.5, 8);
  auto kvar2 = SplineVar<SE3d, 3>::CreateWithKnots(2, 0.5, 8);

  auto prodvar = std::make_shared<ProductVar>(kvar1, kvar2);

  run_dt_test<SE3d, SE3d, SE3d, SE3d, SE3d, SE3d, SE3d, SE3d>(prodvar);
  run_dxs_test<SE3d, SE3d, SE3d, SE3d, SE3d, SE3d, SE3d, SE3d>(prodvar);
}

TEST(KinematicVar, ProductSplineConstant)
{
  std::srand(5);

  auto kvar1 = SplineVar<SE3d, 3>::CreateWithKnots(2, 0.5, 8);
  auto kvar2 = std::make_shared<ConstantVar<SE3d>>();

  auto prodvar1 = std::make_shared<ProductVar>(kvar1, kvar2);
  run_dt_test<SE3d, SE3d, SE3d, SE3d, SE3d>(prodvar1);
  run_dxs_test<SE3d, SE3d, SE3d, SE3d, SE3d>(prodvar1);

  auto prodvar2 = std::make_shared<ProductVar>(kvar1, kvar2);
  run_dt_test<SE3d, SE3d, SE3d, SE3d, SE3d>(prodvar2);
  run_dxs_test<SE3d, SE3d, SE3d, SE3d, SE3d>(prodvar2);
}
