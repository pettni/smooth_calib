// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include <smooth/calib/solver/solver.hpp>
#include <smooth/calib/solver/trust_region_strategy.hpp>

using namespace smooth;
using namespace smooth::calib;

TEST(TrustRegion, dphi)
{
  static constexpr int N = 5;
  static constexpr int M = 10;

  for (auto iter = 0u; iter < 5; ++iter) {
    const Eigen::MatrixXd Jd = Eigen::MatrixXd::Random(M, N);
    const Eigen::VectorXd d  = Eigen::VectorXd::Random(N).cwiseAbs();
    const Eigen::VectorXd r  = Eigen::VectorXd::Random(M);

    Eigen::SparseMatrix<double> J = Jd.sparseView();

    for (double lambda = 0.; lambda < 20; lambda += 0.1) {
      double dphi;
      const auto x = solve_linear_ldlt(J, d, r, lambda, dphi);

      // test solution validity
      ASSERT_FALSE(x.hasNaN());

      Eigen::MatrixXd H = Jd.transpose() * Jd;
      H.diagonal() += lambda * d.cwiseAbs2();
      ASSERT_LE((H * x + Jd.transpose() * r).cwiseAbs().maxCoeff(), 1e-5);

      // test dphi
      const auto f_diff = [&](double var) -> double {
        const Eigen::VectorXd sol = solve_linear_ldlt(J, d, r, var);
        return d.cwiseProduct(sol).norm();
      };

      const auto [U, dphi_num] = diff::dr<1, diff::Type::Numerical>(f_diff, wrt(lambda));

      ASSERT_NEAR(dphi, dphi_num.x(), 1e-5);
    }
  }
}

struct MyFunction
{
  Eigen::VectorXd operator()(const Eigen::Vector2d & x) { return x; }

  Eigen::SparseMatrix<double> jacobian(const Eigen::Vector2d &)
  {
    Eigen::SparseMatrix<double> ret(2, 2);
    ret.insert(0, 0) = 1;
    ret.insert(1, 1) = 1;
    return ret;
  };
};

TEST(Solver, BasicNoIter)
{
  MyFunction objective{};

  Eigen::Vector2d x{0, 0};

  auto result = solve(objective, wrt(x));

  ASSERT_LE(x.squaredNorm(), 1e-5);
  ASSERT_LE(result.iter, 1);
}

TEST(Solver, BasicFewIter)
{
  MyFunction objective{};

  Eigen::Vector2d x{1, 1};

  auto result = solve(objective, wrt(x));

  ASSERT_LE(x.squaredNorm(), 1e-5);
  ASSERT_LE(result.iter, 10);
}
