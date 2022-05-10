// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include <smooth/calib/math.hpp>
#include <smooth/diff.hpp>

using namespace smooth::calib;

TEST(Math, Sigma)
{
  Eigen::Matrix<double, 10, 3> ps;
  std::srand(5);

  for (auto i = 0u; i < 5; ++i) {
    ps.setRandom();

    // known formula
    const Eigen::Vector3d mu       = ps.colwise().mean();
    const Eigen::MatrixXd centered = ps.rowwise() - ps.colwise().mean();
    const Eigen::MatrixXd Sigma    = (centered.adjoint() * centered) / double(ps.rows());

    // test streaming formula
    const auto [n_a, mu_a, Sigma_a] = covariance(ps.rowwise());

    ASSERT_EQ(n_a, ps.rows());
    ASSERT_TRUE(mu_a.isApprox(mu));
    ASSERT_TRUE(Sigma_a.isApprox(Sigma));
  }
}

TEST(Math, dSigma_dp)
{
  Eigen::Matrix<double, 10, 3> ps;
  std::srand(5);
  ps.setRandom();

  for (auto row = 0; row < 10; ++row) {
    const auto [n, mu, Sigma] = covariance(ps.rowwise());
    const auto dS             = dSigma_dp(ps.row(row), n, mu);

    ASSERT_TRUE(dS[0].isApprox(dS[0].transpose()));
    ASSERT_TRUE(dS[1].isApprox(dS[1].transpose()));
    ASSERT_TRUE(dS[2].isApprox(dS[2].transpose()));

    for (auto i = 0u; i < 3; ++i) {
      const auto f_diff = [&](double var) -> Eigen::VectorXd {
        Eigen::Matrix<double, 10, 3> ps_copy = ps;
        ps_copy(row, i)                      = var;
        return std::get<2>(covariance(ps.rowwise())).reshaped();
      };

      const auto [unused, dS_n] =
        smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_diff, smooth::wrt(ps(row, i)));

      ASSERT_TRUE(dS_n.reshaped(3, 3).isApprox(dS[i], 1e-6));
    }
  }
}
