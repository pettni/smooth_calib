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

TEST(Math, dlambda_dps)
{
  Eigen::Matrix<double, 10, 3> ps;
  std::srand(5);

  for (auto i = 0u; i < 5; ++i) {
    ps.setRandom();

    const auto [l_min, dl_dps] = dlambda_dps(ps.rowwise());

    const auto f_diff = [&](const Eigen::VectorXd & var) -> double {
      Eigen::Matrix<double, 10, 3> X = var.reshaped(10, 3);
      return std::get<0>(dlambda_dps(X.rowwise()));
    };

    const auto [unused, dl] =
      smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_diff, smooth::wrt(ps.reshaped()));

    Eigen::Matrix<double, 10, 3> dl_dps_num = dl.reshaped(10, 3);

    for (auto j = 0u; j < 10; ++j) { ASSERT_TRUE(dl_dps[j].isApprox(dl_dps_num.row(j), 1e-3)); }
  }
}

TEST(Math, dlambda_dps_small)
{
  // up to three points should yield a covariance matrix with a zero eigenvalue
  for (auto rows = 1; rows < 4; ++rows) {
    for (auto iter = 0u; iter < 10; ++iter) {
      Eigen::Matrix<double, -1, 3> ps(rows, 3);
      ps.setRandom();

      const auto [l, dl] = dlambda_dps(ps.rowwise());
      ASSERT_LE(std::abs(l), 1e-10);
      for (const auto & x : dl) { ASSERT_LE(x.cwiseAbs().maxCoeff(), 1e-10); }
    }
  }
}

TEST(Math, dXp_dX)
{
  for (auto i = 0u; i < 5; ++i) {
    Eigen::Vector3d p = Eigen::Vector3d::Random();
    smooth::SE3d X    = smooth::SE3d::Random();

    const auto f = [&p](auto x) { return x * p; };

    const auto [u, df] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(f, smooth::wrt(X));

    const auto df_ana = dXp_dX(X, p);

    ASSERT_TRUE(df_ana.isApprox(df, 1e-6));
  }
}
