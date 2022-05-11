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

  const auto [n, mu, Sigma] = covariance(ps.rowwise());

  for (auto row = 0; row < 10; ++row) {
    const auto dS = dSigma_dp(ps.row(row), n, mu);

    ASSERT_TRUE(dS[0].isApprox(dS[0].transpose()));
    ASSERT_TRUE(dS[1].isApprox(dS[1].transpose()));
    ASSERT_TRUE(dS[2].isApprox(dS[2].transpose()));

    for (auto i = 0u; i < 3; ++i) {
      const auto f_diff = [&](double var) -> Eigen::VectorXd {
        Eigen::Matrix<double, 10, 3> ps_copy = ps;
        ps_copy(row, i)                      = var;
        return std::get<2>(covariance(ps_copy.rowwise())).reshaped();
      };

      const double z = ps(row, i);

      const auto [unused, dS_n] =
        smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_diff, smooth::wrt(z));

      ASSERT_TRUE(dS_n.reshaped(3, 3).isApprox(dS[i], 1e-6));
    }
  }
}

TEST(Math, dlambda_dSigma)
{
  Eigen::Matrix3d M;

  for (auto i = 0u; i < 5; ++i) {
    M.setRandom();
    M += M.transpose().eval();

    const auto [lambda, dlambda] = dlambda_dSigma(M);

    auto f_diff = [&](const Eigen::VectorXd & var) {
      return var.reshaped(3, 3).selfadjointView<Eigen::Upper>().eigenvalues().x();
    };

    const auto [unused, out] =
      smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_diff, smooth::wrt(M.reshaped()));

    // due to the selfadjoint view off-diagonal derivatives end up being twice the magnitude
    Eigen::MatrixXd dlambda_num = (out.reshaped(3, 3) + out.reshaped(3, 3).transpose()) / 2;

    ASSERT_TRUE(dlambda.isApprox(dlambda_num, 1e-5));
  }
}

TEST(Math, dlambda_dps)
{
  Eigen::Matrix<double, 10, 3> ps;
  std::srand(6);
  ps.setRandom();

  const auto [l_min, dl_dps] = lambda_min(ps.rowwise());

  const auto f_diff = [&](const Eigen::VectorXd & var) -> double {
    Eigen::Matrix<double, 10, 3> X = var.reshaped(10, 3);
    return std::get<0>(lambda_min(X.rowwise()));
  };

  const auto [unused, dl] =
    smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_diff, smooth::wrt(ps.reshaped()));

  Eigen::Matrix<double, 10, 3> dl_dps_num = dl.reshaped(10, 3);

  for (auto i = 0u; i < 10; ++i) { ASSERT_TRUE(dl_dps[i].isApprox(dl_dps_num.row(i), 1e-4)); }
}
