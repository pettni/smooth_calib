// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/math/pose_align.hpp>
#include <smooth/calib/math/statistics.hpp>
#include <smooth/calib/math/utils.hpp>
#include <smooth/diff.hpp>
#include <smooth/se2.hpp>
#include <smooth/se3.hpp>

using namespace smooth::calib;

TEST(Math, Exp)
{
  for (double d = 0.2; d < 0.8; d += 0.2) {
    ASSERT_DOUBLE_EQ(fpow<0>(d), 1.);
    ASSERT_DOUBLE_EQ(fpow<1>(d), d);
    ASSERT_DOUBLE_EQ(fpow<2>(d), d * d);
    ASSERT_DOUBLE_EQ(fpow<3>(d), d * d * d);
    ASSERT_DOUBLE_EQ(fpow<4>(d), d * d * d * d);
  }
}

TEST(Math, ColwiseNorm)
{
  for (auto i = 0u; i < 5; ++i) {
    Eigen::MatrixXd Md            = Eigen::MatrixXd::Random(10, 15);
    Eigen::SparseMatrix<double> M = Md.sparseView();

    Eigen::VectorXd n1 = Md.colwise().norm();
    Eigen::VectorXd n2 = colwise_norm(M);

    ASSERT_LE((n1 - n2).cwiseAbs().maxCoeff(), 1e-8);
  }
}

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

  for (Eigen::Index lambda_I = 0; lambda_I < 2; ++lambda_I) {
    for (auto i = 0u; i < 5; ++i) {
      ps.setRandom();

      const auto [l_I, dl_dps] = dlambda_dps(ps.rowwise(), lambda_I);

      const auto f_diff = [&](const Eigen::VectorXd & var) -> double {
        Eigen::Matrix<double, 10, 3> X = var.reshaped(10, 3);
        return std::get<0>(dlambda_dps(X.rowwise(), lambda_I));
      };

      const auto [unused, dl] = smooth::diff::dr<1, smooth::diff::Type::Numerical>(f_diff, smooth::wrt(ps.reshaped()));

      Eigen::Matrix<double, 10, 3> dl_dps_num = dl.reshaped(10, 3);

      for (auto j = 0u; j < 10; ++j) { ASSERT_TRUE(dl_dps[j].isApprox(dl_dps_num.row(j), 1e-3)); }
    }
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

TEST(Math, rotation_align_points)
{
  std::srand(5);
  const auto N = 2;

  for (auto i = 0u; i < 5; ++i) {
    smooth::SO3d R = smooth::SO3d::Random();

    std::vector<Eigen::Vector3d> xs(N), ys(N);
    for (auto j = 0u; j < N; ++j) {
      xs[j] = Eigen::Vector3d::Random();
      ys[j] = R * xs[j];
    }

    const auto R_al = rotation_align_points(xs, ys);

    ASSERT_TRUE(R_al.isApprox(R.matrix(), 1e-8));
  }
}

TEST(Math, pose_align_ponts_static)
{
  std::srand(5);
  const auto N = 4;

  for (auto i = 0u; i < 5; ++i) {
    smooth::SE3d P = smooth::SE3d::Random();

    std::vector<Eigen::Vector3d> xs(N), ys(N);
    for (auto j = 0u; j < N; ++j) {
      xs[j] = Eigen::Vector3d::Random();
      ys[j] = P * xs[j];
    }

    std::vector<double> w(N);
    std::iota(w.begin(), w.end(), 1);

    auto [R, t] = pose_align_points(xs, ys, w);

    ASSERT_TRUE(t.isApprox(P.r3(), 1e-8));
    ASSERT_TRUE(R.isApprox(P.so3().matrix(), 1e-8));
  }
}

TEST(Math, pose_align_ponts_dynamic)
{
  std::srand(5);
  const auto N = 4;

  for (auto i = 0u; i < 5; ++i) {
    smooth::SE2d P = smooth::SE2d::Random();

    std::vector<Eigen::VectorXd> xs(N), ys(N);
    for (auto j = 0u; j < N; ++j) {
      xs[j] = Eigen::Vector2d::Random();
      ys[j] = P * xs[j];
    }

    auto [R, t] = pose_align_points(xs, ys);

    ASSERT_TRUE(t.isApprox(P.r2(), 1e-8));
    ASSERT_TRUE(R.isApprox(P.so2().matrix(), 1e-8));
  }
}
