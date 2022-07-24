// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <numbers>

#include <gtest/gtest.h>
#include <smooth/diff.hpp>

#include "smooth/calib/imu/integration.hpp"

using namespace smooth::calib;
using namespace std::numbers;

TEST(Imu, IntegrateAcc)
{
  const smooth::SO3d rot0 = smooth::SO3d::rot_z(pi_v<double>);

  ImuIntegrator imuint{{.g = 0., .use_joseph = true}};

  smooth::Galileid x0 = smooth::Galileid::Identity();
  x0.so3()            = rot0;
  imuint.reset(x0);

  const Eigen::Vector3d omega{0, 0, 0};
  const Eigen::Vector3d alin{1, 0, 0};

  for (auto i = 0u; i < 100; ++i) { imuint.step(omega, alin, 0.01); }

  const auto result = imuint.state();

  ASSERT_TRUE(result.r3_v().isApprox(Eigen::Vector3d{-1, 0, 0}, 1e-5));
  ASSERT_TRUE(result.r3_p().isApprox(Eigen::Vector3d{-1. / 2, 0, 0}, 1e-5));
  ASSERT_TRUE(result.r1_t().isApprox(Eigen::Vector<double, 1>(0.), 1e-5));
  ASSERT_TRUE(result.so3().isApprox(rot0, 1e-5));
}

TEST(Imu, IntegrateRot)
{
  ImuIntegrator imuint{{.g = 0., .use_joseph = false}};

  imuint.reset(smooth::Galileid::Identity());

  const Eigen::Vector3d omega{1, 1, 1};
  const Eigen::Vector3d alin{0, 0, 0};

  for (auto i = 0u; i < 100; ++i) { imuint.step(omega, alin, 0.01); }

  const auto result = imuint.state();

  ASSERT_TRUE(result.r3_v().isApprox(Eigen::Vector3d{0, 0, 0}, 1e-5));
  ASSERT_TRUE(result.r3_p().isApprox(Eigen::Vector3d{0, 0, 0}, 1e-5));
  ASSERT_TRUE(result.r1_t().isApprox(Eigen::Vector<double, 1>(0.), 1e-5));
  ASSERT_TRUE(result.so3().isApprox(smooth::SO3d::exp(omega), 1e-5));

  imuint.orient(Eigen::Vector3d{1, 0, 0}, Eigen::Vector3d{-0.05, 0.1, 9.81});
}
