// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <smooth/calib/math/savitzky_golay.hpp>

TEST(SavitzkyGolay, IrregularlySampled)
{
  const std::vector<double> ts{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9};
  const std::vector<double> xs{1, 2, 3, 4, 5, 6, 7, 8, 9};
  auto k = 3u;
  auto n = 2u;

  const auto [t_out, x_out, dx_out] = smooth::calib::savitzky_golay(ts, xs, k, n);

  ASSERT_EQ(t_out.size(), 9 - 2 * n);
  ASSERT_EQ(x_out.size(), 9 - 2 * n);
  ASSERT_EQ(dx_out.size(), 9 - 2 * n);

  for (auto i = 0u; i < 5; ++i) {
    ASSERT_NEAR(t_out[i], (3. + i) / 10., 1e-5);
    ASSERT_NEAR(x_out[i], 3. + i, 1e-5);
    ASSERT_NEAR(dx_out[i], 10., 1e-5);
  }
}

TEST(SavitzkyGolay, RegularlySampled)
{
  const std::vector<double> xs{1, 2, 3, 4, 5, 6, 7, 8, 9};
  auto k = 3u;
  auto n = 2u;

  const auto [x_out, dx_out] = smooth::calib::savitzky_golay(xs, k, n);

  ASSERT_EQ(x_out.size(), 9 - 2 * n);
  ASSERT_EQ(dx_out.size(), 9 - 2 * n);

  for (auto i = 0u; i < 5; ++i) {
    ASSERT_NEAR(x_out[i], 3. + i, 1e-5);
    ASSERT_NEAR(dx_out[i], 1., 1e-5);
  }
}

TEST(SavitzkyGolay, Zero)
{
  const std::vector<double> ts{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9};
  const std::vector<double> xs{1, 2, 3, 4, 5, 6, 7, 8, 9};
  auto k = 0u;
  auto n = 2u;

  const auto [t_out, x_out, dx_out] = smooth::calib::savitzky_golay(ts, xs, k, n);

  ASSERT_EQ(t_out.size(), 9 - 2 * n);
  ASSERT_EQ(x_out.size(), 9 - 2 * n);
  ASSERT_EQ(dx_out.size(), 9 - 2 * n);

  for (auto i = 0u; i < 5; ++i) {
    ASSERT_NEAR(t_out[i], (3. + i) / 10, 1e-5);
    ASSERT_NEAR(x_out[i], 3. + i, 1e-5);
    ASSERT_NEAR(dx_out[i], 0., 1e-5);
  }
}

TEST(SavitzkyGolay, RegularlyZero)
{
  const std::vector<double> xs{1, 2, 3, 4, 5, 6, 7, 8, 9};
  auto k = 0u;
  auto n = 2u;

  const auto [x_out, dx_out] = smooth::calib::savitzky_golay(xs, k, n);

  ASSERT_EQ(x_out.size(), 9 - 2 * n);
  ASSERT_EQ(dx_out.size(), 9 - 2 * n);

  for (auto i = 0u; i < 5; ++i) {
    ASSERT_NEAR(x_out[i], 3. + i, 1e-5);
    ASSERT_NEAR(dx_out[i], 0., 1e-5);
  }
}

TEST(SavitzkyGolay, Peak)
{
  const std::vector<double> xs{1, 2, 3, 4, 5, 4, 3, 2, 1};
  auto k = 2u;
  auto n = 2u;

  const auto [x_out, dx_out] = smooth::calib::savitzky_golay(xs, k, n);

  ASSERT_NEAR(x_out[0], 3., 1e-5);
  ASSERT_NEAR(dx_out[0], 1., 1e-5);

  ASSERT_NEAR(x_out[1], 4.1714, 1e-3);

  ASSERT_NEAR(x_out[2], 4.657, 1e-2);
  ASSERT_NEAR(dx_out[2], 0., 1e-5);

  ASSERT_NEAR(x_out[3], 4.1714, 1e-3);

  ASSERT_NEAR(x_out[4], 3., 1e-5);
  ASSERT_NEAR(dx_out[4], -1., 1e-5);
}

TEST(SavitzkyGolay, RegularVsIrregular)
{
  std::srand(5);

  const std::vector<double> ts{1, 2, 3, 4, 5, 6, 7, 8, 9};
  const Eigen::VectorXd xs = Eigen::VectorXd::Random(9);

  const auto [t_out1, x_out1, dx_out1] =
    smooth::calib::savitzky_golay(ts, std::span{xs.data(), static_cast<std::size_t>(xs.size())}, 2, 2);

  const auto [x_out2, dx_out2] =
    smooth::calib::savitzky_golay(std::span{xs.data(), static_cast<std::size_t>(xs.size())}, 2, 2);

  ASSERT_EQ(x_out1.size(), x_out2.size());
  ASSERT_EQ(dx_out1.size(), dx_out2.size());

  for (auto i = 0u; i < x_out1.size(); ++i) { ASSERT_NEAR(x_out1[i], x_out2[i], 1e-8); }

  for (auto i = 0u; i < dx_out1.size(); ++i) { ASSERT_NEAR(dx_out1[i], dx_out2[i], 1e-8); }
}
