// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>
#include <smooth/calib/losses/cauchy.hpp>
#include <smooth/calib/losses/german_mcclure.hpp>
#include <smooth/calib/losses/huber.hpp>
#include <smooth/calib/losses/soft_l1.hpp>
#include <smooth/calib/losses/square.hpp>
#include <smooth/calib/losses/truncated_square.hpp>
#include <smooth/calib/losses/tukey.hpp>
#include <smooth/diff.hpp>

using namespace smooth;
using namespace smooth::calib;

using TestValueType = std::tuple<std::shared_ptr<Loss>, std::string>;

class LossTest : public ::testing::TestWithParam<TestValueType>
{
public:
  void SetUp() override { loss = std::get<0>(GetParam()); }

protected:
  std::shared_ptr<Loss> loss;
};

TEST_P(LossTest, ZeroAtZero) { ASSERT_DOUBLE_EQ(loss->operator()(0.), 0.); }

TEST_P(LossTest, PosDer)
{
  for (double x = 0; x < 5; x += 0.01) {
    const auto [dl, d2l] = loss->derivatives(x);
    ASSERT_GE(dl, 0.);

    if (dl == 0.) { ASSERT_DOUBLE_EQ(d2l, 0.); }
  }
}

TEST_P(LossTest, Derivative)
{
  for (double v = 0; v < 5; v += 0.011) {
    const double value = v;

    const auto [u_, dl_num, d2l_num] =
      diff::dr<2, diff::Type::Numerical>([&](double x) { return loss->operator()(x); }, wrt(value));

    const auto [dl, d2l] = loss->derivatives(value);

    ASSERT_NEAR(dl, dl_num(0), 1e-3);
    ASSERT_NEAR(d2l, d2l_num(0, 0), 1e-3);
  }
}

TEST_P(LossTest, Alpha)
{
  for (double v = 0.; v < 5; v += 0.01) {
    const auto [dl, d2l] = loss->derivatives(v);

    const auto [alpha, sqrt_dl] = loss->alpha(v);

    if (dl > 1e-10 && alpha < 0.99) {
      ASSERT_DOUBLE_EQ(std::sqrt(dl), sqrt_dl);
      ASSERT_LE(std::abs(alpha * alpha - 2 * alpha - 2 * d2l * v / dl), 1e-10);
    }
  }
}

const auto test_values = []() -> std::vector<TestValueType> {
  std::vector<TestValueType> ret;

  ret.push_back({std::make_shared<CauchyLoss>(), "cauchy"});
  ret.push_back({std::make_shared<HuberLoss>(), "huber"});
  ret.push_back({std::make_shared<SoftL1Loss>(), "softl1"});
  ret.push_back({std::make_shared<GermanMcClureLoss>(), "german_mcclure"});
  ret.push_back({std::make_shared<SquareLoss>(), "square"});
  ret.push_back({std::make_shared<TruncatedSquareLoss>(), "tls"});
  ret.push_back({std::make_shared<TukeyLoss>(), "tukey"});

  ret.push_back({std::make_shared<CauchyLoss>(1.5), "cauchy_scaled"});
  ret.push_back({std::make_shared<HuberLoss>(1.5), "huber_scaled"});
  ret.push_back({std::make_shared<SoftL1Loss>(1.5), "softl1_scaled"});
  ret.push_back({std::make_shared<GermanMcClureLoss>(1.5), "german_mcclure_scaled"});
  ret.push_back({std::make_shared<SquareLoss>(1.5), "square_scaled"});
  ret.push_back({std::make_shared<TruncatedSquareLoss>(1.5), "tls_scaled"});
  ret.push_back({std::make_shared<TukeyLoss>(1.5), "tukey_scaled"});

  return ret;
};

const auto test_names = [](const testing::TestParamInfo<LossTest::ParamType> & info) {
  return std::get<1>(info.param);
};

INSTANTIATE_TEST_SUITE_P(LossTestSuite, LossTest, testing::ValuesIn(test_values()), test_names);
