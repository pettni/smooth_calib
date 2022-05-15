// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include <smooth/diff.hpp>

#include <smooth/calib/calibrator.hpp>
#include <smooth/calib/residuals/prior_residual.hpp>

using namespace smooth::calib;

namespace {

using TestValueType = std::shared_ptr<const Residual>;

class ResidualTest : public ::testing::TestWithParam<TestValueType>
{
public:
  void SetUp() override
  {
    r  = GetParam();
    ny = static_cast<int>(r->n_y());
  }

protected:
  TestValueType r;
  int ny;
};

TEST_P(ResidualTest, Value)
{
  std::cout << r->n_y() << std::endl;
  Calibrator cal({r});

  std::cout << "hello" << std::endl;

  // extract variables
  auto [v_rn, v_so3, v_se3] = cal.get_x0();

  std::srand(5);

  for (auto i = 0u; i < 5; ++i) {
    // randomize variables
    for (auto & x : v_se3) { x.setRandom(); }
    for (auto & x : v_so3) { x.setRandom(); }
    for (auto & x : v_rn) {
      x.setRandom();
      x *= 0.2;  // limits time deviation
    }

    const auto rval = cal(v_rn, v_so3, v_se3);
    ASSERT_TRUE(!rval.hasNaN());
  }
}

TEST_P(ResidualTest, Derivative)
{
  using namespace smooth;

  Calibrator cal({r});

  // extract variables
  auto [v_rn, v_so3, v_se3] = cal.get_x0();

  std::srand(5);

  for (auto i = 0u; i < 5; ++i) {
    // randomize variables
    for (auto & x : v_se3) { x.setRandom(); }
    for (auto & x : v_so3) { x.setRandom(); }
    for (auto & x : v_rn) {
      x.setRandom();
      x *= 0.2;  // limits time deviation
    }

    const auto J_ana       = cal.J(v_rn, v_so3, v_se3);
    const auto [u_, J_num] = diff::dr<1, diff::Type::Numerical>(cal, wrt(v_rn, v_so3, v_se3));

    ASSERT_TRUE(Eigen::MatrixXd(J_ana).isApprox(J_num, 1e-6));
  }
}

const auto test_values = []() -> std::vector<TestValueType> {
  std::srand(5);

  auto var_rn = std::make_shared<Var<Eigen::VectorXd>>(
    Eigen::VectorXd::Ones(7), Eigen::VectorXd{{1, 2, 3, 4, 5, 6, 7}});
  auto var_se3 = std::make_shared<Var<smooth::SE3d>>(
    smooth::SE3d::Random(), Eigen::Vector<double, 6>{{1, 2, 3, 4, 5, 6}});

  return {
    std::make_shared<PriorResidual>(var_rn),
    std::make_shared<PriorResidual>(var_se3),
  };
};

INSTANTIATE_TEST_SUITE_P(ResidualTestSuite, ResidualTest, testing::ValuesIn(test_values()));

}  // namespace
