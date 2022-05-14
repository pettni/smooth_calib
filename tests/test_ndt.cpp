// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include <smooth/calib/calibrator.hpp>
#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/variable_manager.hpp>
#include <smooth/diff.hpp>

using namespace smooth::calib;

class NdtTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    auto lidar = std::make_shared<Lidar>();

    std::vector<NdtResidual::Point> pcl;
    for (auto i = 0u; i < 200; ++i) {
      pcl.push_back(NdtResidual::Point{
        .t_S = 0.001 * i,
        .p_S = Eigen::Vector3d::Random(),
      });
    }

    VariableManager vm(0.2);
    vm.insert(lidar->P_BS().get());
    vm.insert(lidar->t_BS().get());

    vm.update_tlim(0, 2);
    NdtResidualSettings ndt_settings{
      .single = true,
      .Nx     = 4,
      .Ny     = 4,
      .Nz     = 4,
      .delta  = 0.5,
    };
    auto res = std::make_shared<NdtResidual>(lidar, pcl, ndt_settings);

    calib = std::make_shared<Calibrator>(std::vector<std::shared_ptr<const Residual>>{res});
    std::tie(x_rn, x_so3, x_se3) = calib->get_x0();
  }

  std::shared_ptr<Calibrator> calib;
  smooth::ManifoldVector<VecXd> x_rn;
  smooth::ManifoldVector<smooth::SO3d> x_so3;
  smooth::ManifoldVector<smooth::SE3d> x_se3;
};

TEST_F(NdtTest, ResidualValue)
{
  std::srand(5);

  for (auto i = 0u; i < 3; ++i) {
    for (auto & x : x_rn) {
      x.setRandom();
      x *= 0.1;
    }
    for (auto & x : x_so3) { x.setRandom(); }
    for (auto & x : x_se3) { x.setRandom(); }

    const auto r = (*calib)(x_rn, x_so3, x_se3);

    ASSERT_TRUE(!r.hasNaN());
  }
}

TEST_F(NdtTest, ResidualDerivative)
{
  using namespace smooth;

  std::srand(5);

  for (auto i = 0u; i < 3; ++i) {
    for (auto & x : x_rn) {
      x.setRandom();
      x *= 0.1;
    }
    for (auto & x : x_so3) { x.setRandom(); }
    for (auto & x : x_se3) { x.setRandom(); }

    const auto [r, J_num] = diff::dr<1, diff::Type::Numerical>(*calib, wrt(x_rn, x_so3, x_se3));
    const auto J_ana      = (*calib).J(x_rn, x_so3, x_se3);

    ASSERT_TRUE(J_num.isApprox(Eigen::MatrixXd(J_ana), 1e-5));
  }
}
