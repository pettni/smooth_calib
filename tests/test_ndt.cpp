// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include <smooth/calib/calibrator.hpp>
#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/variable_manager.hpp>
#include <smooth/diff.hpp>

using namespace smooth::calib;

TEST(Ndt, Evaluate)
{
  std::srand(5);

  auto lidar = std::make_shared<Lidar>("lidar");

  std::vector<NdtResidual::Point> pcl;
  for (auto i = 0u; i < 100; ++i) {
    pcl.push_back(NdtResidual::Point{
      .t_S = 0.001 * i,
      .p_S = Eigen::Vector3d::Random(),
    });
  }

  VariableManager vm(0.2);
  vm.insert(lidar->P_BS().get());
  vm.insert(lidar->t_BS().get());

  vm.update_tlim(0, 2);

  auto res = std::make_shared<NdtResidual>(lidar, pcl);

  Calibrator calib(std::vector<std::shared_ptr<const Residual>>{res});

  auto [x_rn, x_so3, x_se3] = calib.get_x0();
  for (auto & x : x_rn) { x.setRandom(); x *= 0.1; }
  for (auto & x : x_so3) { x.setRandom(); }
  for (auto & x : x_se3) { x.setRandom(); }

  const auto [r, J_num] =
    smooth::diff::dr<1, smooth::diff::Type::Numerical>(calib, smooth::wrt(x_rn, x_so3, x_se3));

  const auto J_ana = calib.J(x_rn, x_so3, x_se3);

  ASSERT_TRUE(J_num.isApprox(Eigen::MatrixXd(J_ana), 1e-5));
}
