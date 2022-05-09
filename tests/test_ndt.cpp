// Copyright (C) 2022 Petter Nilsson. MIT License.

#include <gtest/gtest.h>

#include <smooth/calib/residuals/ndt_residual.hpp>
#include <smooth/calib/variable_manager.hpp>

using namespace smooth::calib;

TEST(Ndt, Evaluate)
{
  std::srand(5);

  auto lidar = std::make_shared<Lidar>("lidar");

  std::vector<NdtResidual::Point> pcl;
  for (auto i = 0u; i < 100; ++i) {
    pcl.push_back(NdtResidual::Point{
      .t_S = 1.,
      .p_S = Eigen::Vector3d::Random(),
    });
  }

  VariableManager vm(0.2);
  vm.insert(lidar->P_BS().get());
  vm.insert(lidar->t_BS().get());

  vm.update_tlim(0, 2);

  NdtResidual res(lidar, pcl);
  const auto r = res(vm);

  std::cout << r << std::endl;

  ASSERT_TRUE(!r.hasNaN());
}
