// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "residual.hpp"
#include "../sensors/lidar.hpp"

namespace smooth::calib {

/**
 * @brief Residual that aligns pointcloud via the Normal Distribution Transform.
 */
class NdtResidual : public Residual
{
public:
  struct Point
  {
    /// @brief Measurement time on sensor clock.
    double t_S;
    /// @brief Point in sensor frame.
    Eigen::Vector3d p_S;
  };

  /**
   * @brief Constructor.
   *
   * @param sensor lidar (or similar) sensor that collected the data
   * @param data pointcloud data
   */
  NdtResidual(std::shared_ptr<const Lidar> sensor, const std::vector<Point> & pointcloud);

  int n_y() const override;
  std::pair<double, double> t_lim() const override;
  std::vector<const VarBase *> variables() const override;
  Eigen::VectorXd operator()(const VariableManager & vm) const override;
  std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const override;

private:
  std::size_t n_buckets() const;

  double m_tmin, m_tmax;
  std::shared_ptr<const Lidar> m_sensor;
  std::vector<Point> m_pcl;
};

}  // namespace smooth::calib
