// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../sensors/lidar.hpp"
#include "residual.hpp"

namespace smooth::calib {

/**
 * @brief Residual that aligns pointcloud via the Normal Distribution Transform.
 */
class NdtResidual : public Residual
{
public:
  /// @brief 3D point with time stamp.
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
   * @param pcl time-stamped pointcloud data
   */
  NdtResidual(std::shared_ptr<const Lidar> sensor, const std::vector<Point> & pcl);

  int n_y() const override;
  std::pair<double, double> t_lim() const override;
  std::vector<const VarBase *> variables() const override;
  Eigen::VectorXd operator()(const VariableManager & vm) const override;
  std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const override;

private:
  struct TransformedPoint
  {
    /// @brief Index in m_pcl
    std::size_t idx;
    /// @brief Measurement time on robot clock.
    double t_B;
    /// @brief Point in analysis frame.
    Eigen::Vector3d p_A;
  };

  std::vector<std::vector<TransformedPoint>> bucketize(const VariableManager & vm) const;

  std::size_t n_buckets() const;

  double m_tmin, m_tmax;
  std::shared_ptr<const Lidar> m_sensor;
  std::vector<Point> m_pcl;
};

}  // namespace smooth::calib
