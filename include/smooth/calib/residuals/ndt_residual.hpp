// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../sensors/lidar.hpp"
#include "kinematic_residual.hpp"

namespace smooth::calib {

/**
 * @brief Residual that aligns pointcloud via the Normal Distribution Transform.
 *
 * For each k-nearest neighbor cluster a normal distribution \f$ (\mu, \Sigma) \f$
 * is estimated. Residuals are created from the fraction between the smallest and
 * largest eigenvalue of \f$ \Sigma \f$.
 *
 * The rationale is that an aligned pointcloud should mostly consist of surfaces.
 *  - A plane has eigenvalues l0 << l1 < l2, so l0 / l2 is a scale-invariant measure of plane-ness..
 *  - An edge has eigenvalues l0 < l1 << l2, so l1 / l2 is a scale-invariant measure of edge-ness.
 */
class NdtResidual : public KinematicResidual
{
public:
  /// @brief Residual settings.
  struct Settings
  {
    /// @brief Number of nearest neighbors per point cluster.
    std::size_t num_nns{10};
    /// @brief Separation between points.
    std::size_t pt_separation{5};
    /// @brief Use second smallest eigenvalue (for edge point clouds)
    bool use_second_eigenvalue{false};
    /// @brief Fit dynamic points to static points (but not dynamic to dynamic)
    bool bipartite{false};

    /// @brief Default-constructed config
    static Settings Default() { return Settings{}; }
  };

  struct Config : public Residual::Config
  {
    /// @brief Name of dataset
    std::string dataset{};
    /// @brief Name of sensor
    std::string sensor{};
    /// @brief Residual settings
    Settings settings{};

    virtual std::vector<std::shared_ptr<Residual>>
    create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
  };

  /// @brief 3D point with time stamp.
  struct StampedPoint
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
   * @param pcl_dynamic time-stamped pointcloud data
   * @param pcl_static fixed world frame pointcloud
   * @param settings residual parameters
   */
  NdtResidual(
    std::shared_ptr<const Lidar> sensor,
    const std::vector<StampedPoint> & pcl_dynamic,
    const std::vector<Eigen::Vector3d> & pcl_static,
    const Settings & settings = Settings::Default());

  /**
   * @brief Constructor without static points.
   *
   * @param sensor lidar (or similar) sensor that collected the data
   * @param pcl_dynamic time-stamped pointcloud data
   * @param settings residual parameters
   */
  NdtResidual(
    std::shared_ptr<const Lidar> sensor,
    const std::vector<StampedPoint> & pcl_dynamic,
    const Settings & settings = Settings::Default());

  Eigen::Index n_y() const override;
  std::pair<double, double> t_lim() const override;
  std::vector<const VarBase *> variables_nonkinematic() const override;
  Eigen::VectorXd operator()(const VariableManager & vm) const override;
  std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const override;

  std::shared_ptr<open3d::geometry::Geometry3D> get_geometry() const override;
  void update_geometry(const VariableManager & vm) const override;

private:
  /// @brief Scaling factor
  double calculate_scaling() const;

  /// @brief Internal helper function to iterate over point clusters.
  void iterate(const VariableManager & vm, auto && visitor) const;

private:
  Settings m_settings;
  double m_tmin, m_tmax;
  std::shared_ptr<const Lidar> m_sensor;
  std::vector<StampedPoint> m_pcl_dynamic;
  std::vector<Vec3d> m_pcl_static;

  std::shared_ptr<open3d::geometry::Geometry3D> m_geometry{};
};

}  // namespace smooth::calib
