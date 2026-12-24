// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <boost/hana/define_struct.hpp>

#include "residual.hpp"
#include "smooth/calib/sensors/lidar.hpp"

namespace smooth::calib {

/**
 * @brief Residual that aligns pointcloud via the Normal Distribution Transform.
 *
 * For each k-nearest neighbor cluster a normal distribution \f$ (\mu, \Sigma) \f$
 * is estimated. By default, residuals are the ratio between the smallest and
 * largest eigenvalue of \f$ \Sigma \f$.
 *
 * Bipartite mode measures signed distance in meters to the plane fitted to static
 * neighbors. The normal's largest absolute component is oriented positive.
 * Neighborhoods without a unique normal contribute zero.
 *
 * The rationale is that an aligned pointcloud should mostly consist of surfaces.
 *  - A plane has eigenvalues l0 << l1 < l2, so l0 / l2 is a scale-invariant measure of plane-ness..
 *  - An edge has eigenvalues l0 < l1 << l2, so l1 / l2 is a scale-invariant measure of edge-ness.
 */
class NdtResidual : public Residual
{
public:
  /// @brief Residual settings.
  struct Settings
  {
    /// @brief Number of nearest neighbors per point cluster.
    std::size_t num_nns{10};
    /// @brief Separation between points where NN eigenvalues are evaluated to define residuals.
    std::size_t pt_separation{5};
    /// @brief Use second smallest eigenvalue (for edge point clouds)
    bool use_second_eigenvalue{false};
    /// @brief Fit queries to static planes. Requires at least three static neighbors and use_second_eigenvalue=false.
    bool bipartite{false};

    /// @brief Default-constructed config
    static Settings Default() { return Settings{}; }
  };

  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Name of sensor
      (std::string, lidar),
      /// @brief Name of dataset
      (std::string, dataset),
      /// @brief Settings
      (Settings, settings));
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

  /**
   * @brief Create residuals from config.
   */
  static std::vector<std::unique_ptr<Residual>> Create(const Config & config, const Residual::FactoryArg & args);

  Eigen::Index dof() const override;

  std::shared_ptr<open3d::geometry::Geometry3D> get_geometry() const override;
  void update_geometry(const ValueMap & vm) const override;

protected:
  void eval_impl(Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das)
    const override;

private:
  // settings
  Settings m_settings;
  // pointcloud data
  std::vector<StampedPoint> m_pcl_dynamic;
  std::vector<Vec3d> m_pcl_static;
  // expressions
  std::unordered_map<double, std::shared_ptr<const Expr<SE3d>>> m_P_WSs;
  // geometry
  std::shared_ptr<open3d::geometry::Geometry3D> m_geometry{};
};

}  // namespace smooth::calib
