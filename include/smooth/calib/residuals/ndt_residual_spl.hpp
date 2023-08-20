// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include <boost/hana/define_struct.hpp>

#include "../sensors/lidar.hpp"
#include "residual.hpp"

namespace smooth::calib {

class NdtResidualCommon
{
public:
  /// @brief 3D point with time stamp.
  struct StampedPoint
  {
    /// @brief Measurement time on sensor clock.
    double t_S;
    /// @brief Point in sensor frame.
    Eigen::Vector3d p_S;
  };

  /// @brief Residual settings.
  struct Settings
  {
    /// @brief Number of nearest neighbors per point cluster.
    std::size_t num_nns{10};
    /// @brief Separation between points where NN eigenvalues are evaluated to define residuals.
    std::size_t pt_separation{5};
    /// @brief Use second smallest eigenvalue (for edge point clouds)
    bool use_second_eigenvalue{false};
    /// @brief Fit dynamic points to static points (but not dynamic to dynamic)
    bool bipartite{false};

    /// @brief Default-constructed config
    static Settings Default() { return Settings{}; }
  };

  NdtResidualCommon(
    std::shared_ptr<const Lidar> sensor,
    const std::vector<StampedPoint> & pcl_dynamic,
    const std::vector<Eigen::Vector3d> & pcl_static,
    const Settings & settings = Settings::Default());

  std::shared_ptr<open3d::geometry::Geometry3D> get_geometry() const;
  void update_geometry(const ValueMap & vm) const;

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;

  // update neares neighbors
  void update(const ValueMap & vm);

  // settings
  Settings m_settings;
  // pointcloud data
  std::vector<StampedPoint> m_pcl_dynamic;
  std::vector<Vec3d> m_pcl_static;
  // expressions
  std::unordered_map<double, std::shared_ptr<const Expr<SE3d>>> m_P_WSs;
  std::vector<const ExprBase *> m_dynamic_deps_all;
  // geometry
  std::shared_ptr<open3d::geometry::Geometry3D> m_geometry{};

  friend class NdtResidualSingle;
};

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
class NdtResidualSingle : public Residual
{
public:
  /**
   * @brief Constructor.
   */
  NdtResidualSingle(std::size_t idx, std::shared_ptr<NdtResidualCommon> common);

  Eigen::Index dof() const override;
  virtual std::span<const ExprBase * const> dynamic_deps(const ValueMap & ys) const override;
  virtual std::span<const ExprBase * const> dynamic_deps_all() const override;
  std::shared_ptr<open3d::geometry::Geometry3D> get_geometry() const override;
  void update_geometry(const ValueMap & vm) const override;

protected:
  void eval_impl(Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das)
    const override;

private:
  /// @brief Index of residual in pointcloud.
  std::size_t m_idx{};
  /// @brief Holder of pointcloud.
  std::shared_ptr<NdtResidualCommon> m_common{};
  /// @brief Dynamic dependencies
  mutable std::vector<const ExprBase *> m_dynamic_deps{};
};

}  // namespace smooth::calib
