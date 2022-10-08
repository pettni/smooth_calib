// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../sensors/lidar.hpp"
#include "residual.hpp"

namespace smooth::calib {

/**
 * @brief Residual that aligns pointcloud via the Normal Distribution Transform.
 *
 * The residual takes in a time-stamped pointcloud \f$ \{ (t^i_S, p^i_S) \}_i \f$. 3D space is
 * partitioned into \f$ N_x N_y N_z \f$ buckets and each point is transformed into an
 * analysis frame \f$ A \f$ via  \f$ p_A^i = P_{AW} P_{WB}(t_{BS} + t^i_S) P_{BS} p^i_S \f$ and
 * assigned to a bucket. For each 2x2x2 bucket cluster \f$ (i,j,k) \f$ a normal distribution \f$
 * (\mu_{ijk}, \Sigma_{ijk}) \f$ is estimated. The residual is then the sum of smallest eigenvalues
 * of the covariance estimate across all 2x2x2 buckets.
 *
 * \f[
 *  r = \frac{1}{\delta N_x N_y N_z} \sum_{ijk} \lambda_{min} (\Sigma_{ijk})
 * \f]
 *
 * The rationale for the scaling factor is to make the residual invariant to resolution and total
 * volume.
 *
 * * Assuming a flat surface measured with some noise, resolution does not affect the smallest
 * eigenvalue in buckets that contain the surface. However, resolution does affect the number of
 * buckets that the surface passes through. The number of buckets scales as \f$ \sim \delta^2 \f$.
 * This warrants a scaling factor of \f$ \delta^2 \f$.
 * * Total volume is \f$ V = N_x N_y N_z \delta^3 \f$. Doubling the volume doubles the number of
 * cells a flat surface passes through. Dividing by volume results in the scaling factor.
 */
class NdtResidual : public Residual
{
public:
  /**
   * @brief Parameters.
   */
  struct Discretization
  {
    /// @brief If true, sum eigenvalues across all buckets into a single residual, If false, each
    /// eigenvalues is a separate residual.
    bool single{false};
    //!@{
    /// @brief Number of point buckets along each dimension.
    Eigen::Index Nx{10};
    Eigen::Index Ny{10};
    Eigen::Index Nz{10};
    //!@}

    /// @brief Bucket resolution
    double delta{1};

    /// @brief Factory returning default-constructed Config.
    static Discretization Default() { return Discretization{}; }
  };

  struct Config : public Residual::Config
  {
    /// @brief Name of dataset
    std::string dataset{};
    /// @brief Name of sensor
    std::string sensor{};
    /// @brief Discretization parameters
    Discretization discretization{};

    virtual std::vector<std::shared_ptr<Residual>>
    create_residuals(const std::chrono::nanoseconds t0, const DataMap & data, const SensorMap & sensors) const override;
  };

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
   * @param settings residual parameters
   */
  NdtResidual(
    std::shared_ptr<const Lidar> sensor,
    const std::vector<Point> & pcl,
    const Discretization & settings = Discretization::Default());

  Eigen::Index n_y() const override;
  std::pair<double, double> t_lim() const override;
  std::vector<const VarBase *> variables() const override;
  Eigen::VectorXd operator()(const VariableManager & vm) const override;
  std::vector<JacobianBlock> Jblocks(const VariableManager & vm) const override;

  std::shared_ptr<open3d::geometry::Geometry3D> get_geometry() const override;
  void update_geometry(const VariableManager & vm) const override;

private:
  struct TransformedPoint
  {
    /// @brief Index in m_pcl
    Eigen::Index idx;
    /// @brief Point in analysis frame.
    Eigen::Vector3d p_A;
  };

  std::vector<std::vector<TransformedPoint>> bucketize(const VariableManager & vm) const;

  Eigen::Index n_buckets() const;

  double m_tmin, m_tmax;
  std::shared_ptr<const Lidar> m_sensor;
  std::vector<Point> m_pcl;

  Discretization m_discretization;

  std::shared_ptr<open3d::geometry::Geometry3D> m_geometry{};
};

}  // namespace smooth::calib
