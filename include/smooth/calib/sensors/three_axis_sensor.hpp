// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "sensor.hpp"

namespace smooth::calib {

/**
 * @brief Sensor that measures a quantity along three axis with a noise model for bias, scaling, and
 * cross-sensitivity.
 *
 * This is a base class that is not intended for direct usage.
 */
class ThreeAxisSensor : public Sensor
{
public:
  /// @brief Config
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Base sensor config.
      (Sensor::Config, base),
      /// @brief Bias trajectory name.
      (std::optional<std::string>, bias),
      /// @brief Scaling trajectory name.
      (std::optional<std::string>, scaling),
      /// @brief Cross sensitivity trajectory.
      (std::optional<std::string>, cross_sensitivity));
  };

  using Sensor::Sensor;

  /// @brief Constructor.
  ThreeAxisSensor(const Config & config, const FactoryArg & args);

  /**
   * @brief Cross-sensitivity matrix from intrinsic calibration.
   */
  template<typename T>
  static Eigen::Matrix3<T> CrossSensitivityMatrix(const Eigen::Vector<T, 6> & cs)
  {
    return Eigen::Matrix3<T>{
      {T(1.), cs(0), cs(1)},
      {cs(2), T(1.), cs(3)},
      {cs(4), cs(5), T(1.)},
    };
  }

  /// @brief Get expression for bias at measurement time.
  std::shared_ptr<const Expr<Vec3d>> bias(double t_S) const;

  /// @brief Get expression for scaling at measurement time.
  std::shared_ptr<const Expr<Vec3d>> scaling(double t_S) const;

  /// @brief Get expression for cross sensitivity at measurement time.
  std::shared_ptr<const Expr<Vec6d>> cross_sensitivity(double t_S) const;

public:
  /// @brief Bias trajectory.
  std::shared_ptr<Traj<Vec3d>> bias_{};
  /// @brief Scaling trajectory.
  ///
  /// @note Scaling is additative to [1; 1; 1]. That is, for unit scaling
  /// scaling_ should be equal to zero.
  std::shared_ptr<Traj<Vec3d>> scaling_{};
  /// @brief Cross sensitivity trajectory.
  std::shared_ptr<Traj<Vec6d>> cross_sensitivity_{};
};

}  // namespace smooth::calib
