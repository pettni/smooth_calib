// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "residual.hpp"
#include "smooth/calib/algebra/exprs/var.hpp"
#include "smooth/calib/sensors/camera.hpp"

namespace smooth::calib {

/**
 * @brief Pixel measurement of a world landmark
 */
class LandmarkPixelResidual : public Residual
{
public:
  struct Config
  {
    BOOST_HANA_DEFINE_STRUCT(
      Config,
      /// @brief Name of sensor.
      (std::string, camera),
      /// @brief Name of dataset.
      (std::string, dataset),
      /// @brief Square root information diagonal.
      (Vec2d, sqrt_inf)
      /// @todo add initialization.
    );
  };

  /**
   * @brief Constructor.
   *
   * @param sensor Sensor that performed the measurement. Must have exactly 9 intrinsic parameters.
   * @param lm_W world landmark
   * @param t_S time of measurement.
   * @param y measurement result (pixel location of landmark).
   * @param sqrt_inf square root information of measurement.
   */
  LandmarkPixelResidual(
    const std::shared_ptr<const Camera> & sensor,
    std::shared_ptr<const Expr<Vec3d>> lm_W,
    double t_S             = 0,
    const Vec2d & y        = Vec2d::Zero(),
    const Mat2d & sqrt_inf = Mat2d::Identity());

  /**
   * @brief Create residuals from config.
   */
  static std::vector<std::unique_ptr<Residual>> Create(const Config & config, const Residual::FactoryArg & args);

  Eigen::Index dof() const override;

protected:
  void eval_impl(Eigen::VectorXd & x, MaybeRef<Der> dx_das, const ValueMap & ys, MaybeRef<const DerivativeMap> dys_das)
    const override;

private:
  /// @brief Measurement result
  Eigen::Vector2d m_y{};
  /// @brief Measurement square root information.
  Eigen::Matrix2d m_sqrt_inf{Eigen::Matrix2d::Identity()};
  /// @brief Sensor pose in body frame.
  std::shared_ptr<const Expr<SE3d>> m_P_WS;
  /// @brief Landmark in world frame
  std::shared_ptr<const Expr<Vec3d>> m_lm_W;
  /// @brief Camera
  std::shared_ptr<const Camera> m_sensor;
};

}  // namespace smooth::calib
