// Copyright (C) 2022 Petter Nilsson. MIT License.

#pragma once

#include "../sensors/camera.hpp"
#include "../measurement.hpp"

namespace smooth::calib {

/**
 * @brief Pixel measurement of a world landmark
 */
class LandMarkPixel : public Measurement
{
public:
  /**
   * @brief Constructor.
   *
   * @param sensor Sensor that performed the measurement. Must have exactly 9 intrinsic parameters.
   * @param lm variable for world landmark.
   * @param t_S time of measurement.
   * @param y measurement result (pixel location of landmark).
   * @param sqrt_inf square root information of measurement.
   */
  LandMarkPixel(
    std::shared_ptr<const Camera> sensor,
    const std::shared_ptr<Var<VecX>> & lm,
    double t_S            = 0,
    const VecX & y        = VecX{{0, 0}},
    const MatX & sqrt_inf = MatX::Identity(2, 2));

  Eigen::VectorXd h(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dPS(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dintr(const EvalData & data) const override;
  std::optional<Eigen::MatrixXd> dh_dextra(const EvalData & data) const override;
};

}  // namespace smooth::calib
